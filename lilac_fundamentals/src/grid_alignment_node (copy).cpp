#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "create_fundamentals/srv/diff_drive.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "lilac_fundamentals/wall_detection/node_detection.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <utility>
#include <vector>

class GridAlignmentNode : public rclcpp::Node
{
public:
	GridAlignmentNode()
	: Node("grid_alignment")
	{
		client_ = this->create_client<create_fundamentals::srv::DiffDrive>("/diff_drive");

		scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
			"/scan_filtered",
			10,
			std::bind(&GridAlignmentNode::scanCallback, this, std::placeholders::_1));

		marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
			"wall_detection_markers",
			10);

		field_marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
			"field_markers",
			10);
	}

	void run()
	{
		waitForService();
		static constexpr double sensor_offset = 0.12;

		wall_detection::FieldDetectionResult result;
		std::string frame_id;

		// ── Validation loop: Try to find and validate wall (max 4 attempts) ──
		static constexpr int max_validation_attempts = 4;
		bool wall_validated = false;

		for (int validation_attempt = 0; validation_attempt < max_validation_attempts; ++validation_attempt) {
			RCLCPP_INFO(get_logger(), "\n========== VALIDATION ATTEMPT %d/%d ==========", 
				validation_attempt + 1, max_validation_attempts);

			all_points_.clear();

			// ── Phase 1: Find walls with rotational search ───────────────────
			RCLCPP_INFO(get_logger(), "[Phase 1] scanning with rotation...");

			bool wall_found = false;

			for (int attempt = 0; attempt < 4; ++attempt) {
				RCLCPP_INFO(get_logger(), "[Phase 1] attempt %d/4 - scanning 180°", attempt + 1);
				
				all_points_.clear();
				scanAndAppend(0.0);
				
				result = wall_detection::detectFieldFromPoints(all_points_);

				if (result.success && !result.selected_clusters.empty()) {
					const wall_detection::Cluster * best = &result.selected_clusters[0];
					for (std::size_t i = 1; i < result.selected_clusters.size(); ++i) {
						if (result.selected_clusters[i].score > best->score) {
							best = &result.selected_clusters[i];
						}
					}

					// ── 1. Clipping ──
					const auto clipped_points = clipPointsToBestWall(all_points_, *best, 0.06);
					if (clipped_points.size() >= 20 && clipped_points.size() < all_points_.size()) {
						RCLCPP_INFO(
							get_logger(),
							"[Phase 1] 1st clipping: %zu -> %zu points",
							all_points_.size(),
							clipped_points.size());
						all_points_ = clipped_points;
						result = wall_detection::detectFieldFromPoints(all_points_);

						// ── 2. Clipping (iterativ) ──
						if (result.success && !result.selected_clusters.empty()) {
							best = &result.selected_clusters[0];
							for (std::size_t i = 1; i < result.selected_clusters.size(); ++i) {
								if (result.selected_clusters[i].score > best->score) {
									best = &result.selected_clusters[i];
								}
							}
							
							const auto clipped_again = clipPointsToBestWall(all_points_, *best, 0.06);
							if (clipped_again.size() >= 20 && clipped_again.size() < all_points_.size()) {
								RCLCPP_INFO(
									get_logger(),
									"[Phase 1] 2nd clipping: %zu -> %zu points",
									all_points_.size(),
									clipped_again.size());
								all_points_ = clipped_again;
								result = wall_detection::detectFieldFromPoints(all_points_);
							}
						}
					}
				}
				
				if (result.success && !result.selected_clusters.empty()) {
					RCLCPP_INFO(get_logger(), "[Phase 1] wall detected on attempt %d", attempt + 1);
					wall_found = true;
					break;
				}
				
				if (attempt < 3) {
					RCLCPP_INFO(get_logger(), "[Phase 1] no wall found - rotating 90°");
					turnDegrees(90.0);
				}
			}

			if (!wall_found) {
				RCLCPP_WARN(get_logger(), "[Validation %d] no wall detected after 4 attempts — rotating 90° and retrying", 
					validation_attempt + 1);
				turnDegrees(90.0);
				continue;  // Next validation attempt
			}

			// ── End-point clipping and new line fitting ──────────────────────
			RCLCPP_INFO(get_logger(), "[Phase 1.5] clipping end-points and fitting new line...");
			
			const wall_detection::Cluster * best = &result.selected_clusters[0];
			for (std::size_t i = 1; i < result.selected_clusters.size(); ++i) {
				if (result.selected_clusters[i].score > best->score) {
					best = &result.selected_clusters[i];
				}
			}

			// Clip end-points (remove first/last 10%)
			const auto clipped_ends = clipPointsAtEnds(all_points_, 
				degreesToRadians(best->theta_deg), 0.10);
			
			if (clipped_ends.size() >= 10) {
				// Fit a new line to the clipped points
				fitted_cluster_ = fitLineToPoints(clipped_ends);
				
				RCLCPP_INFO(
					get_logger(),
					"[Phase 1.5] new fitted line: theta=%.1f deg, rho=%.3f m",
					fitted_cluster_.theta_deg,
					fitted_cluster_.rho);
			} else {
				// Fallback to original cluster if too few points remain
				fitted_cluster_ = *best;
				RCLCPP_INFO(get_logger(), "[Phase 1.5] too few points after clipping, using original cluster");
			}

			// Use the scan's frame for visualization
			frame_id = last_scan_.header.frame_id;

			// Snap detected field corners to the nearest actual scan points when
			// they are sufficiently close. This ensures the calculated corners lie
			// on measured data instead of being slightly offset by extraction math.
			auto snapFieldCornersToScanPoints = [&](wall_detection::Field & field,
				const std::vector<wall_detection::Point2D> & scan_points,
				double max_dist = 0.12) {
				if (field.corners.empty()) return;
				for (std::size_t i = 0; i < field.corners.size(); ++i) {
					double best_d = std::numeric_limits<double>::infinity();
					std::size_t best_j = 0;
					for (std::size_t j = 0; j < scan_points.size(); ++j) {
						double dx = field.corners[i].x - scan_points[j].x;
						double dy = field.corners[i].y - scan_points[j].y;
						double d2 = dx*dx + dy*dy;
						if (d2 < best_d) { best_d = d2; best_j = j; }
					}
					if (best_d < max_dist * max_dist) {
						field.corners[i].x = scan_points[best_j].x;
						field.corners[i].y = scan_points[best_j].y;
					}
				}
			};

			// Apply snapping with a conservative max distance (12 cm)
			snapFieldCornersToScanPoints(result.field, all_points_, 0.12);

			RCLCPP_INFO(get_logger(), "[Phase 1] detected %zu wall(s)", result.selected_clusters.size());

			// ── Phase 2: align to the cleaned wall (after end-point removal) ──────
			RCLCPP_INFO(get_logger(), "[Phase 2] aligning to cleaned wall...");

			RCLCPP_INFO(
				get_logger(),
				"[Phase 2] using fitted wall: theta=%.1f deg, rho=%.3f m",
				fitted_cluster_.theta_deg,
				fitted_cluster_.rho);

			alignToWall(fitted_cluster_.theta_deg * M_PI / 180.0);

			// ── Phase 3: drive to 40cm from wall ──────────────────────────────
			RCLCPP_INFO(get_logger(), "[Phase 3] adjusting distance to wall (using fitted line)...");

			static constexpr double target_dist   = 0.40 - sensor_offset;
			static constexpr double max_wall_dist = 1.5;
			static constexpr double validation_max_dist = 0.60;  // Max 30cm for validation

			const double wall_dist = getWallDistance();

			if (!std::isfinite(wall_dist) || wall_dist > max_wall_dist) {
				RCLCPP_WARN(get_logger(), "[Phase 3] no wall in front — skipping");
			} else {
				const double delta = wall_dist - target_dist;
				RCLCPP_INFO(get_logger(), "[Phase 3] wall at %.3f m — driving %.3f m", wall_dist, delta);
				driveDistance(delta);
			}

			// ── Validation: Check if wall exists in front (max 30cm from sensor) ──
			RCLCPP_INFO(get_logger(), "[Validation] checking if wall exists within 30cm...");
			const double validation_dist = getWallDistance();

			if (std::isfinite(validation_dist) && validation_dist < validation_max_dist) {
				RCLCPP_INFO(get_logger(), "[Validation SUCCESS] wall found at %.3f m — proceeding to Phase 4/5", validation_dist);
				wall_validated = true;
				break;  // Success! Exit validation loop
			} else {
				RCLCPP_WARN(get_logger(), "[Validation FAILED] no wall within 30cm (got %.3f m) — rotating 90° and retrying",
					validation_dist);
				turnDegrees(90.0);
				// Continue to next validation attempt
			}
		}  // End of validation loop

		if (!wall_validated) {
			RCLCPP_ERROR(get_logger(), "Failed to find and validate wall after %d attempts — aborting", max_validation_attempts);
			rclcpp::shutdown();
			return;
		}

		RCLCPP_INFO(get_logger(), "\n========== WALL VALIDATED — STARTING PHASE 4/5 ==========");

		// ── Phase 4: turn 90°, drive until side wall found ────────────────
		// RCLCPP_INFO(get_logger(), "[Phase 4] turning and searching for side wall...");

		// turnDegrees(90.0);

		// static constexpr double drive_step     = 0.20;
		// static constexpr double max_drive      = 5.0;
		// static constexpr double wall_threshold = 1.5;

		// double driven      = 0.0;
		// double measurement = getWallDistance();

		// while ((!std::isfinite(measurement) || measurement > wall_threshold)
		// 	&& driven < max_drive)
		// {
		// 	driveDistance(drive_step);
		// 	driven      += drive_step;
		// 	measurement  = getWallDistance();
		// 	RCLCPP_INFO(get_logger(), "[Phase 4] driven=%.2f m, front=%.3f m", driven, measurement);
		// }

		// ── Phase 5: D mod 80 centering ───────────────────────────────────
		// RCLCPP_INFO(get_logger(), "[Phase 5] centering in cell...");

		// if (std::isfinite(measurement) && measurement <= wall_threshold) {
		// 	const double D     = driven + measurement + sensor_offset;
		// 	const double r     = std::fmod(D, 0.8);
		// 	const double delta = (measurement + sensor_offset) - r - 0.4;

		// 	RCLCPP_INFO(
		// 		get_logger(),
		// 		"[Phase 5] D=%.3f m, r=%.3f m, delta=%.3f m — driving to center",
		// 		D, r, delta);

		// 	driveDistance(delta);
		// 	RCLCPP_INFO(get_logger(), "[Phase 5] done — robot centered in cell");
		// } else {
		// 	RCLCPP_WARN(get_logger(), "[Phase 5] no wall found within %.1f m — skipping centering", max_drive);
		// }

		// RCLCPP_INFO(get_logger(), "grid alignment complete");

		RCLCPP_INFO(get_logger(), "Phase 3 complete — robot aligned and at target distance");

		// ── Phase 3.5: Turn 90° and prepare for modulo_test ──────────────────
		RCLCPP_INFO(get_logger(), "[Phase 3.5] turning 90 degrees to find side wall...");
		turnDegrees(90.0);
		
		RCLCPP_INFO(get_logger(), "[Phase 3.5] 90° turn complete, starting Phase 4/5 (modulo centering)");

		// ── Phase 4: Drive forward until side wall found ────────────────────
		RCLCPP_INFO(get_logger(), "[Phase 4] scanning with forward motion...");

		static constexpr double cell_size = 0.8;
		static constexpr double drive_step = 0.50;
		static constexpr double wall_threshold = 1.5;
		static constexpr double max_drive = 5.0;

		double driven = 0.0;
		double measurement = getWallDistance();

		RCLCPP_INFO(get_logger(), "[Phase 4] initial measurement: %.3f m", measurement);

		while ((!std::isfinite(measurement) || measurement > wall_threshold) && driven < max_drive) {
			RCLCPP_INFO(get_logger(), "[Phase 4] driving step %.2f m (driven so far %.2f m)", drive_step, driven);
			driveStraight50();
			driven += drive_step;
			measurement = getWallDistance();
			RCLCPP_INFO(get_logger(), "[Phase 4] driven=%.2f m, measurement=%.3f m", driven, measurement);
		}

		if (!std::isfinite(measurement) || measurement > wall_threshold) {
			RCLCPP_WARN(get_logger(), "[Phase 4] no wall found within %.1f m — aborting Phase 5", max_drive);
		} else {
			RCLCPP_INFO(get_logger(), "[Phase 4] wall detected at %.3f m after driving %.2f m", measurement, driven);

			// ── Phase 5: Back up and center in 0.8m cell ──────────────────────────
			RCLCPP_INFO(get_logger(), "[Phase 5] driving back full driven distance %.3f m", driven);
			
			double remaining = driven;
			while (remaining >= 0.5 - 1e-9) {
				driveBack50();
				remaining -= 0.5;
			}
			if (remaining > 1e-6) {
				driveDistance(-remaining);
			}

			const double corrected_measurement = measurement + sensor_offset;
			double modulo_value = std::fmod(driven + corrected_measurement, cell_size);
			if (modulo_value < 0.0) {
				modulo_value += cell_size;
			}

			RCLCPP_INFO(
				get_logger(),
				"[Phase 5] corrected_measurement=%.3f modulo=%.3f",
				corrected_measurement,
				modulo_value);

			const double desired_move = modulo_value - 0.4;
			if (std::abs(desired_move) > 1e-6) {
				RCLCPP_INFO(get_logger(), "[Phase 5] centering, desired_move=%.3f m", desired_move);
				driveDistance(desired_move);
			} else {
				RCLCPP_INFO(get_logger(), "[Phase 5] already centered");
			}

			RCLCPP_INFO(get_logger(), "[Phase 5] done — robot centered in 0.8m cell");
		}

		RCLCPP_INFO(get_logger(), "Grid alignment complete — all phases done!");

		while (rclcpp::ok()) {
			publishVisualization(all_points_, result.selected_clusters, frame_id);
			publishFieldVisualization(result.field, result.selected_clusters, frame_id);
			rclcpp::spin_some(shared_from_this());
			rclcpp::sleep_for(std::chrono::milliseconds(500));
		}
	}

private:
	static constexpr double wheel_radius_  = 0.0326;
	static constexpr double wheel_base_    = 0.264;
	static constexpr double turn_speed_    = 4.5;
	static constexpr double driving_speed_ = 3.0;

	struct ScanPoint { double angle; double range; };
	struct Position  { double x; double y; double rot; };

	double degreesToRadians(const double degrees) const
	{
		return degrees * M_PI / 180.0;
	}

	double normalizeAngle(double angle) const
	{
		while (angle >  M_PI) angle -= 2.0 * M_PI;
		while (angle <= -M_PI) angle += 2.0 * M_PI;
		return angle;
	}

	std::vector<ScanPoint> convertScanToScanPoints(
		const sensor_msgs::msg::LaserScan & scan) const
	{
		std::vector<ScanPoint> scan_points;

		for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
			const float range = scan.ranges[i];

			if (!std::isfinite(range) || range <= 0.0f) continue;
			if (range < scan.range_min || range > scan.range_max) continue;
			if (range > 1.0f) continue;

			const double angle =
				static_cast<double>(scan.angle_min) +
				static_cast<double>(i) * static_cast<double>(scan.angle_increment);

			if (std::abs(normalizeAngle(angle)) > degreesToRadians(94.5)) continue;

			ScanPoint p;
			p.angle = normalizeAngle(angle);
			p.range = static_cast<double>(range);
			scan_points.push_back(p);
		}

		return scan_points;
	}

	std::vector<wall_detection::Point2D> convertScanPointsToPoint2D(
		const std::vector<ScanPoint> & scan_points,
		const Position & position,
		const double angle_offset) const
	{
		static constexpr double sensor_offset_x = 0.12;
		static constexpr double sensor_offset_y = 0.0;

		const double laser_rot = position.rot + angle_offset;
		const double cos_laser = std::cos(laser_rot);
		const double sin_laser = std::sin(laser_rot);

		std::vector<wall_detection::Point2D> points;

		for (std::size_t i = 0; i < scan_points.size(); ++i) {
			const double x_sensor = scan_points[i].range * std::cos(scan_points[i].angle);
			const double y_sensor = scan_points[i].range * std::sin(scan_points[i].angle);
			const double x_robot  = sensor_offset_x + x_sensor;
			const double y_robot  = sensor_offset_y + y_sensor;

			wall_detection::Point2D point;
			point.x = position.x + cos_laser * x_robot - sin_laser * y_robot;
			point.y = position.y + sin_laser * x_robot + cos_laser * y_robot;
			points.push_back(point);
		}

		return points;
	}

	std::vector<wall_detection::Point2D> clipPointsToBestWall(
		const std::vector<wall_detection::Point2D> & points,
		const wall_detection::Cluster & cluster,
		const double max_dist,
		const double longitudinal_margin = 0.05) const
	{
		std::vector<wall_detection::Point2D> clipped;
		if (points.empty()) return clipped;

		// Sanity check: cluster must have enough supporting points (>= 50)
		// otherwise it's likely a spurious/orthogonal wall detection
		if (cluster.points.size() < 50) {
			RCLCPP_WARN(
				get_logger(),
				"clipPointsToBestWall: cluster too small (%zu < 50), skipping clipping",
				cluster.points.size());
			return points;  // return all points if cluster is too small
		}

		const double theta = degreesToRadians(cluster.theta_deg);
		const double cos_theta = std::cos(theta);
		const double sin_theta = std::sin(theta);

		// Tangent direction along the wall (unit-ish): (-sin, cos)
		const double tx = -sin_theta;
		const double ty =  cos_theta;

		// Determine longitudinal (along-wall) extent from cluster supporting points
		double min_along = std::numeric_limits<double>::infinity();
		double max_along = -std::numeric_limits<double>::infinity();
		for (const auto & cp : cluster.points) {
			const double along = cp.x * tx + cp.y * ty;
			if (along < min_along) min_along = along;
			if (along > max_along) max_along = along;
		}

		std::size_t kept = 0;
		std::size_t total = 0;
		for (const auto & p : points) {
			++total;
			// perpendicular distance to the line
			const double perp = std::fabs(p.x * cos_theta + p.y * sin_theta - cluster.rho);
			if (perp > max_dist) continue;

			// longitudinal projection along the wall
			const double along = p.x * tx + p.y * ty;
			if (along < (min_along - longitudinal_margin) || along > (max_along + longitudinal_margin)) continue;

			clipped.push_back(p);
			++kept;
		}

		RCLCPP_INFO(
			get_logger(),
			"clipPointsToBestWall: total=%zu kept=%zu perp<=%.3f long_margin=%.3f cluster_size=%zu",
			total, kept, max_dist, longitudinal_margin, cluster.points.size());

		return clipped;
	}

	std::vector<wall_detection::Point2D> clipPointsAtEnds(
		const std::vector<wall_detection::Point2D> & points,
		const double theta_rad,
		const double clip_fraction = 0.10) const
	{
		if (points.empty()) return points;

		// Tangent direction along the wall
		const double tx = -std::sin(theta_rad);
		const double ty =  std::cos(theta_rad);

		// Sort points by their position along the wall
		auto sorted_points = points;
		std::sort(sorted_points.begin(), sorted_points.end(),
			[tx, ty](const wall_detection::Point2D & a, const wall_detection::Point2D & b) {
				const double along_a = a.x * tx + a.y * ty;
				const double along_b = b.x * tx + b.y * ty;
				return along_a < along_b;
			});

		// Remove first and last clip_fraction of points
		const std::size_t remove_count = std::max(std::size_t(1), 
			static_cast<std::size_t>(sorted_points.size() * clip_fraction));

		std::vector<wall_detection::Point2D> clipped(
			sorted_points.begin() + remove_count,
			sorted_points.end() - remove_count);

		RCLCPP_INFO(
			get_logger(),
			"clipPointsAtEnds: removed %zu points from each end (%.1f%%), remaining %zu",
			remove_count, clip_fraction * 100.0, clipped.size());

		return clipped;
	}

	wall_detection::Cluster fitLineToPoints(
		const std::vector<wall_detection::Point2D> & points) const
	{
		wall_detection::Cluster fitted;
		fitted.theta_deg = 0.0;
		fitted.rho = 0.0;
		fitted.score = 0.0;

		if (points.size() < 2) {
			return fitted;
		}

		// Compute centroid
		double cx = 0.0, cy = 0.0;
		for (const auto & p : points) {
			cx += p.x;
			cy += p.y;
		}
		cx /= points.size();
		cy /= points.size();

		// Compute covariance matrix elements for PCA
		double sxx = 0.0, syy = 0.0, sxy = 0.0;
		for (const auto & p : points) {
			const double dx = p.x - cx;
			const double dy = p.y - cy;
			sxx += dx * dx;
			syy += dy * dy;
			sxy += dx * dy;
		}

		// Find eigenvector for largest eigenvalue (principal direction)
		const double trace = sxx + syy;
		const double det = sxx * syy - sxy * sxy;
		const double lambda_max = trace / 2.0 + std::sqrt(trace * trace / 4.0 - det);

		double vx = sxy;
		double vy = lambda_max - sxx;
		if (std::abs(vx) < 1e-9 && std::abs(vy) < 1e-9) {
			vx = 1.0;
			vy = 0.0;
		}
		const double norm = std::sqrt(vx * vx + vy * vy);
		vx /= norm;
		vy /= norm;

		// Line equation: (vy)*x + (-vx)*y = d
		// Normal direction is (vy, -vx), pointing away from origin
		const double a = vy;
		const double b = -vx;
		const double d = a * cx + b * cy;

		// Convert to Hough form: rho = d / sqrt(a^2 + b^2), theta = atan2(b, a)
		const double rho_val = d;  // already normalized if a^2 + b^2 = 1
		const double theta_rad = std::atan2(b, a);

		fitted.theta_deg = theta_rad * 180.0 / M_PI;
		fitted.rho = rho_val;
		fitted.score = static_cast<double>(points.size());  // use point count as score

		RCLCPP_INFO(
			get_logger(),
			"fitLineToPoints: fitted line theta=%.1f deg, rho=%.3f, points=%zu",
			fitted.theta_deg, fitted.rho, points.size());

		return fitted;
	}

	void scanAndAppend(const double angle_offset_rad)
	{
		RCLCPP_INFO(get_logger(), "waiting for scan");
		const sensor_msgs::msg::LaserScan scan = waitForScan();
		const std::vector<ScanPoint> sp = convertScanToScanPoints(scan);
		const std::vector<wall_detection::Point2D> pts =
			convertScanPointsToPoint2D(sp, current_position_, angle_offset_rad);
		for (std::size_t i = 0; i < pts.size(); ++i) all_points_.push_back(pts[i]);
	}

	double getWallDistance()
	{
		const sensor_msgs::msg::LaserScan scan = waitForScan();
		const double cone = degreesToRadians(15.0);
		double min_dist = std::numeric_limits<double>::infinity();

		for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
			const double angle =
				static_cast<double>(scan.angle_min) +
				static_cast<double>(i) * static_cast<double>(scan.angle_increment);

			if (std::abs(normalizeAngle(angle)) > cone) continue;

			const float r = scan.ranges[i];
			// Artificially limit visible range to 1.0 m
			if (!std::isfinite(r) || r <= scan.range_min || r >= scan.range_max) continue;
			if (r > 1.0f) continue;

			if (static_cast<double>(r) < min_dist) {
				min_dist = static_cast<double>(r);
			}
		}
		return min_dist;
	}

	void driveDistance(const double distance)
	{
		const double drive_time =
			std::abs(distance) / (driving_speed_ * wheel_radius_);

		RCLCPP_INFO(get_logger(), "driving %.3f m", distance);

		if (distance >= 0.0) drive( driving_speed_,  driving_speed_);
		else                  drive(-driving_speed_, -driving_speed_);

		rclcpp::sleep_for(
			std::chrono::milliseconds(static_cast<int>(drive_time * 1000.0)));
		drive(0.0, 0.0);

		current_position_.x += distance * std::cos(current_position_.rot);
		current_position_.y += distance * std::sin(current_position_.rot);

		rclcpp::sleep_for(std::chrono::milliseconds(500));
	}

	// Precise 50cm forward using time-based helper
	void driveStraight50()
	{
		static constexpr double radius_error_correction = 0.002;
		const double driving_speed = driving_speed_;
		const double driving_timeF = 1.0 / (driving_speed * (wheel_radius_ - radius_error_correction));
		const double half_time = driving_timeF / 2.0;
		RCLCPP_INFO(get_logger(), "driveStraight50: driving +0.50 m (time %.3f s)", half_time);
		drive(driving_speed, driving_speed);
		rclcpp::sleep_for(std::chrono::milliseconds(static_cast<int>(half_time * 1000.0)));
		drive(0.0, 0.0);
		rclcpp::sleep_for(std::chrono::milliseconds(500));
		
		current_position_.x += 0.5 * std::cos(current_position_.rot);
		current_position_.y += 0.5 * std::sin(current_position_.rot);
	}

	// Precise 50cm backward using time-based helper
	void driveBack50()
	{
		static constexpr double backward_speed_factor = 1.2;
		const double driving_speed = driving_speed_;
		const double driving_timeB = 1.0 / (driving_speed * wheel_radius_);
		const double half_time = driving_timeB / 2.0;
		RCLCPP_INFO(get_logger(), "driveBack50: driving -0.50 m (time %.3f s)", half_time);
		drive(-driving_speed, -driving_speed);
		rclcpp::sleep_for(std::chrono::milliseconds(static_cast<int>(half_time * 1000.0)));
		drive(0.0, 0.0);
		rclcpp::sleep_for(std::chrono::milliseconds(500));
		
		current_position_.x -= 0.5 * std::cos(current_position_.rot);
		current_position_.y -= 0.5 * std::sin(current_position_.rot);
	}

	void alignToWall(const double wall_normal_rad)
	{
		// wall_normal_rad points directly at the wall — align to face it.
		const double wall_dir = wall_normal_rad;
		double best_turn = 0.0;
		double best_abs  = std::numeric_limits<double>::max();

		for (int k = 0; k < 4; ++k) {
			const double target = wall_dir + k * (M_PI / 2.0);
			const double turn   = normalizeAngle(target - current_position_.rot);
			if (std::fabs(turn) < best_abs) {
				best_abs  = std::fabs(turn);
				best_turn = turn;
			}
		}

		RCLCPP_INFO(
			get_logger(),
			"aligning parallel to wall: turning %.1f deg",
			best_turn * 180.0 / M_PI);

		turnDegrees(best_turn * 180.0 / M_PI);
	}

	void alignToCorner(
		const std::vector<wall_detection::Cluster> & clusters)
	{
		const auto [best_ptr, second_ptr] = selectTopTwoClusters(clusters);
		if (best_ptr == nullptr || second_ptr == nullptr) {
			return;
		}

		const wall_detection::Cluster & best = *best_ptr;
		const wall_detection::Cluster & second = *second_ptr;
		const double primary_rad = degreesToRadians(best.theta_deg);
		const double secondary_detected_rad = degreesToRadians(second.theta_deg);

		const double orthogonal_a = normalizeAngle(primary_rad + M_PI / 2.0);
		const double orthogonal_b = normalizeAngle(primary_rad - M_PI / 2.0);
		const double diff_a = std::fabs(normalizeAngle(secondary_detected_rad - orthogonal_a));
		const double diff_b = std::fabs(normalizeAngle(secondary_detected_rad - orthogonal_b));
		const double secondary_rad = (diff_a <= diff_b) ? orthogonal_a : orthogonal_b;

		RCLCPP_INFO(
			get_logger(),
			"aligning to corner: primary=%.1f deg, secondary=%.1f deg",
			primary_rad * 180.0 / M_PI,
			secondary_rad * 180.0 / M_PI);

		alignToWall(primary_rad);
	}

	std::pair<const wall_detection::Cluster *, const wall_detection::Cluster *> selectTopTwoClusters(
		const std::vector<wall_detection::Cluster> & clusters) const
	{
		if (clusters.size() < 2) {
			return {nullptr, nullptr};
		}

		const wall_detection::Cluster * best = &clusters[0];
		const wall_detection::Cluster * second = &clusters[1];

		if (second->score > best->score) {
			std::swap(best, second);
		}

		for (std::size_t i = 2; i < clusters.size(); ++i) {
			const wall_detection::Cluster * candidate = &clusters[i];
			if (candidate->score > best->score) {
				second = best;
				best = candidate;
			} else if (candidate->score > second->score) {
				second = candidate;
			}
		}

		return {best, second};
	}

	void turnDegrees(const double degrees)
	{
		const double angle_rad = degreesToRadians(degrees);
		const double turn_time =
			(wheel_base_ * std::abs(angle_rad)) / (turn_speed_ * 2.0 * wheel_radius_);

		RCLCPP_INFO(get_logger(), "turning %.1f degrees", degrees);

		if (degrees >= 0.0) drive(-turn_speed_,  turn_speed_);
		else                 drive( turn_speed_, -turn_speed_);

		rclcpp::sleep_for(
			std::chrono::milliseconds(static_cast<int>(turn_time * 1000.0)));
		drive(0.0, 0.0);

		current_position_.rot = normalizeAngle(current_position_.rot + angle_rad);
		rclcpp::sleep_for(std::chrono::milliseconds(500));
	}

	void drive(const double left, const double right)
	{
		auto req = std::make_shared<create_fundamentals::srv::DiffDrive::Request>();
		req->left  = left;
		req->right = right;
		client_->async_send_request(req);
	}

	void waitForService()
	{
		while (!client_->wait_for_service(std::chrono::seconds(1))) {
			RCLCPP_INFO(get_logger(), "waiting for /diff_drive");
		}
	}

	bool hasBothAxes(const wall_detection::Field & field) const
	{
		if (field.walls.size() < 4) {
			return false;
		}

		// extractField sets walls[0]/walls[2] from has_y_walls and
		// walls[1]/walls[3] from has_x_walls.
		const bool has_y = field.walls[0] || field.walls[2];
		const bool has_x = field.walls[1] || field.walls[3];
		return has_x && has_y;
	}

	double gridAlphaFromField(const wall_detection::Field & field) const
	{
		if (field.corners.size() < 2) {
			return current_position_.rot;
		}

		// corners[0] -> corners[1] is the bottom edge of the cell;
		// its angle in the world frame is the grid rotation alpha.
		return std::atan2(
			field.corners[1].y - field.corners[0].y,
			field.corners[1].x - field.corners[0].x);
	}

	void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
	{
		last_scan_ = *msg;
		has_scan_  = true;
	}

	sensor_msgs::msg::LaserScan waitForScan()
	{
		has_scan_ = false;
		while (rclcpp::ok() && !has_scan_) {
			rclcpp::spin_some(shared_from_this());
			rclcpp::sleep_for(std::chrono::milliseconds(50));
		}
		return last_scan_;
	}

	void addOriginMarker(
		visualization_msgs::msg::MarkerArray & marker_array,
		const std::string & frame_id)
	{
		visualization_msgs::msg::Marker marker;
		marker.header.frame_id    = frame_id;
		marker.header.stamp       = this->get_clock()->now();
		marker.ns                 = "wall_detection";
		marker.id                 = 0;
		marker.type               = visualization_msgs::msg::Marker::SPHERE;
		marker.action             = visualization_msgs::msg::Marker::ADD;
		marker.pose.position.x    = 0.0;
		marker.pose.position.y    = 0.0;
		marker.pose.position.z    = 0.0;
		marker.pose.orientation.w = 1.0;
		marker.scale.x = 0.15;
		marker.scale.y = 0.15;
		marker.scale.z = 0.15;
		marker.color.r = 0.0f;
		marker.color.g = 1.0f;
		marker.color.b = 0.0f;
		marker.color.a = 1.0f;
		marker_array.markers.push_back(marker);
	}

	void addPointMarker(
		const std::vector<wall_detection::Point2D> & points,
		visualization_msgs::msg::MarkerArray & marker_array,
		const std::string & frame_id)
	{
		visualization_msgs::msg::Marker marker;
		marker.header.frame_id    = frame_id;
		marker.header.stamp       = this->get_clock()->now();
		marker.ns                 = "wall_detection";
		marker.id                 = 1;
		marker.type               = visualization_msgs::msg::Marker::POINTS;
		marker.action             = visualization_msgs::msg::Marker::ADD;
		marker.pose.orientation.w = 1.0;
		marker.scale.x = 0.05;
		marker.scale.y = 0.05;
		marker.color.r = 0.0f;
		marker.color.g = 0.0f;
		marker.color.b = 1.0f;
		marker.color.a = 1.0f;
		for (std::size_t i = 0; i < points.size(); ++i) {
			geometry_msgs::msg::Point p;
			p.x = points[i].x;
			p.y = points[i].y;
			p.z = 0.0;
			marker.points.push_back(p);
		}
		marker_array.markers.push_back(marker);
	}

	void addWallMarkers(
		const std::vector<wall_detection::Cluster> & clusters,
		visualization_msgs::msg::MarkerArray & marker_array,
		const std::string & frame_id)
	{
		// Draw the fitted (cleaned) wall as a red line (after end-point removal)
		const double theta_rad = fitted_cluster_.theta_deg * M_PI / 180.0;
		const double rho       = fitted_cluster_.rho;
		const double x0 = rho * std::cos(theta_rad);
		const double y0 = rho * std::sin(theta_rad);
		const double dx = -std::sin(theta_rad);
		const double dy = std::cos(theta_rad);

		geometry_msgs::msg::Point p1, p2;
		p1.x = x0 - 3.0 * dx; p1.y = y0 - 3.0 * dy; p1.z = 0.0;
		p2.x = x0 + 3.0 * dx; p2.y = y0 + 3.0 * dy; p2.z = 0.0;

		visualization_msgs::msg::Marker marker;
		marker.header.frame_id    = frame_id;
		marker.header.stamp       = this->get_clock()->now();
		marker.ns                 = "wall_detection";
		marker.id                 = 100;
		marker.type               = visualization_msgs::msg::Marker::LINE_STRIP;
		marker.action             = visualization_msgs::msg::Marker::ADD;
		marker.pose.orientation.w = 1.0;
		marker.scale.x = 0.03;
		marker.color.r = 1.0f;  // RED for cleaned/fitted line
		marker.color.g = 0.0f;
		marker.color.b = 0.0f;
		marker.color.a = 1.0f;
		marker.points.push_back(p1);
		marker.points.push_back(p2);
		marker_array.markers.push_back(marker);
	}

	void publishVisualization(
		const std::vector<wall_detection::Point2D> & points,
		const std::vector<wall_detection::Cluster> & clusters,
		const std::string & frame_id)
	{
		visualization_msgs::msg::MarkerArray marker_array;

		visualization_msgs::msg::Marker clear_marker;
		clear_marker.header.frame_id = frame_id;
		clear_marker.header.stamp    = this->get_clock()->now();
		clear_marker.action          = visualization_msgs::msg::Marker::DELETEALL;
		marker_array.markers.push_back(clear_marker);

		addOriginMarker(marker_array, frame_id);
		addPointMarker(points, marker_array, frame_id);

		addWallMarkers(clusters, marker_array, frame_id);

		marker_pub_->publish(marker_array);
	}

	void publishFieldVisualization(
		const wall_detection::Field & field,
		const std::vector<wall_detection::Cluster> & clusters,
		const std::string & frame_id)
	{
		visualization_msgs::msg::MarkerArray marker_array;

		visualization_msgs::msg::Marker clear_marker;
		clear_marker.header.frame_id = frame_id;
		clear_marker.header.stamp    = this->get_clock()->now();
		clear_marker.action          = visualization_msgs::msg::Marker::DELETEALL;
		marker_array.markers.push_back(clear_marker);

		// Only visualize if we have valid field data
		if (field.corners.size() >= 2) {
			visualization_msgs::msg::Marker corner_marker;
			corner_marker.header.frame_id    = frame_id;
			corner_marker.header.stamp       = this->get_clock()->now();
			corner_marker.ns                 = "field_corners";
			corner_marker.id                 = 200;
			corner_marker.type               = visualization_msgs::msg::Marker::POINTS;
			corner_marker.action             = visualization_msgs::msg::Marker::ADD;
			corner_marker.pose.orientation.w = 1.0;
			corner_marker.scale.x = 0.08;
			corner_marker.scale.y = 0.08;
			corner_marker.color.r = 1.0f;
			corner_marker.color.g = 1.0f;
			corner_marker.color.b = 0.0f;
			corner_marker.color.a = 1.0f;
			
			for (const auto & corner : field.corners) {
				geometry_msgs::msg::Point p;
				p.x = corner.x;
				p.y = corner.y;
				p.z = 0.0;
				corner_marker.points.push_back(p);
			}
			marker_array.markers.push_back(corner_marker);

			visualization_msgs::msg::Marker wall_marker;
			wall_marker.header.frame_id    = frame_id;
			wall_marker.header.stamp       = this->get_clock()->now();
			wall_marker.ns                 = "field_walls";
			wall_marker.id                 = 201;
			wall_marker.type               = visualization_msgs::msg::Marker::LINE_STRIP;
			wall_marker.action             = visualization_msgs::msg::Marker::ADD;
			wall_marker.pose.orientation.w = 1.0;
			wall_marker.scale.x = 0.03;
			wall_marker.color.r = 1.0f;
			wall_marker.color.g = 1.0f;
			wall_marker.color.b = 0.0f;
			wall_marker.color.a = 0.5f;

			for (const auto & corner : field.corners) {
				geometry_msgs::msg::Point p;
				p.x = corner.x;
				p.y = corner.y;
				p.z = 0.0;
				wall_marker.points.push_back(p);
			}
			// Close the polygon
			if (!field.corners.empty()) {
				geometry_msgs::msg::Point p;
				p.x = field.corners[0].x;
				p.y = field.corners[0].y;
				p.z = 0.0;
				wall_marker.points.push_back(p);
			}
			marker_array.markers.push_back(wall_marker);
		}

		if (hasBothAxes(field) && clusters.size() >= 2) {
			addCornerAlignmentMarkers(field, clusters, marker_array, frame_id);
		}

		field_marker_pub_->publish(marker_array);
	}

	void addWallMarkersFromField(
		const wall_detection::Field & field,
		visualization_msgs::msg::MarkerArray & marker_array,
		const std::string & frame_id)
	{
		// Draw present walls from the field corners as red lines (ids 100..)
		visualization_msgs::msg::Marker marker;
		marker.header.frame_id    = frame_id;
		marker.header.stamp       = this->get_clock()->now();
		marker.ns                 = "wall_detection";
		marker.id                 = 100;
		marker.type               = visualization_msgs::msg::Marker::LINE_LIST;
		marker.action             = visualization_msgs::msg::Marker::ADD;
		marker.pose.orientation.w = 1.0;
		marker.scale.x = 0.03;
		marker.color.r = 1.0f;
		marker.color.g = 0.0f;
		marker.color.b = 0.0f;
		marker.color.a = 1.0f;

		for (std::size_t i = 0; i < field.walls.size(); ++i) {
			if (!field.walls[i]) continue;
			const std::size_t next = (i + 1) % field.corners.size();
			geometry_msgs::msg::Point start, end;
			start.x = field.corners[i].x; start.y = field.corners[i].y; start.z = 0.0;
			end.x   = field.corners[next].x; end.y = field.corners[next].y; end.z = 0.0;
			marker.points.push_back(start);
			marker.points.push_back(end);
		}

		if (!marker.points.empty()) marker_array.markers.push_back(marker);
	}

	void addCornerAlignmentMarkers(
		const wall_detection::Field & field,
		const std::vector<wall_detection::Cluster> & clusters,
		visualization_msgs::msg::MarkerArray & marker_array,
		const std::string & frame_id)
	{
		const auto [best_ptr, second_ptr] = selectTopTwoClusters(clusters);
		if (best_ptr == nullptr || second_ptr == nullptr) {
			return;
		}

		const wall_detection::Cluster & best = *best_ptr;
		const wall_detection::Cluster & second = *second_ptr;
		const double alpha_rad = degreesToRadians(best.theta_deg);
		const double second_detected_rad = degreesToRadians(second.theta_deg);
		const double orthogonal_a = normalizeAngle(alpha_rad + M_PI / 2.0);
		const double orthogonal_b = normalizeAngle(alpha_rad - M_PI / 2.0);
		const double diff_a = std::fabs(normalizeAngle(second_detected_rad - orthogonal_a));
		const double diff_b = std::fabs(normalizeAngle(second_detected_rad - orthogonal_b));
		const double beta_rad = (diff_a <= diff_b) ? orthogonal_a : orthogonal_b;

		const double half_length = 0.55;
		const double cos_a = std::cos(alpha_rad);
		const double sin_a = std::sin(alpha_rad);
		const double cos_b = std::cos(beta_rad);
		const double sin_b = std::sin(beta_rad);

		visualization_msgs::msg::Marker axis_marker;
		axis_marker.header.frame_id    = frame_id;
		axis_marker.header.stamp       = this->get_clock()->now();
		axis_marker.ns                 = "field";
		axis_marker.id                 = 204;
		axis_marker.type               = visualization_msgs::msg::Marker::LINE_LIST;
		axis_marker.action             = visualization_msgs::msg::Marker::ADD;
		axis_marker.pose.orientation.w = 1.0;
		axis_marker.scale.x            = 0.04;
		axis_marker.color.r            = 1.0f;
		axis_marker.color.g            = 0.0f;
		axis_marker.color.b            = 0.0f;
		axis_marker.color.a            = 1.0f;

		geometry_msgs::msg::Point a1, a2;
		a1.x = field.center.x - half_length * cos_a;
		a1.y = field.center.y - half_length * sin_a;
		a1.z = 0.0;
		a2.x = field.center.x + half_length * cos_a;
		a2.y = field.center.y + half_length * sin_a;
		a2.z = 0.0;
		axis_marker.points.push_back(a1);
		axis_marker.points.push_back(a2);

		geometry_msgs::msg::Point b1, b2;
		b1.x = field.center.x - half_length * cos_b;
		b1.y = field.center.y - half_length * sin_b;
		b1.z = 0.0;
		b2.x = field.center.x + half_length * cos_b;
		b2.y = field.center.y + half_length * sin_b;
		b2.z = 0.0;
		axis_marker.points.push_back(b1);
		axis_marker.points.push_back(b2);

		marker_array.markers.push_back(axis_marker);
	}

	Position current_position_ = {0.0, 0.0, 0.0};
	std::vector<wall_detection::Point2D> all_points_;
	wall_detection::Cluster fitted_cluster_;  // Fitted line after end-point clipping
	sensor_msgs::msg::LaserScan last_scan_;
	bool has_scan_ = false;

	rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
	rclcpp::Client<create_fundamentals::srv::DiffDrive>::SharedPtr client_;
	rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
	rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr field_marker_pub_;
};

int main(int argc, char ** argv)
{
	rclcpp::init(argc, argv);
	auto node = std::make_shared<GridAlignmentNode>();
	node->run();
	return 0;
}
