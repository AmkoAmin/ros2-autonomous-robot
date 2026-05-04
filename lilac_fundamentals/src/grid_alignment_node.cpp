#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "create_fundamentals/srv/diff_drive.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "lilac_fundamentals/wall_detection/node_detection.hpp"

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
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
		all_points_.clear();

		// ── Phase 1: 360° scan + wall detection ───────────────────────────
		RCLCPP_INFO(get_logger(), "[Phase 1] scanning...");

		scanAndAppend(0.0);
		turnDegrees(180.0);
		scanAndAppend(degreesToRadians(-30.0));

		const std::string frame_id = last_scan_.header.frame_id;

		wall_detection::FieldDetectionResult result =
			wall_detection::detectFieldFromPoints(all_points_);

		if (!result.success || result.selected_clusters.empty()) {
			RCLCPP_WARN(get_logger(), "[Phase 1] no wall detected: %s", result.message.c_str());
			rclcpp::shutdown();
			return;
		}

		RCLCPP_INFO(get_logger(), "[Phase 1] detected %zu wall(s)", result.selected_clusters.size());

		// ── Phase 2: align to nearest wall ────────────────────────────────
		RCLCPP_INFO(get_logger(), "[Phase 2] aligning to nearest wall...");

		const wall_detection::Cluster * nearest = &result.selected_clusters[0];
		for (std::size_t i = 1; i < result.selected_clusters.size(); ++i) {
			if (result.selected_clusters[i].rho < nearest->rho) {
				nearest = &result.selected_clusters[i];
			}
		}

		RCLCPP_INFO(
			get_logger(),
			"[Phase 2] nearest wall: theta=%.1f deg, rho=%.3f m",
			nearest->theta_deg,
			nearest->rho);

		alignToWall(nearest->theta_deg * M_PI / 180.0);

		// ── Phase 3: drive to 40cm from wall ──────────────────────────────
		RCLCPP_INFO(get_logger(), "[Phase 3] adjusting distance to wall...");

		static constexpr double sensor_offset = 0.12;
		static constexpr double target_dist   = 0.40 - sensor_offset;
		static constexpr double max_wall_dist = 1.5;

		const double wall_dist = getWallDistance();

		if (!std::isfinite(wall_dist) || wall_dist > max_wall_dist) {
			RCLCPP_WARN(get_logger(), "[Phase 3] no wall in front — skipping");
		} else {
			const double delta = wall_dist - target_dist;
			RCLCPP_INFO(get_logger(), "[Phase 3] wall at %.3f m — driving %.3f m", wall_dist, delta);
			driveDistance(delta);
		}

		// ── Phase 4: turn 90°, drive until side wall found ────────────────
		RCLCPP_INFO(get_logger(), "[Phase 4] turning and searching for side wall...");

		turnDegrees(90.0);

		static constexpr double drive_step     = 0.20;
		static constexpr double max_drive      = 5.0;
		static constexpr double wall_threshold = 1.5;

		double driven      = 0.0;
		double measurement = getWallDistance();

		while ((!std::isfinite(measurement) || measurement > wall_threshold)
			&& driven < max_drive)
		{
			driveDistance(drive_step);
			driven      += drive_step;
			measurement  = getWallDistance();
			RCLCPP_INFO(get_logger(), "[Phase 4] driven=%.2f m, front=%.3f m", driven, measurement);
		}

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

		while (rclcpp::ok()) {
			publishVisualization(all_points_, result.selected_clusters, frame_id);
			publishFieldVisualization(result.field, frame_id);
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
			if (!std::isfinite(r) || r <= scan.range_min || r >= scan.range_max) continue;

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
		for (std::size_t i = 0; i < clusters.size(); ++i) {
			const double theta_rad = clusters[i].theta_deg * M_PI / 180.0;
			const double rho       = clusters[i].rho;
			const double x0 = rho * std::cos(theta_rad);
			const double y0 = rho * std::sin(theta_rad);
			const double dx = -std::sin(theta_rad);
			const double dy =  std::cos(theta_rad);

			geometry_msgs::msg::Point p1, p2;
			p1.x = x0 - 3.0 * dx; p1.y = y0 - 3.0 * dy; p1.z = 0.0;
			p2.x = x0 + 3.0 * dx; p2.y = y0 + 3.0 * dy; p2.z = 0.0;

			visualization_msgs::msg::Marker marker;
			marker.header.frame_id    = frame_id;
			marker.header.stamp       = this->get_clock()->now();
			marker.ns                 = "wall_detection";
			marker.id                 = static_cast<int>(100 + i);
			marker.type               = visualization_msgs::msg::Marker::LINE_STRIP;
			marker.action             = visualization_msgs::msg::Marker::ADD;
			marker.pose.orientation.w = 1.0;
			marker.scale.x = 0.03;
			marker.color.r = 1.0f;
			marker.color.g = 0.0f;
			marker.color.b = 0.0f;
			marker.color.a = 1.0f;
			marker.points.push_back(p1);
			marker.points.push_back(p2);
			marker_array.markers.push_back(marker);
		}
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
		const std::string & frame_id)
	{
		visualization_msgs::msg::MarkerArray marker_array;

		visualization_msgs::msg::Marker clear_marker;
		clear_marker.header.frame_id = frame_id;
		clear_marker.header.stamp    = this->get_clock()->now();
		clear_marker.action          = visualization_msgs::msg::Marker::DELETEALL;
		marker_array.markers.push_back(clear_marker);

		visualization_msgs::msg::Marker corner_marker;
		corner_marker.header.frame_id    = frame_id;
		corner_marker.header.stamp       = this->get_clock()->now();
		corner_marker.ns                 = "field";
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
		for (std::size_t i = 0; i < field.corners.size(); ++i) {
			geometry_msgs::msg::Point p;
			p.x = field.corners[i].x;
			p.y = field.corners[i].y;
			p.z = 0.0;
			corner_marker.points.push_back(p);
		}
		marker_array.markers.push_back(corner_marker);

		visualization_msgs::msg::Marker present_wall_marker;
		present_wall_marker.header.frame_id    = frame_id;
		present_wall_marker.header.stamp       = this->get_clock()->now();
		present_wall_marker.ns                 = "field";
		present_wall_marker.id                 = 201;
		present_wall_marker.type               = visualization_msgs::msg::Marker::LINE_LIST;
		present_wall_marker.action             = visualization_msgs::msg::Marker::ADD;
		present_wall_marker.pose.orientation.w = 1.0;
		present_wall_marker.scale.x = 0.04;
		present_wall_marker.color.r = 1.0f;
		present_wall_marker.color.g = 1.0f;
		present_wall_marker.color.b = 0.0f;
		present_wall_marker.color.a = 1.0f;

		visualization_msgs::msg::Marker missing_wall_marker;
		missing_wall_marker.header.frame_id    = frame_id;
		missing_wall_marker.header.stamp       = this->get_clock()->now();
		missing_wall_marker.ns                 = "field";
		missing_wall_marker.id                 = 202;
		missing_wall_marker.type               = visualization_msgs::msg::Marker::LINE_LIST;
		missing_wall_marker.action             = visualization_msgs::msg::Marker::ADD;
		missing_wall_marker.pose.orientation.w = 1.0;
		missing_wall_marker.scale.x = 0.04;
		missing_wall_marker.color.r = 0.0f;
		missing_wall_marker.color.g = 1.0f;
		missing_wall_marker.color.b = 0.0f;
		missing_wall_marker.color.a = 1.0f;

		for (std::size_t i = 0; i < field.walls.size(); ++i) {
			const std::size_t next = (i + 1) % field.corners.size();
			geometry_msgs::msg::Point start, end;
			start.x = field.corners[i].x; start.y = field.corners[i].y; start.z = 0.0;
			end.x   = field.corners[next].x; end.y = field.corners[next].y; end.z = 0.0;
			if (field.walls[i]) {
				present_wall_marker.points.push_back(start);
				present_wall_marker.points.push_back(end);
			} else {
				missing_wall_marker.points.push_back(start);
				missing_wall_marker.points.push_back(end);
			}
		}
		marker_array.markers.push_back(present_wall_marker);
		marker_array.markers.push_back(missing_wall_marker);

		visualization_msgs::msg::Marker center_marker;
		center_marker.header.frame_id    = frame_id;
		center_marker.header.stamp       = this->get_clock()->now();
		center_marker.ns                 = "field";
		center_marker.id                 = 203;
		center_marker.type               = visualization_msgs::msg::Marker::SPHERE;
		center_marker.action             = visualization_msgs::msg::Marker::ADD;
		center_marker.pose.position.x    = field.center.x;
		center_marker.pose.position.y    = field.center.y;
		center_marker.pose.position.z    = 0.0;
		center_marker.pose.orientation.w = 1.0;
		center_marker.scale.x = 0.12;
		center_marker.scale.y = 0.12;
		center_marker.scale.z = 0.12;
		center_marker.color.r = 1.0f;
		center_marker.color.g = 0.5f;
		center_marker.color.b = 0.0f;
		center_marker.color.a = 1.0f;
		marker_array.markers.push_back(center_marker);

		field_marker_pub_->publish(marker_array);
	}

	Position current_position_ = {0.0, 0.0, 0.0};
	std::vector<wall_detection::Point2D> all_points_;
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
