#include "rclcpp/rclcpp.hpp"

#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/string.hpp"

#include "lilac_fundamentals/msg/adaptive_cell.hpp"
#include "lilac_fundamentals/msg/cell.hpp"
#include "lilac_fundamentals/msg/cell_measurement_request.hpp"

#include "lilac_fundamentals/wall_detection/types.hpp"
#include "lilac_fundamentals/wall_detection/point_hough_table.hpp"
#include "lilac_fundamentals/wall_detection/clusterings.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

class AdaptiveCellRecorderNode : public rclcpp::Node
{
public:
	AdaptiveCellRecorderNode()
	: Node("adaptive_cell_recorder")
	{
		declare_parameter("sector_half_width_deg", 15.0);
		declare_parameter("theta_half_range_deg", 30.0);
		declare_parameter("theta_step_deg", 1.0);
		declare_parameter("rho_threshold", 0.01);
		declare_parameter("min_score", 15);
		declare_parameter("unknown_min_score", 8);

		declare_parameter("dist_front_min", 0.16);
		declare_parameter("dist_front_max", 0.36);
		declare_parameter("dist_side_min", 0.22);
		declare_parameter("dist_side_max", 0.46);

		declare_parameter("boundary_cell_length", 0.8);
		declare_parameter("boundary_cell_width", 0.8);
		declare_parameter("boundary_laser_offset_x", 0.12);
		declare_parameter("boundary_x_offset", 0.0);
		declare_parameter("boundary_max_used_range", 1.25);

		declare_parameter("boundary_front_x_tolerance", 0.10);
		declare_parameter("boundary_front_side_margin", 0.08);

		declare_parameter("boundary_side_y_tolerance", 0.10);
		declare_parameter("boundary_side_back_margin", 0.03);
		declare_parameter("boundary_side_front_margin", 0.08);

		declare_parameter("boundary_min_points_per_wall", 8);
		declare_parameter("boundary_min_wall_coverage", 0.18);
		declare_parameter("boundary_unknown_min_points_per_wall", 4);

		scan_sub_ =
			this->create_subscription<sensor_msgs::msg::LaserScan>(
				"/scan_filtered",
				10,
				std::bind(
					&AdaptiveCellRecorderNode::scanCallback,
					this,
					std::placeholders::_1));

		measure_request_sub_ =
			this->create_subscription<lilac_fundamentals::msg::CellMeasurementRequest>(
				"/cell_measurement_request",
				10,
				std::bind(
					&AdaptiveCellRecorderNode::measureRequestCallback,
					this,
					std::placeholders::_1));

		cell_record_pub_ =
			this->create_publisher<std_msgs::msg::String>(
				"/cell_record",
				10);

		cell_pub_ =
			this->create_publisher<lilac_fundamentals::msg::Cell>(
				"Cell",
				10);

		adaptive_cell_pub_ =
			this->create_publisher<lilac_fundamentals::msg::AdaptiveCell>(
				"/AdaptiveCell",
				10);
	}

	void run()
	{
		RCLCPP_INFO(
			this->get_logger(),
			"adaptive_cell_recorder ready");

		RCLCPP_INFO(
			this->get_logger(),
			"request topic: /cell_measurement_request");

		RCLCPP_INFO(
			this->get_logger(),
			"cell topic: Cell");

		while (rclcpp::ok()) {
			rclcpp::spin_some(shared_from_this());

			if (pending_measurement_) {
				pending_measurement_ =
					false;

				measureAndPublish();
			}

			rclcpp::sleep_for(
				std::chrono::milliseconds(50));
		}
	}

private:
	enum class WallResult
	{
		Wall,
		Unknown,
		Free
	};

	struct CenterSectorSpec
	{
		const char * name;
		double sector_center_deg;
		double theta_normal_center_deg;
		int32_t cell_label;
		double dist_min;
		double dist_max;
		bool use_y_axis;
	};

	struct CenterSectorResult
	{
		WallResult wall = WallResult::Free;
		bool has_cluster = false;
		double rho = 0.0;
		double theta_deg = 0.0;
		int score = 0;
		double intersect = 0.0;
		std::size_t point_count = 0;
	};

	struct BoundaryWallResult
	{
		WallResult wall = WallResult::Free;
		std::size_t point_count = 0;
		double coverage = 0.0;
		double mean_error = 0.0;
		double min_along = 0.0;
		double max_along = 0.0;
	};

	double getDouble(
		const std::string & name) const
	{
		return get_parameter(name).as_double();
	}

	int getInt(
		const std::string & name) const
	{
		return static_cast<int>(
			get_parameter(name).as_int());
	}

	static double degToRad(
		const double degrees)
	{
		return degrees * M_PI / 180.0;
	}

	static double normalizeAngle(
		double angle)
	{
		while (angle > M_PI) {
			angle -= 2.0 * M_PI;
		}

		while (angle <= -M_PI) {
			angle += 2.0 * M_PI;
		}

		return angle;
	}

	std::string measurementModeToString(
		const uint8_t mode)
	{
		if (mode ==
			lilac_fundamentals::msg::CellMeasurementRequest::CENTER)
		{
			return "center";
		}

		if (mode ==
			lilac_fundamentals::msg::CellMeasurementRequest::BOUNDARY)
		{
			return "boundary";
		}

		RCLCPP_WARN(
			this->get_logger(),
			"unknown measurement mode %u, using center",
			static_cast<unsigned int>(mode));

		return "center";
	}

	void scanCallback(
		const sensor_msgs::msg::LaserScan::SharedPtr msg)
	{
		last_scan_ =
			*msg;

		has_scan_ =
			true;
	}

	void measureRequestCallback(
		const lilac_fundamentals::msg::CellMeasurementRequest::SharedPtr msg)
	{
		request_back_is_free_ =
			msg->back_is_free;

		measurement_mode_ =
			measurementModeToString(
				msg->mode);

		pending_measurement_ =
			true;

		RCLCPP_INFO(
			this->get_logger(),
			"measure request received: mode=%s back_is_free=%d",
			measurement_mode_.c_str(),
			static_cast<int>(msg->back_is_free));
	}

	sensor_msgs::msg::LaserScan waitForScan()
	{
		has_scan_ =
			false;

		while (rclcpp::ok() && !has_scan_) {
			rclcpp::spin_some(shared_from_this());

			rclcpp::sleep_for(
				std::chrono::milliseconds(50));
		}

		return last_scan_;
	}

	std::string wallResultToString(
		const WallResult result) const
	{
		if (result == WallResult::Wall) {
			return "Wall";
		}

		if (result == WallResult::Unknown) {
			return "Unknown";
		}

		return "Free";
	}

	void publishError(
		const std::string & message)
	{
		std_msgs::msg::String output;
		output.data =
			"ERROR: " + message;

		cell_record_pub_->publish(output);

		RCLCPP_WARN(
			this->get_logger(),
			"%s",
			output.data.c_str());
	}

	std::vector<wall_detection::Point2D> collectCenterSectorPoints(
		const sensor_msgs::msg::LaserScan & scan,
		const double sector_center_deg,
		const double sector_half_width_deg)
	{
		std::vector<wall_detection::Point2D> points;

		const double center =
			degToRad(sector_center_deg);

		const double half =
			degToRad(sector_half_width_deg);

		for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
			const float range =
				scan.ranges[i];

			if (!std::isfinite(range)) {
				continue;
			}

			if (range < scan.range_min || range > scan.range_max) {
				continue;
			}

			const double angle =
				normalizeAngle(
					static_cast<double>(scan.angle_min) +
					static_cast<double>(i) *
					static_cast<double>(scan.angle_increment));

			const double diff =
				normalizeAngle(angle - center);

			if (std::fabs(diff) > half) {
				continue;
			}

			wall_detection::Point2D point;
			point.x =
				static_cast<double>(range) *
				std::cos(angle);

			point.y =
				static_cast<double>(range) *
				std::sin(angle);

			points.push_back(point);
		}

		return points;
	}

	CenterSectorResult evaluateCenterSector(
		const sensor_msgs::msg::LaserScan & scan,
		const CenterSectorSpec & spec,
		const double sector_half_width_deg,
		const double theta_half_range_deg,
		const double theta_step_deg,
		const double rho_threshold,
		const int min_score,
		const int unknown_min_score)
	{
		CenterSectorResult result;

		const std::vector<wall_detection::Point2D> points =
			collectCenterSectorPoints(
				scan,
				spec.sector_center_deg,
				sector_half_width_deg);

		result.point_count =
			points.size();

		if (static_cast<int>(points.size()) < unknown_min_score) {
			return result;
		}

		wall_detection::HoughConfig hough_config;
		hough_config.theta_min_deg =
			spec.theta_normal_center_deg - theta_half_range_deg;
		hough_config.theta_max_deg =
			spec.theta_normal_center_deg + theta_half_range_deg;
		hough_config.theta_step_deg =
			theta_step_deg;
		hough_config.rho_min = -2.0;
		hough_config.rho_max = 2.0;
		hough_config.rho_step = 0.01;

		const wall_detection::PointHoughTable table =
			wall_detection::buildPointHoughTable(
				points,
				hough_config);

		const int cluster_min_score =
			std::min(
				min_score,
				unknown_min_score);

		const std::vector<wall_detection::Cluster> clusters =
			wall_detection::findBestClusters(
				table,
				rho_threshold,
				cluster_min_score);

		if (clusters.empty()) {
			return result;
		}

		const wall_detection::Cluster * best =
			&clusters[0];

		for (std::size_t i = 1; i < clusters.size(); ++i) {
			if (clusters[i].score > best->score) {
				best = &clusters[i];
			}
		}

		result.has_cluster =
			true;
		result.rho =
			best->rho;
		result.theta_deg =
			best->theta_deg;
		result.score =
			best->score;

		const double theta =
			degToRad(best->theta_deg);

		double intersect_signed = 0.0;

		if (!spec.use_y_axis) {
			const double cos_t =
				std::cos(theta);

			if (std::fabs(cos_t) < 1e-6) {
				return result;
			}

			intersect_signed =
				best->rho / cos_t;
		} else {
			const double sin_t =
				std::sin(theta);

			if (std::fabs(sin_t) < 1e-6) {
				return result;
			}

			intersect_signed =
				best->rho / sin_t;
		}

		result.intersect =
			std::fabs(intersect_signed);

		if (result.intersect >= spec.dist_min &&
			result.intersect <= spec.dist_max)
		{
			if (result.score >= min_score) {
				result.wall =
					WallResult::Wall;
			} else if (result.score >= unknown_min_score) {
				result.wall =
					WallResult::Unknown;
			}
		}

		return result;
	}

	std::string formatCenterResult(
		const CenterSectorSpec & spec,
		const CenterSectorResult & result) const
	{
		std::ostringstream out;

		out
			<< spec.name
			<< "="
			<< wallResultToString(result.wall)
			<< "(score=";

		if (result.has_cluster) {
			out
				<< result.score;
		} else {
			out << 0;
		}

		out << ")";

		return out.str();
	}

	void measureCenterAndPublish(
		const sensor_msgs::msg::LaserScan & scan)
	{
		const double sector_half =
			getDouble("sector_half_width_deg");

		const double theta_half =
			getDouble("theta_half_range_deg");

		const double theta_step =
			getDouble("theta_step_deg");

		const double rho_threshold =
			getDouble("rho_threshold");

		const int min_score =
			getInt("min_score");

		const int unknown_min_score =
			getInt("unknown_min_score");

		const std::vector<CenterSectorSpec> sectors = {
			{"front", 0.0, 0.0,
				lilac_fundamentals::msg::Cell::TOP,
				getDouble("dist_front_min"),
				getDouble("dist_front_max"),
				false},
			{"left", 90.0, 90.0,
				lilac_fundamentals::msg::Cell::LEFT,
				getDouble("dist_side_min"),
				getDouble("dist_side_max"),
				true},
			{"right", -90.0, -90.0,
				lilac_fundamentals::msg::Cell::RIGHT,
				getDouble("dist_side_min"),
				getDouble("dist_side_max"),
				true},
		};

		lilac_fundamentals::msg::Cell cell_msg;
		lilac_fundamentals::msg::AdaptiveCell adaptive_cell_msg;
		std::ostringstream debug;
		debug << "mode=center";

		for (const CenterSectorSpec & sector : sectors) {
			const CenterSectorResult result =
				evaluateCenterSector(
					scan,
					sector,
					sector_half,
					theta_half,
					theta_step,
					rho_threshold,
					min_score,
					unknown_min_score);

			if (result.wall == WallResult::Wall) {
				cell_msg.walls.push_back(
					sector.cell_label);

				adaptive_cell_msg.walls.push_back(
					sector.cell_label);
			} else if (result.wall == WallResult::Unknown) {
				adaptive_cell_msg.unknown_walls.push_back(
					sector.cell_label);
			}

			debug
				<< " | "
				<< formatCenterResult(
					sector,
					result);
		}

		debug
			<< " | back=Unknown request_back_is_free="
			<< static_cast<int>(request_back_is_free_);

		publishDebugAndCell(
			debug.str(),
			cell_msg,
			adaptive_cell_msg);
	}

	std::vector<wall_detection::Point2D> collectBoundaryLocalPoints(
		const sensor_msgs::msg::LaserScan & scan)
	{
		std::vector<wall_detection::Point2D> points;

		const double laser_offset_x =
			getDouble("boundary_laser_offset_x");

		const double max_used_range =
			getDouble("boundary_max_used_range");

		for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
			const float range =
				scan.ranges[i];

			if (!std::isfinite(range)) {
				continue;
			}

			if (range < scan.range_min || range > scan.range_max) {
				continue;
			}

			if (max_used_range > 0.0 &&
				static_cast<double>(range) > max_used_range)
			{
				continue;
			}

			const double angle =
				normalizeAngle(
					static_cast<double>(scan.angle_min) +
					static_cast<double>(i) *
					static_cast<double>(scan.angle_increment));

			wall_detection::Point2D point;
			point.x =
				laser_offset_x +
				static_cast<double>(range) *
				std::cos(angle);

			point.y =
				static_cast<double>(range) *
				std::sin(angle);

			points.push_back(point);
		}

		return points;
	}

	BoundaryWallResult createBoundaryResult(
		const std::vector<double> & along_values,
		const double error_sum) const
	{
		BoundaryWallResult result;

		result.point_count =
			along_values.size();

		if (along_values.empty()) {
			return result;
		}

		const auto minmax =
			std::minmax_element(
				along_values.begin(),
				along_values.end());

		result.min_along =
			*minmax.first;

		result.max_along =
			*minmax.second;

		result.coverage =
			result.max_along -
			result.min_along;

		result.mean_error =
			error_sum /
			static_cast<double>(along_values.size());

		if (static_cast<int>(result.point_count) >=
			getInt("boundary_min_points_per_wall") &&
			result.coverage >= getDouble("boundary_min_wall_coverage"))
		{
			result.wall =
				WallResult::Wall;
		} else if (
			static_cast<int>(result.point_count) >=
			getInt("boundary_unknown_min_points_per_wall") &&
			result.coverage >= getDouble("boundary_min_wall_coverage"))
		{
			result.wall =
				WallResult::Unknown;
		}

		return result;
	}

	BoundaryWallResult evaluateBoundaryFrontWall(
		const std::vector<wall_detection::Point2D> & points)
	{
		const double target_x =
			getDouble("boundary_cell_length") -
			getDouble("boundary_x_offset");

		const double side_limit =
			0.5 * getDouble("boundary_cell_width") +
			getDouble("boundary_front_side_margin");

		const double tolerance =
			getDouble("boundary_front_x_tolerance");

		std::vector<double> along_values;
		double error_sum = 0.0;

		for (const wall_detection::Point2D & point : points) {
			if (std::fabs(point.y) > side_limit) {
				continue;
			}

			const double error =
				std::fabs(point.x - target_x);

			if (error > tolerance) {
				continue;
			}

			along_values.push_back(point.y);
			error_sum += error;
		}

		return createBoundaryResult(
			along_values,
			error_sum);
	}

	BoundaryWallResult evaluateBoundarySideWall(
		const std::vector<wall_detection::Point2D> & points,
		const double side_sign)
	{
		const double cell_length =
			getDouble("boundary_cell_length");

		const double cell_width =
			getDouble("boundary_cell_width");

		const double boundary_x_offset =
			getDouble("boundary_x_offset");

		const double target_y =
			side_sign * 0.5 * cell_width;

		const double target_back_x =
			-boundary_x_offset;

		const double target_front_x =
			cell_length -
			boundary_x_offset;

		const double min_x =
			target_back_x +
			getDouble("boundary_side_back_margin");

		const double max_x =
			target_front_x +
			getDouble("boundary_side_front_margin");

		const double tolerance =
			getDouble("boundary_side_y_tolerance");

		std::vector<double> along_values;
		double error_sum = 0.0;

		for (const wall_detection::Point2D & point : points) {
			if (point.x < min_x || point.x > max_x) {
				continue;
			}

			const double error =
				std::fabs(point.y - target_y);

			if (error > tolerance) {
				continue;
			}

			along_values.push_back(point.x);
			error_sum += error;
		}

		return createBoundaryResult(
			along_values,
			error_sum);
	}

	std::string formatBoundaryResult(
		const std::string & name,
		const BoundaryWallResult & result) const
	{
		std::ostringstream out;

		out
			<< name
			<< "="
			<< wallResultToString(result.wall)
			<< "(score="
			<< result.point_count
			<< ")";

		return out.str();
	}

	void measureBoundaryAndPublish(
		const sensor_msgs::msg::LaserScan & scan)
	{
		const std::vector<wall_detection::Point2D> points =
			collectBoundaryLocalPoints(scan);

		if (points.empty()) {
			publishError("no usable boundary scan points");
			return;
		}

		const BoundaryWallResult front =
			evaluateBoundaryFrontWall(points);

		const BoundaryWallResult left =
			evaluateBoundarySideWall(
				points,
				1.0);

		const BoundaryWallResult right =
			evaluateBoundarySideWall(
				points,
				-1.0);

		lilac_fundamentals::msg::Cell cell_msg;
		lilac_fundamentals::msg::AdaptiveCell adaptive_cell_msg;

		if (front.wall == WallResult::Wall) {
			cell_msg.walls.push_back(
				lilac_fundamentals::msg::Cell::TOP);

			adaptive_cell_msg.walls.push_back(
				lilac_fundamentals::msg::Cell::TOP);
		} else if (front.wall == WallResult::Unknown) {
			adaptive_cell_msg.unknown_walls.push_back(
				lilac_fundamentals::msg::Cell::TOP);
		}

		if (left.wall == WallResult::Wall) {
			cell_msg.walls.push_back(
				lilac_fundamentals::msg::Cell::LEFT);

			adaptive_cell_msg.walls.push_back(
				lilac_fundamentals::msg::Cell::LEFT);
		} else if (left.wall == WallResult::Unknown) {
			adaptive_cell_msg.unknown_walls.push_back(
				lilac_fundamentals::msg::Cell::LEFT);
		}

		if (right.wall == WallResult::Wall) {
			cell_msg.walls.push_back(
				lilac_fundamentals::msg::Cell::RIGHT);

			adaptive_cell_msg.walls.push_back(
				lilac_fundamentals::msg::Cell::RIGHT);
		} else if (right.wall == WallResult::Unknown) {
			adaptive_cell_msg.unknown_walls.push_back(
				lilac_fundamentals::msg::Cell::RIGHT);
		}

		const std::string debug =
			"mode=boundary | " +
			formatBoundaryResult("front", front) +
			" | " +
			formatBoundaryResult("left", left) +
			" | " +
			formatBoundaryResult("right", right) +
			" | back=Free(assumed) request_back_is_free=" +
			std::to_string(static_cast<int>(request_back_is_free_));

		publishDebugAndCell(
			debug,
			cell_msg,
			adaptive_cell_msg);
	}

	void publishDebugAndCell(
		const std::string & debug,
		const lilac_fundamentals::msg::Cell & cell_msg,
		const lilac_fundamentals::msg::AdaptiveCell & adaptive_cell_msg)
	{
		std_msgs::msg::String debug_msg;
		debug_msg.data =
			debug;

		cell_record_pub_->publish(debug_msg);

		RCLCPP_INFO(
			this->get_logger(),
			"%s",
			debug_msg.data.c_str());

		cell_pub_->publish(cell_msg);
		adaptive_cell_pub_->publish(adaptive_cell_msg);
	}

	void measureAndPublish()
	{
		const sensor_msgs::msg::LaserScan scan =
			waitForScan();

		if (scan.ranges.empty()) {
			publishError("empty scan");
			return;
		}

		if (measurement_mode_ == "boundary") {
			measureBoundaryAndPublish(scan);
			return;
		}

		measureCenterAndPublish(scan);
	}

	std::string measurement_mode_ = "center";

	rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
	rclcpp::Subscription<lilac_fundamentals::msg::CellMeasurementRequest>::SharedPtr measure_request_sub_;
	rclcpp::Publisher<std_msgs::msg::String>::SharedPtr cell_record_pub_;
	rclcpp::Publisher<lilac_fundamentals::msg::Cell>::SharedPtr cell_pub_;
	rclcpp::Publisher<lilac_fundamentals::msg::AdaptiveCell>::SharedPtr adaptive_cell_pub_;

	sensor_msgs::msg::LaserScan last_scan_;
	bool has_scan_ = false;

	bool pending_measurement_ = false;
	bool request_back_is_free_ = false;
};

int main(
	int argc,
	char ** argv)
{
	rclcpp::init(argc, argv);

	auto node =
		std::make_shared<AdaptiveCellRecorderNode>();

	node->run();

	rclcpp::shutdown();

	return 0;
}
