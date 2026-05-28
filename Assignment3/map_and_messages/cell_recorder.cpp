#include "rclcpp/rclcpp.hpp"

#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"

#include "lilac_fundamentals/msg/cell.hpp"

#include "lilac_fundamentals/wall_detection/node_detection.hpp"
#include "lilac_fundamentals/wall_detection/aligning.hpp"
#include "lilac_fundamentals/wall_detection/cell_extraction.hpp"

#include <chrono>
#include <cmath>
#include <functional>
#include <string>
#include <vector>

class CellRecorderNode : public rclcpp::Node
{
public:
	CellRecorderNode()
	: Node("cell_recorder")
	{
		current_position_.x = 0.0;
		current_position_.y = 0.0;
		current_position_.rot = 0.0;

		declare_parameter("initial_x", 0.0);
		declare_parameter("initial_y", 0.0);
		declare_parameter("initial_rot_deg", 0.0);

		declare_parameter("laser_offset_x", 0.12);

		declare_parameter("theta_min_deg", -90.0);
		declare_parameter("theta_max_deg", 90.0);
		declare_parameter("theta_step_deg", 1.0);

		declare_parameter("rho_threshold", 0.004);
		declare_parameter("min_score", 70);
		declare_parameter("max_results", 4);
		declare_parameter("selection_min_score", 70);
		declare_parameter("min_theta_deg_distance", 50.0);
		declare_parameter("min_rho_distance", 0.5);

		declare_parameter("min_wall_length", 0.8);
		declare_parameter("parallel_angle_threshold_deg", 20.0);

		declare_parameter("grid_wall_distance", 0.8);
		declare_parameter("enable_grid_correction", false);

		declare_parameter("extract_grid_wall_length", 0.8);
		declare_parameter("extract_grid_parallel_angle_threshold_deg", 10.0);
		declare_parameter("extract_grid_radius", 2);

		declare_parameter("cell_wall_distance_tolerance", 0.05);
		declare_parameter("cell_wall_side_margin", 0.05);
		declare_parameter("cell_min_points_per_wall", 20);
		declare_parameter("cell_wall_projection_tolerance", 0.15);
		declare_parameter("cell_min_wall_coverage", 0.25);

		current_position_.x =
			getDouble("initial_x");

		current_position_.y =
			getDouble("initial_y");

		current_position_.rot =
			degreesToRadians(
				getDouble("initial_rot_deg"));

		scan_sub_ =
			this->create_subscription<sensor_msgs::msg::LaserScan>(
				"/scan_filtered",
				10,
				std::bind(
					&CellRecorderNode::scanCallback,
					this,
					std::placeholders::_1));

		measure_request_sub_ =
			this->create_subscription<std_msgs::msg::Bool>(
				"/measure_cell_request",
				10,
				std::bind(
					&CellRecorderNode::measureRequestCallback,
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
	}

	void run()
	{
		RCLCPP_INFO(
			this->get_logger(),
			"cell_recorder ready");

		RCLCPP_INFO(
			this->get_logger(),
			"request topic: /measure_cell_request");

		RCLCPP_INFO(
			this->get_logger(),
			"result topic: /cell_record");

		RCLCPP_INFO(
			this->get_logger(),
			"cell topic: Cell");

		while (rclcpp::ok()) {
			rclcpp::spin_some(shared_from_this());

			if (pending_measurement_) {
				const bool back_is_free =
					pending_back_is_free_;

				pending_measurement_ =
					false;

				measureAndPublishCellRecord(
					back_is_free);
			}

			rclcpp::sleep_for(
				std::chrono::milliseconds(50));
		}
	}

private:
	struct ScanPoint
	{
		double angle;
		double range;
	};

	struct Position
	{
		double x;
		double y;
		double rot;
	};

	double getDouble(
		const std::string & name)
	{
		return get_parameter(name).as_double();
	}

	int getInt(
		const std::string & name)
	{
		return static_cast<int>(
			get_parameter(name).as_int());
	}

	bool getBool(
		const std::string & name)
	{
		return get_parameter(name).as_bool();
	}

	double degreesToRadians(
		const double degrees) const
	{
		return degrees * M_PI / 180.0;
	}

	double normalizeAngle(
		double angle) const
	{
		while (angle > M_PI) {
			angle -= 2.0 * M_PI;
		}

		while (angle <= -M_PI) {
			angle += 2.0 * M_PI;
		}

		return angle;
	}

	ScanPoint createScanPoint(
		const double angle,
		const double range) const
	{
		ScanPoint point;
		point.angle =
			angle;
		point.range =
			range;

		return point;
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
		const std_msgs::msg::Bool::SharedPtr msg)
	{
		pending_back_is_free_ =
			msg->data;

		pending_measurement_ =
			true;

		RCLCPP_INFO(
			this->get_logger(),
			"measure request received: back_is_free=%d",
			static_cast<int>(msg->data));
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

	std::vector<ScanPoint> convertScanToScanPoints(
		const sensor_msgs::msg::LaserScan & scan) const
	{
		std::vector<ScanPoint> scan_points;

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
				static_cast<double>(scan.angle_min) +
				static_cast<double>(i) *
				static_cast<double>(scan.angle_increment);

			scan_points.push_back(
				createScanPoint(
					normalizeAngle(angle),
					static_cast<double>(range)));
		}

		return scan_points;
	}

	std::vector<ScanPoint> cutScan(
		const std::vector<ScanPoint> & scan_points) const
	{
		std::vector<ScanPoint> cut_points;

		for (const ScanPoint & point : scan_points) {
			if (point.angle >= -M_PI / 2.0 &&
				point.angle <= M_PI / 2.0)
			{
				cut_points.push_back(point);
			}
		}

		return cut_points;
	}

	std::vector<wall_detection::Point2D> convertScanPointsToPoint2D(
		const std::vector<ScanPoint> & scan_points,
		const Position & position,
		const double angle_offset)
	{
		std::vector<wall_detection::Point2D> points;

		const double laser_offset_x =
			getDouble("laser_offset_x");

		const double laser_x =
			position.x +
			laser_offset_x * std::cos(position.rot);

		const double laser_y =
			position.y +
			laser_offset_x * std::sin(position.rot);

		const double laser_rot =
			position.rot + angle_offset;

		for (const ScanPoint & scan_point : scan_points) {
			const double global_angle =
				laser_rot + scan_point.angle;

			wall_detection::Point2D point;
			point.x =
				laser_x +
				scan_point.range * std::cos(global_angle);

			point.y =
				laser_y +
				scan_point.range * std::sin(global_angle);

			points.push_back(point);
		}

		return points;
	}

	wall_detection::FieldDetectionConfig createFieldDetectionConfigFromParameters()
	{
		wall_detection::FieldDetectionConfig config;

		config.theta_min_deg =
			getDouble("theta_min_deg");

		config.theta_max_deg =
			getDouble("theta_max_deg");

		config.theta_step_deg =
			getDouble("theta_step_deg");

		config.rho_threshold =
			getDouble("rho_threshold");

		config.min_score =
			getInt("min_score");

		config.max_results =
			getInt("max_results");

		config.selection_min_score =
			getInt("selection_min_score");

		config.min_theta_deg_distance =
			getDouble("min_theta_deg_distance");

		config.min_rho_distance =
			getDouble("min_rho_distance");

		config.min_wall_length =
			getDouble("min_wall_length");

		config.parallel_angle_threshold_deg =
			getDouble("parallel_angle_threshold_deg");

		config.grid_wall_distance =
			getDouble("grid_wall_distance");

		config.enable_grid_correction =
			getBool("enable_grid_correction");

		return config;
	}

	wall_detection::CellExtractionConfig createCellExtractionConfigFromParameters(
		const bool back_is_free)
	{
		wall_detection::CellExtractionConfig config;

		config.wall_distance_tolerance =
			getDouble("cell_wall_distance_tolerance");

		config.wall_side_margin =
			getDouble("cell_wall_side_margin");

		config.min_points_per_wall =
			getInt("cell_min_points_per_wall");

		config.wall_projection_tolerance =
			getDouble("cell_wall_projection_tolerance");

		config.min_wall_coverage =
			getDouble("cell_min_wall_coverage");

		config.back_is_free =
			back_is_free;

		return config;
	}

	double dotPoint(
		const wall_detection::Point2D & first,
		const wall_detection::Point2D & second) const
	{
		return first.x * second.x + first.y * second.y;
	}

	wall_detection::GridDirection getGridDirectionFromRobotRotation(
		const wall_detection::Grid & grid) const
	{
		wall_detection::Point2D robot_heading;
		robot_heading.x =
			std::cos(current_position_.rot);
		robot_heading.y =
			std::sin(current_position_.rot);

		const double main_positive_score =
			dotPoint(
				robot_heading,
				grid.main_direction);

		const double normal_positive_score =
			dotPoint(
				robot_heading,
				grid.normal_direction);

		const double main_negative_score =
			-dotPoint(
				robot_heading,
				grid.main_direction);

		const double normal_negative_score =
			-dotPoint(
				robot_heading,
				grid.normal_direction);

		double best_score =
			main_positive_score;

		wall_detection::GridDirection best_direction =
			wall_detection::GridDirection::MainPositive;

		if (normal_positive_score > best_score) {
			best_score =
				normal_positive_score;

			best_direction =
				wall_detection::GridDirection::NormalPositive;
		}

		if (main_negative_score > best_score) {
			best_score =
				main_negative_score;

			best_direction =
				wall_detection::GridDirection::MainNegative;
		}

		if (normal_negative_score > best_score) {
			best_direction =
				wall_detection::GridDirection::NormalNegative;
		}

		return best_direction;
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

	void measureAndPublishCellRecord(
		const bool back_is_free)
	{
		const sensor_msgs::msg::LaserScan front_scan =
			waitForScan();

		const std::vector<ScanPoint> front_scan_points =
			cutScan(
				convertScanToScanPoints(
					front_scan));

		const std::vector<wall_detection::Point2D> front_points =
			convertScanPointsToPoint2D(
				front_scan_points,
				current_position_,
				0.0);

		if (front_points.empty()) {
			publishError("no front scan points");
			return;
		}

		const wall_detection::FieldDetectionConfig field_config =
			createFieldDetectionConfigFromParameters();

		const wall_detection::FieldDetectionResult field_result =
			wall_detection::detectFieldFromPoints(
				front_points,
				field_config);

		if (!field_result.success) {
			publishError(
				"field detection failed: " +
				field_result.message);
			return;
		}

		const wall_detection::Grid grid =
			wall_detection::extractGrid(
				field_result.selected_clusters,
				getDouble("extract_grid_wall_length"),
				getDouble("extract_grid_parallel_angle_threshold_deg"),
				getInt("extract_grid_radius"));

		const wall_detection::GridDirection view_direction =
			getGridDirectionFromRobotRotation(grid);

		wall_detection::Point2D robot_position;
		robot_position.x =
			current_position_.x;
		robot_position.y =
			current_position_.y;

		const wall_detection::CellExtractionConfig cell_config =
			createCellExtractionConfigFromParameters(
				back_is_free);

		const wall_detection::CellExtractionResult cell_result =
			wall_detection::extractObservedCell(
				front_points,
				grid,
				robot_position,
				view_direction,
				cell_config);

		if (!cell_result.success) {
			publishError("cell extraction failed");
			return;
		}

		const std::vector<wall_detection::GeneratedCellCase> generated_cell_cases =
			wall_detection::generateCellCases(
				cell_result.cell);

		std_msgs::msg::String output;
		output.data =
			"view_direction=" +
			wall_detection::gridDirectionToString(view_direction) +
			" observed=" +
			wall_detection::observedCellToString(cell_result.cell) +
			" cases=" +
			wall_detection::generatedCellCasesToString(
				generated_cell_cases);

		cell_record_pub_->publish(output);

		RCLCPP_INFO(
			this->get_logger(),
			"%s",
			output.data.c_str());

		publishCellMessage(
			cell_result.cell);
	}

	void publishCellMessage(
		const wall_detection::ObservedCell & observed)
	{
		lilac_fundamentals::msg::Cell cell_msg;

		if (observed.front == wall_detection::WallState::Wall) {
			cell_msg.walls.push_back(
				lilac_fundamentals::msg::Cell::TOP);
		}
		if (observed.right == wall_detection::WallState::Wall) {
			cell_msg.walls.push_back(
				lilac_fundamentals::msg::Cell::RIGHT);
		}
		if (observed.back == wall_detection::WallState::Wall) {
			cell_msg.walls.push_back(
				lilac_fundamentals::msg::Cell::BOTTOM);
		}
		if (observed.left == wall_detection::WallState::Wall) {
			cell_msg.walls.push_back(
				lilac_fundamentals::msg::Cell::LEFT);
		}

		cell_pub_->publish(cell_msg);
	}

	Position current_position_;

	rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
	rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr measure_request_sub_;
	rclcpp::Publisher<std_msgs::msg::String>::SharedPtr cell_record_pub_;
	rclcpp::Publisher<lilac_fundamentals::msg::Cell>::SharedPtr cell_pub_;

	sensor_msgs::msg::LaserScan last_scan_;
	bool has_scan_ = false;

	bool pending_measurement_ = false;
	bool pending_back_is_free_ = false;
};

int main(
	int argc,
	char ** argv)
{
	rclcpp::init(argc, argv);

	auto node =
		std::make_shared<CellRecorderNode>();

	node->run();

	rclcpp::shutdown();

	return 0;
}