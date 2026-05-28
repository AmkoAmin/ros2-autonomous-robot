#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "create_fundamentals/srv/diff_drive.hpp"

#include "geometry_msgs/msg/point.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

#include "lilac_fundamentals/wall_detection/node_detection.hpp"
#include "lilac_fundamentals/wall_detection/aligning.hpp"
#include "lilac_fundamentals/wall_detection/cell_extraction.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include <vector>

class MeasureTurnMeasureNode : public rclcpp::Node
{
public:
	MeasureTurnMeasureNode()
	: Node("measure_turn_measure")
	{
		current_position_.x = 0.0;
		current_position_.y = 0.0;
		current_position_.rot = 0.0;

		declare_parameter("wheel_radius", 0.0326);
		declare_parameter("wheel_base", 0.264);
		declare_parameter("radius_error_correction", 0.002);
		declare_parameter("turn_speed", 6.0);
		declare_parameter("turn_time_factor", 0.968);

		declare_parameter("theta_min_deg", -90.0);
		declare_parameter("theta_max_deg", 90.0);
		declare_parameter("theta_step_deg", 1.0);

		declare_parameter("rho_threshold", 0.004);
		declare_parameter("min_score", 70.0);

		declare_parameter("max_results", 4);
		declare_parameter("selection_min_score", 70.0);
		declare_parameter("min_theta_deg_distance", 50.0);
		declare_parameter("min_rho_distance", 0.5);

		declare_parameter("min_wall_length", 0.8);
		declare_parameter("parallel_angle_threshold_deg", 20.0);

		declare_parameter("grid_wall_distance", 0.8);
		declare_parameter("enable_grid_correction", false);

		declare_parameter("extract_grid_wall_length", 0.8);
		declare_parameter("extract_grid_parallel_angle_threshold_deg", 10.0);
		declare_parameter("extract_grid_radius", 3);

		declare_parameter("cell_wall_distance_tolerance", 0.08);
		declare_parameter("cell_wall_side_margin", 0.10);
		declare_parameter("cell_min_points_per_wall", 50);
		declare_parameter("cell_view_direction", 0);
		declare_parameter("cell_back_is_free", false);
		
		declare_parameter("cell_wall_projection_tolerance", 0.15);
		declare_parameter("cell_min_wall_coverage", 0.25);

		client_ = this->create_client<create_fundamentals::srv::DiffDrive>(
			"/diff_drive");

		scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
			"/scan_filtered",
			10,
			std::bind(
				&MeasureTurnMeasureNode::scanCallback,
				this,
				std::placeholders::_1));

		marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
			"wall_detection_markers",
			10);

		field_marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
			"field_markers",
			10);

		grid_marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
			"grid_markers",
			10);

		cell_marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
			"cell_markers",
			10);
			
		projection_marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
				"projection_markers",
				10);
	}

	void run()
	{
		waitForService();

		all_points_.clear();

		RCLCPP_INFO(this->get_logger(), "waiting for front scan");
		const sensor_msgs::msg::LaserScan front_scan = waitForScan();

		const std::vector<ScanPoint> front_scan_points =
			cutScan(convertScanToScanPoints(front_scan));

		const std::vector<wall_detection::Point2D> front_points =
			convertScanPointsToPoint2D(
				front_scan_points,
				current_position_,
				0.0);

		for (const wall_detection::Point2D & point : front_points) {
			all_points_.push_back(point);
		}

		const wall_detection::FieldDetectionConfig field_config =
			createFieldDetectionConfigFromParameters();

		logFieldDetectionConfig(field_config);

		const wall_detection::FieldDetectionResult result =
			wall_detection::detectFieldFromPoints(
				all_points_,
				field_config);

		if (!result.success) {
			RCLCPP_INFO(
				this->get_logger(),
				"%s",
				result.message.c_str());

			rclcpp::shutdown();
			return;
		}

		const double wall_length =
			getDouble("extract_grid_wall_length");

		const double grid_parallel_angle_threshold_deg =
			getDouble("extract_grid_parallel_angle_threshold_deg");

		const int grid_radius =
			getInt("extract_grid_radius");

		const wall_detection::Grid grid =
			wall_detection::extractGrid(
				result.selected_clusters,
				wall_length,
				grid_parallel_angle_threshold_deg,
				grid_radius);

		const wall_detection::CellExtractionConfig cell_config =
			createCellExtractionConfigFromParameters();

		const wall_detection::GridDirection view_direction =
			getGridDirectionFromRobotRotation(grid);
			
		wall_detection::Point2D robot_position;
		robot_position.x = current_position_.x;
		robot_position.y = current_position_.y;

		const wall_detection::CellExtractionResult cell_result =
			wall_detection::extractObservedCell(
				front_points,
				grid,
				robot_position,
				view_direction,
				cell_config);

		RCLCPP_INFO(
			this->get_logger(),
			"field center: x=%.3f y=%.3f",
			result.field.center.x,
			result.field.center.y);

		RCLCPP_INFO(
			this->get_logger(),
			"grid origin: x=%.3f y=%.3f",
			grid.origin.x,
			grid.origin.y);

		RCLCPP_INFO(
			this->get_logger(),
			"main direction: x=%.3f y=%.3f",
			grid.main_direction.x,
			grid.main_direction.y);

		RCLCPP_INFO(
			this->get_logger(),
			"normal direction: x=%.3f y=%.3f",
			grid.normal_direction.x,
			grid.normal_direction.y);

		RCLCPP_INFO(
			this->get_logger(),
			"grid points: %zu",
			grid.points.size());

		logCellExtractionResult(
			cell_config,
			view_direction,
			cell_result);
			
		if (cell_result.success) {
			const std::vector<wall_detection::GeneratedCellCase> generated_cell_cases =
				wall_detection::generateCellCases(
					cell_result.cell);

			RCLCPP_INFO(
				this->get_logger(),
				"generated cell cases: %s",
				wall_detection::generatedCellCasesToString(
					generated_cell_cases).c_str());
		}

		while (rclcpp::ok()) {
			publishVisualization(
				all_points_,
				result.selected_clusters,
				front_scan.header.frame_id);

			publishFieldVisualization(
				result.field,
				front_scan.header.frame_id);

			publishGridVisualization(
				grid,
				front_scan.header.frame_id);

			publishCellVisualization(
				grid,
				cell_result,
				view_direction,
				front_scan.header.frame_id);
				
			publishProjectionVisualization(
				cell_result,
				front_scan.header.frame_id);

			rclcpp::spin_some(shared_from_this());
			rclcpp::sleep_for(std::chrono::milliseconds(500));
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

	ScanPoint createScanPoint(
		const double angle,
		const double range) const
	{
		ScanPoint point;
		point.angle = angle;
		point.range = range;
		return point;
	}

	bool getBool(
		const std::string & name)
	{
		return get_parameter(name).as_bool();
	}

	double getDouble(
		const std::string & name)
	{
		return get_parameter(name).as_double();
	}

	int getInt(
		const std::string & name)
	{
		return static_cast<int>(get_parameter(name).as_int());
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
			getDouble("min_score");

		config.max_results =
			getInt("max_results");

		config.selection_min_score =
			getDouble("selection_min_score");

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

	wall_detection::CellExtractionConfig createCellExtractionConfigFromParameters()
	{
		wall_detection::CellExtractionConfig config;

		config.wall_distance_tolerance =
			getDouble("cell_wall_distance_tolerance");

		config.wall_side_margin =
			getDouble("cell_wall_side_margin");

		config.min_points_per_wall =
			getInt("cell_min_points_per_wall");

		config.back_is_free =
			getBool("cell_back_is_free");
			
		config.wall_projection_tolerance =
			getDouble("cell_wall_projection_tolerance");

		config.min_wall_coverage =
			getDouble("cell_min_wall_coverage");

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
		robot_heading.x = std::cos(current_position_.rot);
		robot_heading.y = std::sin(current_position_.rot);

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

		double best_score = main_positive_score;
		wall_detection::GridDirection best_direction =
			wall_detection::GridDirection::MainPositive;

		if (normal_positive_score > best_score) {
			best_score = normal_positive_score;
			best_direction = wall_detection::GridDirection::NormalPositive;
		}

		if (main_negative_score > best_score) {
			best_score = main_negative_score;
			best_direction = wall_detection::GridDirection::MainNegative;
		}

		if (normal_negative_score > best_score) {
			best_direction = wall_detection::GridDirection::NormalNegative;
		}

		return best_direction;
	}

	void logFieldDetectionConfig(
		const wall_detection::FieldDetectionConfig & config)
	{
		RCLCPP_INFO(
			this->get_logger(),
			"Hough config: theta=[%.1f, %.1f] step=%.2f rho_threshold=%.4f min_score=%d",
			config.theta_min_deg,
			config.theta_max_deg,
			config.theta_step_deg,
			config.rho_threshold,
			config.min_score);

		RCLCPP_INFO(
			this->get_logger(),
			"Selection config: max_results=%d selection_min_score=%d min_theta_distance=%.1f min_rho_distance=%.3f",
			config.max_results,
			config.selection_min_score,
			config.min_theta_deg_distance,
			config.min_rho_distance);

		RCLCPP_INFO(
			this->get_logger(),
			"Field config: min_wall_length=%.3f parallel_angle_threshold=%.1f grid_wall_distance=%.3f enable_grid_correction=%d",
			config.min_wall_length,
			config.parallel_angle_threshold_deg,
			config.grid_wall_distance,
			static_cast<int>(config.enable_grid_correction));
	}

	void logCellExtractionResult(
		const wall_detection::CellExtractionConfig & config,
		const wall_detection::GridDirection view_direction,
		const wall_detection::CellExtractionResult & result)
	{
		RCLCPP_INFO(
			this->get_logger(),
			"cell config: tolerance=%.3f side_margin=%.3f min_points=%d view_direction=%s",
			config.wall_distance_tolerance,
			config.wall_side_margin,
			config.min_points_per_wall,
			wall_detection::gridDirectionToString(view_direction).c_str());

		if (!result.success) {
			RCLCPP_WARN(
				this->get_logger(),
				"cell extraction failed");
			return;
		}

		RCLCPP_INFO(
			this->get_logger(),
			"cell center: x=%.3f y=%.3f",
			result.cell_center.x,
			result.cell_center.y);

		RCLCPP_INFO(
			this->get_logger(),
			"cell points: front=%d right=%d back=%d left=%d",
			result.front_points,
			result.right_points,
			result.back_points,
			result.left_points);

		RCLCPP_INFO(
			this->get_logger(),
			"observed cell: %s",
			wall_detection::observedCellToString(result.cell).c_str());
	}

	double effectiveWheelRadius()
	{
		return getDouble("wheel_radius") - getDouble("radius_error_correction");
	}

	double turn180Time()
	{
		const double turn_speed = getDouble("turn_speed");

		return (
			getDouble("wheel_base") * M_PI
		) / (
			(turn_speed * 2.0) * effectiveWheelRadius()
		);
	}

	void sleepSeconds(
		const double seconds)
	{
		rclcpp::sleep_for(
			std::chrono::milliseconds(
				static_cast<int>(seconds * 1000.0)));
	}

	std::vector<ScanPoint> convertScanToScanPoints(
		const sensor_msgs::msg::LaserScan & scan) const
	{
		std::vector<ScanPoint> scan_points;

		for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
			const float range = scan.ranges[i];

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

		for (std::size_t i = 0; i < scan_points.size(); ++i) {
			if (scan_points[i].angle >= -M_PI / 2.0 &&
				scan_points[i].angle <= M_PI / 2.0)
			{
				cut_points.push_back(scan_points[i]);
			}
		}

		return cut_points;
	}

	void appendGlobalPoints(
		const std::vector<ScanPoint> & scan_points,
		const Position & position,
		const double angle_offset)
	{
		const std::vector<wall_detection::Point2D> points =
			convertScanPointsToPoint2D(
				scan_points,
				position,
				angle_offset);

		for (std::size_t i = 0; i < points.size(); ++i) {
			all_points_.push_back(points[i]);
		}
	}

	std::vector<wall_detection::Point2D> convertScanPointsToPoint2D(
		const std::vector<ScanPoint> & scan_points,
		const Position & position,
		const double angle_offset) const
	{
		std::vector<wall_detection::Point2D> points;

		const double laser_offset_x = 0.12;

		const double laser_x =
			position.x + laser_offset_x * std::cos(position.rot);

		const double laser_y =
			position.y + laser_offset_x * std::sin(position.rot);

		const double laser_rot =
			position.rot + angle_offset;

		for (std::size_t i = 0; i < scan_points.size(); ++i) {
			const double global_angle =
				laser_rot + scan_points[i].angle;

			wall_detection::Point2D point;
			point.x =
				laser_x + scan_points[i].range * std::cos(global_angle);
			point.y =
				laser_y + scan_points[i].range * std::sin(global_angle);

			points.push_back(point);
		}

		return points;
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

	void turnDegrees(
		const double degrees)
	{
		const double turn_speed = getDouble("turn_speed");
		const double turn_time_factor = getDouble("turn_time_factor");

		const double duration =
			turn180Time() *
			(std::abs(degrees) / 180.0) *
			turn_time_factor;

		RCLCPP_INFO(
			this->get_logger(),
			"turning %.1f degrees duration=%.3f",
			degrees,
			duration);

		if (degrees >= 0.0) {
			drive(-turn_speed, turn_speed);
		} else {
			drive(turn_speed, -turn_speed);
		}

		sleepSeconds(duration);

		drive(0.0, 0.0);

		current_position_.rot =
			normalizeAngle(
				current_position_.rot +
				degreesToRadians(degrees));

		rclcpp::sleep_for(std::chrono::milliseconds(500));

		RCLCPP_INFO(
			this->get_logger(),
			"current pose: x=%.3f y=%.3f rot=%.3f",
			current_position_.x,
			current_position_.y,
			current_position_.rot);
	}

	void scanCallback(
		const sensor_msgs::msg::LaserScan::SharedPtr msg)
	{
		last_scan_ = *msg;
		has_scan_ = true;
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

	void waitForService()
	{
		while (!client_->wait_for_service(std::chrono::seconds(1))) {
			RCLCPP_INFO(
				this->get_logger(),
				"waiting for /diff_drive");
		}
	}

	void drive(
		const double left,
		const double right)
	{
		auto request =
			std::make_shared<create_fundamentals::srv::DiffDrive::Request>();

		request->left = left;
		request->right = right;

		client_->async_send_request(request);
	}

	wall_detection::Point2D scalePoint(
		const wall_detection::Point2D & point,
		const double factor) const
	{
		wall_detection::Point2D result;
		result.x = point.x * factor;
		result.y = point.y * factor;
		return result;
	}

	wall_detection::Point2D addPoints(
		const wall_detection::Point2D & first,
		const wall_detection::Point2D & second) const
	{
		wall_detection::Point2D result;
		result.x = first.x + second.x;
		result.y = first.y + second.y;
		return result;
	}

	wall_detection::Point2D getForwardVector(
		const wall_detection::Grid & grid,
		const wall_detection::GridDirection direction) const
	{
		if (direction == wall_detection::GridDirection::MainPositive) {
			return grid.main_direction;
		}

		if (direction == wall_detection::GridDirection::NormalPositive) {
			return grid.normal_direction;
		}

		if (direction == wall_detection::GridDirection::MainNegative) {
			return scalePoint(grid.main_direction, -1.0);
		}

		return scalePoint(grid.normal_direction, -1.0);
	}

	wall_detection::Point2D getRightVector(
		const wall_detection::Grid & grid,
		const wall_detection::GridDirection direction) const
	{
		if (direction == wall_detection::GridDirection::MainPositive) {
			return scalePoint(grid.normal_direction, -1.0);
		}

		if (direction == wall_detection::GridDirection::NormalPositive) {
			return grid.main_direction;
		}

		if (direction == wall_detection::GridDirection::MainNegative) {
			return grid.normal_direction;
		}

		return scalePoint(grid.main_direction, -1.0);
	}

	void setColorForWallState(
		visualization_msgs::msg::Marker & marker,
		const wall_detection::WallState state)
	{
		if (state == wall_detection::WallState::Wall) {
			marker.color.r = 1.0f;
			marker.color.g = 0.0f;
			marker.color.b = 0.0f;
			marker.color.a = 1.0f;
			return;
		}

		if (state == wall_detection::WallState::Free) {
			marker.color.r = 0.0f;
			marker.color.g = 1.0f;
			marker.color.b = 0.0f;
			marker.color.a = 1.0f;
			return;
		}

		marker.color.r = 1.0f;
		marker.color.g = 0.5f;
		marker.color.b = 0.0f;
		marker.color.a = 1.0f;
	}

	void addCellWallMarker(
		visualization_msgs::msg::MarkerArray & marker_array,
		const std::string & frame_id,
		const int id,
		const wall_detection::Point2D & start_point,
		const wall_detection::Point2D & end_point,
		const wall_detection::WallState state)
	{
		visualization_msgs::msg::Marker marker;

		marker.header.frame_id = frame_id;
		marker.header.stamp = this->get_clock()->now();
		marker.ns = "cell";
		marker.id = id;
		marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
		marker.action = visualization_msgs::msg::Marker::ADD;

		marker.pose.orientation.w = 1.0;
		marker.scale.x = 0.08;

		setColorForWallState(
			marker,
			state);

		geometry_msgs::msg::Point start;
		start.x = start_point.x;
		start.y = start_point.y;
		start.z = 0.08;

		geometry_msgs::msg::Point end;
		end.x = end_point.x;
		end.y = end_point.y;
		end.z = 0.08;

		marker.points.push_back(start);
		marker.points.push_back(end);

		marker_array.markers.push_back(marker);
	}

	void addCellCenterMarker(
		visualization_msgs::msg::MarkerArray & marker_array,
		const wall_detection::CellExtractionResult & cell_result,
		const std::string & frame_id)
	{
		visualization_msgs::msg::Marker marker;

		marker.header.frame_id = frame_id;
		marker.header.stamp = this->get_clock()->now();
		marker.ns = "cell";
		marker.id = 405;
		marker.type = visualization_msgs::msg::Marker::SPHERE;
		marker.action = visualization_msgs::msg::Marker::ADD;

		marker.pose.position.x = cell_result.cell_center.x;
		marker.pose.position.y = cell_result.cell_center.y;
		marker.pose.position.z = 0.08;
		marker.pose.orientation.w = 1.0;

		marker.scale.x = 0.12;
		marker.scale.y = 0.12;
		marker.scale.z = 0.12;

		marker.color.r = 0.8f;
		marker.color.g = 0.0f;
		marker.color.b = 1.0f;
		marker.color.a = 1.0f;

		marker_array.markers.push_back(marker);
	}

	void addObservedCellMarkers(
		visualization_msgs::msg::MarkerArray & marker_array,
		const wall_detection::Grid & grid,
		const wall_detection::CellExtractionResult & cell_result,
		const wall_detection::GridDirection view_direction,
		const std::string & frame_id)
	{
		if (!cell_result.success || grid.spacing <= 0.0) {
			return;
		}

		const wall_detection::Point2D forward =
			getForwardVector(
				grid,
				view_direction);

		const wall_detection::Point2D right =
			getRightVector(
				grid,
				view_direction);

		const double half_spacing =
			0.5 * grid.spacing;

		const wall_detection::Point2D front_center =
			addPoints(
				cell_result.cell_center,
				scalePoint(forward, half_spacing));

		const wall_detection::Point2D back_center =
			addPoints(
				cell_result.cell_center,
				scalePoint(forward, -half_spacing));

		const wall_detection::Point2D right_center =
			addPoints(
				cell_result.cell_center,
				scalePoint(right, half_spacing));

		const wall_detection::Point2D left_center =
			addPoints(
				cell_result.cell_center,
				scalePoint(right, -half_spacing));

		const wall_detection::Point2D front_start =
			addPoints(
				front_center,
				scalePoint(right, -half_spacing));

		const wall_detection::Point2D front_end =
			addPoints(
				front_center,
				scalePoint(right, half_spacing));

		const wall_detection::Point2D right_start =
			addPoints(
				right_center,
				scalePoint(forward, -half_spacing));

		const wall_detection::Point2D right_end =
			addPoints(
				right_center,
				scalePoint(forward, half_spacing));

		const wall_detection::Point2D back_start =
			addPoints(
				back_center,
				scalePoint(right, -half_spacing));

		const wall_detection::Point2D back_end =
			addPoints(
				back_center,
				scalePoint(right, half_spacing));

		const wall_detection::Point2D left_start =
			addPoints(
				left_center,
				scalePoint(forward, -half_spacing));

		const wall_detection::Point2D left_end =
			addPoints(
				left_center,
				scalePoint(forward, half_spacing));

		addCellWallMarker(
			marker_array,
			frame_id,
			401,
			front_start,
			front_end,
			cell_result.cell.front);

		addCellWallMarker(
			marker_array,
			frame_id,
			402,
			right_start,
			right_end,
			cell_result.cell.right);

		addCellWallMarker(
			marker_array,
			frame_id,
			403,
			back_start,
			back_end,
			cell_result.cell.back);

		addCellWallMarker(
			marker_array,
			frame_id,
			404,
			left_start,
			left_end,
			cell_result.cell.left);

		addCellCenterMarker(
			marker_array,
			cell_result,
			frame_id);
	}

	void addOriginMarker(
		visualization_msgs::msg::MarkerArray & marker_array,
		const std::string & frame_id)
	{
		visualization_msgs::msg::Marker marker;

		marker.header.frame_id = frame_id;
		marker.header.stamp = this->get_clock()->now();
		marker.ns = "wall_detection";
		marker.id = 0;
		marker.type = visualization_msgs::msg::Marker::SPHERE;
		marker.action = visualization_msgs::msg::Marker::ADD;

		marker.pose.position.x = 0.0;
		marker.pose.position.y = 0.0;
		marker.pose.position.z = 0.0;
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

	void addRobotDirectionMarker(
		visualization_msgs::msg::MarkerArray & marker_array,
		const std::string & frame_id)
	{
		visualization_msgs::msg::Marker marker;

		marker.header.frame_id = frame_id;
		marker.header.stamp = this->get_clock()->now();
		marker.ns = "robot";
		marker.id = 10;
		marker.type = visualization_msgs::msg::Marker::ARROW;
		marker.action = visualization_msgs::msg::Marker::ADD;

		marker.pose.orientation.w = 1.0;

		marker.scale.x = 0.05;
		marker.scale.y = 0.10;
		marker.scale.z = 0.15;

		marker.color.r = 1.0f;
		marker.color.g = 0.0f;
		marker.color.b = 1.0f;
		marker.color.a = 1.0f;

		const double arrow_length = 0.45;

		geometry_msgs::msg::Point start;
		start.x = current_position_.x;
		start.y = current_position_.y;
		start.z = 0.05;

		geometry_msgs::msg::Point end;
		end.x =
			current_position_.x +
			arrow_length * std::cos(current_position_.rot);
		end.y =
			current_position_.y +
			arrow_length * std::sin(current_position_.rot);
		end.z = 0.05;

		marker.points.push_back(start);
		marker.points.push_back(end);

		marker_array.markers.push_back(marker);
	}

	void addPointMarker(
		const std::vector<wall_detection::Point2D> & points,
		visualization_msgs::msg::MarkerArray & marker_array,
		const std::string & frame_id)
	{
		visualization_msgs::msg::Marker marker;

		marker.header.frame_id = frame_id;
		marker.header.stamp = this->get_clock()->now();
		marker.ns = "wall_detection";
		marker.id = 1;
		marker.type = visualization_msgs::msg::Marker::POINTS;
		marker.action = visualization_msgs::msg::Marker::ADD;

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
			const double theta_deg = clusters[i].theta_deg;
			const double theta_rad =
				theta_deg * M_PI / 180.0;
			const double rho = clusters[i].rho;

			const double x0 = rho * std::cos(theta_rad);
			const double y0 = rho * std::sin(theta_rad);

			const double dx = -std::sin(theta_rad);
			const double dy = std::cos(theta_rad);

			const double line_half_length = 3.0;

			geometry_msgs::msg::Point p1;
			p1.x = x0 - line_half_length * dx;
			p1.y = y0 - line_half_length * dy;
			p1.z = 0.0;

			geometry_msgs::msg::Point p2;
			p2.x = x0 + line_half_length * dx;
			p2.y = y0 + line_half_length * dy;
			p2.z = 0.0;

			visualization_msgs::msg::Marker marker;

			marker.header.frame_id = frame_id;
			marker.header.stamp = this->get_clock()->now();
			marker.ns = "wall_detection";
			marker.id = static_cast<int>(100 + i);
			marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
			marker.action = visualization_msgs::msg::Marker::ADD;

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

	void addFieldMarkers(
		const wall_detection::Field & field,
		visualization_msgs::msg::MarkerArray & marker_array,
		const std::string & frame_id)
	{
		visualization_msgs::msg::Marker corner_marker;
		corner_marker.header.frame_id = frame_id;
		corner_marker.header.stamp = this->get_clock()->now();
		corner_marker.ns = "field";
		corner_marker.id = 200;
		corner_marker.type = visualization_msgs::msg::Marker::POINTS;
		corner_marker.action = visualization_msgs::msg::Marker::ADD;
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
		present_wall_marker.header.frame_id = frame_id;
		present_wall_marker.header.stamp = this->get_clock()->now();
		present_wall_marker.ns = "field";
		present_wall_marker.id = 201;
		present_wall_marker.type = visualization_msgs::msg::Marker::LINE_LIST;
		present_wall_marker.action = visualization_msgs::msg::Marker::ADD;
		present_wall_marker.pose.orientation.w = 1.0;
		present_wall_marker.scale.x = 0.04;
		present_wall_marker.color.r = 1.0f;
		present_wall_marker.color.g = 1.0f;
		present_wall_marker.color.b = 0.0f;
		present_wall_marker.color.a = 1.0f;

		visualization_msgs::msg::Marker missing_wall_marker;
		missing_wall_marker.header.frame_id = frame_id;
		missing_wall_marker.header.stamp = this->get_clock()->now();
		missing_wall_marker.ns = "field";
		missing_wall_marker.id = 202;
		missing_wall_marker.type = visualization_msgs::msg::Marker::LINE_LIST;
		missing_wall_marker.action = visualization_msgs::msg::Marker::ADD;
		missing_wall_marker.pose.orientation.w = 1.0;
		missing_wall_marker.scale.x = 0.04;
		missing_wall_marker.color.r = 0.0f;
		missing_wall_marker.color.g = 1.0f;
		missing_wall_marker.color.b = 0.0f;
		missing_wall_marker.color.a = 1.0f;

		for (std::size_t i = 0; i < field.walls.size(); ++i) {
			const std::size_t next =
				(i + 1) % field.corners.size();

			geometry_msgs::msg::Point start;
			start.x = field.corners[i].x;
			start.y = field.corners[i].y;
			start.z = 0.0;

			geometry_msgs::msg::Point end;
			end.x = field.corners[next].x;
			end.y = field.corners[next].y;
			end.z = 0.0;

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
		center_marker.header.frame_id = frame_id;
		center_marker.header.stamp = this->get_clock()->now();
		center_marker.ns = "field";
		center_marker.id = 203;
		center_marker.type = visualization_msgs::msg::Marker::SPHERE;
		center_marker.action = visualization_msgs::msg::Marker::ADD;

		center_marker.pose.position.x = field.center.x;
		center_marker.pose.position.y = field.center.y;
		center_marker.pose.position.z = 0.0;
		center_marker.pose.orientation.w = 1.0;

		center_marker.scale.x = 0.12;
		center_marker.scale.y = 0.12;
		center_marker.scale.z = 0.12;

		center_marker.color.r = 1.0f;
		center_marker.color.g = 0.5f;
		center_marker.color.b = 0.0f;
		center_marker.color.a = 1.0f;

		marker_array.markers.push_back(center_marker);
	}

	void addGridPointMarkers(
		const wall_detection::Grid & grid,
		visualization_msgs::msg::MarkerArray & marker_array,
		const std::string & frame_id)
	{
		visualization_msgs::msg::Marker marker;

		marker.header.frame_id = frame_id;
		marker.header.stamp = this->get_clock()->now();
		marker.ns = "grid";
		marker.id = 300;
		marker.type = visualization_msgs::msg::Marker::POINTS;
		marker.action = visualization_msgs::msg::Marker::ADD;

		marker.pose.orientation.w = 1.0;

		marker.scale.x = 0.08;
		marker.scale.y = 0.08;

		marker.color.r = 1.0f;
		marker.color.g = 1.0f;
		marker.color.b = 0.0f;
		marker.color.a = 1.0f;

		for (std::size_t i = 0; i < grid.points.size(); ++i) {
			geometry_msgs::msg::Point p;
			p.x = grid.points[i].x;
			p.y = grid.points[i].y;
			p.z = 0.0;

			marker.points.push_back(p);
		}

		marker_array.markers.push_back(marker);
	}

	void addGridOriginMarker(
		const wall_detection::Grid & grid,
		visualization_msgs::msg::MarkerArray & marker_array,
		const std::string & frame_id)
	{
		visualization_msgs::msg::Marker marker;

		marker.header.frame_id = frame_id;
		marker.header.stamp = this->get_clock()->now();
		marker.ns = "grid";
		marker.id = 301;
		marker.type = visualization_msgs::msg::Marker::SPHERE;
		marker.action = visualization_msgs::msg::Marker::ADD;

		marker.pose.position.x = grid.origin.x;
		marker.pose.position.y = grid.origin.y;
		marker.pose.position.z = 0.0;
		marker.pose.orientation.w = 1.0;

		marker.scale.x = 0.15;
		marker.scale.y = 0.15;
		marker.scale.z = 0.15;

		marker.color.r = 1.0f;
		marker.color.g = 0.5f;
		marker.color.b = 0.0f;
		marker.color.a = 1.0f;

		marker_array.markers.push_back(marker);
	}

	void addGridLineMarkers(
		const wall_detection::Grid & grid,
		visualization_msgs::msg::MarkerArray & marker_array,
		const std::string & frame_id,
		const int radius)
	{
		visualization_msgs::msg::Marker marker;

		marker.header.frame_id = frame_id;
		marker.header.stamp = this->get_clock()->now();
		marker.ns = "grid";
		marker.id = 302;
		marker.type = visualization_msgs::msg::Marker::LINE_LIST;
		marker.action = visualization_msgs::msg::Marker::ADD;

		marker.pose.orientation.w = 1.0;
		marker.scale.x = 0.025;

		marker.color.r = 0.0f;
		marker.color.g = 1.0f;
		marker.color.b = 1.0f;
		marker.color.a = 1.0f;

		for (int x = -radius; x <= radius; ++x) {
			geometry_msgs::msg::Point start;
			start.x =
				grid.origin.x +
				static_cast<double>(x) * grid.spacing * grid.main_direction.x -
				static_cast<double>(radius) * grid.spacing * grid.normal_direction.x;
			start.y =
				grid.origin.y +
				static_cast<double>(x) * grid.spacing * grid.main_direction.y -
				static_cast<double>(radius) * grid.spacing * grid.normal_direction.y;
			start.z = 0.0;

			geometry_msgs::msg::Point end;
			end.x =
				grid.origin.x +
				static_cast<double>(x) * grid.spacing * grid.main_direction.x +
				static_cast<double>(radius) * grid.spacing * grid.normal_direction.x;
			end.y =
				grid.origin.y +
				static_cast<double>(x) * grid.spacing * grid.main_direction.y +
				static_cast<double>(radius) * grid.spacing * grid.normal_direction.y;
			end.z = 0.0;

			marker.points.push_back(start);
			marker.points.push_back(end);
		}

		for (int y = -radius; y <= radius; ++y) {
			geometry_msgs::msg::Point start;
			start.x =
				grid.origin.x -
				static_cast<double>(radius) * grid.spacing * grid.main_direction.x +
				static_cast<double>(y) * grid.spacing * grid.normal_direction.x;
			start.y =
				grid.origin.y -
				static_cast<double>(radius) * grid.spacing * grid.main_direction.y +
				static_cast<double>(y) * grid.spacing * grid.normal_direction.y;
			start.z = 0.0;

			geometry_msgs::msg::Point end;
			end.x =
				grid.origin.x +
				static_cast<double>(radius) * grid.spacing * grid.main_direction.x +
				static_cast<double>(y) * grid.spacing * grid.normal_direction.x;
			end.y =
				grid.origin.y +
				static_cast<double>(radius) * grid.spacing * grid.main_direction.y +
				static_cast<double>(y) * grid.spacing * grid.normal_direction.y;
			end.z = 0.0;

			marker.points.push_back(start);
			marker.points.push_back(end);
		}

		marker_array.markers.push_back(marker);
	}

	void addDirectionArrowMarker(
		const wall_detection::Point2D & origin,
		const wall_detection::Point2D & direction,
		const double length,
		const int id,
		const float red,
		const float green,
		const float blue,
		visualization_msgs::msg::MarkerArray & marker_array,
		const std::string & frame_id)
	{
		visualization_msgs::msg::Marker marker;

		marker.header.frame_id = frame_id;
		marker.header.stamp = this->get_clock()->now();
		marker.ns = "grid";
		marker.id = id;
		marker.type = visualization_msgs::msg::Marker::ARROW;
		marker.action = visualization_msgs::msg::Marker::ADD;

		marker.pose.orientation.w = 1.0;

		marker.scale.x = 0.04;
		marker.scale.y = 0.08;
		marker.scale.z = 0.12;

		marker.color.r = red;
		marker.color.g = green;
		marker.color.b = blue;
		marker.color.a = 1.0f;

		geometry_msgs::msg::Point start;
		start.x = origin.x;
		start.y = origin.y;
		start.z = 0.0;

		geometry_msgs::msg::Point end;
		end.x = origin.x + length * direction.x;
		end.y = origin.y + length * direction.y;
		end.z = 0.0;

		marker.points.push_back(start);
		marker.points.push_back(end);

		marker_array.markers.push_back(marker);
	}

	void addGridDirectionMarkers(
		const wall_detection::Grid & grid,
		visualization_msgs::msg::MarkerArray & marker_array,
		const std::string & frame_id)
	{
		addDirectionArrowMarker(
			grid.origin,
			grid.main_direction,
			grid.spacing,
			303,
			1.0f,
			0.0f,
			0.0f,
			marker_array,
			frame_id);

		addDirectionArrowMarker(
			grid.origin,
			grid.normal_direction,
			grid.spacing,
			304,
			0.0f,
			1.0f,
			0.0f,
			marker_array,
			frame_id);
	}

	void publishVisualization(
		const std::vector<wall_detection::Point2D> & points,
		const std::vector<wall_detection::Cluster> & clusters,
		const std::string & frame_id)
	{
		visualization_msgs::msg::MarkerArray marker_array;

		visualization_msgs::msg::Marker clear_marker;
		clear_marker.header.frame_id = frame_id;
		clear_marker.header.stamp = this->get_clock()->now();
		clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
		marker_array.markers.push_back(clear_marker);

		addOriginMarker(marker_array, frame_id);
		addRobotDirectionMarker(marker_array, frame_id);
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
		clear_marker.header.stamp = this->get_clock()->now();
		clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
		marker_array.markers.push_back(clear_marker);

		addFieldMarkers(field, marker_array, frame_id);

		field_marker_pub_->publish(marker_array);
	}

	void publishGridVisualization(
		const wall_detection::Grid & grid,
		const std::string & frame_id)
	{
		visualization_msgs::msg::MarkerArray marker_array;

		visualization_msgs::msg::Marker clear_marker;
		clear_marker.header.frame_id = frame_id;
		clear_marker.header.stamp = this->get_clock()->now();
		clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
		marker_array.markers.push_back(clear_marker);

		if (grid.points.empty()) {
			grid_marker_pub_->publish(marker_array);
			return;
		}

		const int radius =
			static_cast<int>(
				(std::sqrt(static_cast<double>(grid.points.size())) - 1.0) / 2.0);

		addGridPointMarkers(grid, marker_array, frame_id);
		addGridOriginMarker(grid, marker_array, frame_id);
		addGridLineMarkers(grid, marker_array, frame_id, radius);
		addGridDirectionMarkers(grid, marker_array, frame_id);

		grid_marker_pub_->publish(marker_array);
	}

	void publishCellVisualization(
		const wall_detection::Grid & grid,
		const wall_detection::CellExtractionResult & cell_result,
		const wall_detection::GridDirection view_direction,
		const std::string & frame_id)
	{
		visualization_msgs::msg::MarkerArray marker_array;

		visualization_msgs::msg::Marker clear_marker;
		clear_marker.header.frame_id = frame_id;
		clear_marker.header.stamp = this->get_clock()->now();
		clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
		marker_array.markers.push_back(clear_marker);

		addObservedCellMarkers(
			marker_array,
			grid,
			cell_result,
			view_direction,
			frame_id);

		cell_marker_pub_->publish(marker_array);
	}
	
	void publishProjectionVisualization(
	const wall_detection::CellExtractionResult & cell_result,
	const std::string & frame_id)
	{
		visualization_msgs::msg::MarkerArray marker_array;

		visualization_msgs::msg::Marker clear_marker;
		clear_marker.header.frame_id = frame_id;
		clear_marker.header.stamp = this->get_clock()->now();
		clear_marker.ns = "projection";
		clear_marker.id = 0;
		clear_marker.type = visualization_msgs::msg::Marker::CUBE;
		clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
		clear_marker.pose.orientation.w = 1.0;

		marker_array.markers.push_back(clear_marker);

		visualization_msgs::msg::Marker original_marker;
		original_marker.header.frame_id = frame_id;
		original_marker.header.stamp = this->get_clock()->now();
		original_marker.ns = "projection_original";
		original_marker.id = 1;
		original_marker.type = visualization_msgs::msg::Marker::POINTS;
		original_marker.action = visualization_msgs::msg::Marker::ADD;
		original_marker.pose.orientation.w = 1.0;

		original_marker.scale.x = 0.04;
		original_marker.scale.y = 0.04;

		original_marker.color.r = 0.0f;
		original_marker.color.g = 0.0f;
		original_marker.color.b = 1.0f;
		original_marker.color.a = 1.0f;

		for (const wall_detection::Point2D & point : cell_result.projection_original_points) {
			geometry_msgs::msg::Point marker_point;
			marker_point.x = point.x;
			marker_point.y = point.y;
			marker_point.z = 0.12;

			original_marker.points.push_back(marker_point);
		}

		marker_array.markers.push_back(original_marker);

		visualization_msgs::msg::Marker projected_marker;
		projected_marker.header.frame_id = frame_id;
		projected_marker.header.stamp = this->get_clock()->now();
		projected_marker.ns = "projection_projected";
		projected_marker.id = 2;
		projected_marker.type = visualization_msgs::msg::Marker::POINTS;
		projected_marker.action = visualization_msgs::msg::Marker::ADD;
		projected_marker.pose.orientation.w = 1.0;

		projected_marker.scale.x = 0.05;
		projected_marker.scale.y = 0.05;

		projected_marker.color.r = 1.0f;
		projected_marker.color.g = 0.0f;
		projected_marker.color.b = 0.0f;
		projected_marker.color.a = 1.0f;

		for (const wall_detection::Point2D & point : cell_result.projection_projected_points) {
			geometry_msgs::msg::Point marker_point;
			marker_point.x = point.x;
			marker_point.y = point.y;
			marker_point.z = 0.14;

			projected_marker.points.push_back(marker_point);
		}

		marker_array.markers.push_back(projected_marker);

		projection_marker_pub_->publish(marker_array);
	}

	std::vector<wall_detection::Point2D> all_points_;

	Position current_position_;

	rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
	rclcpp::Client<create_fundamentals::srv::DiffDrive>::SharedPtr client_;

	sensor_msgs::msg::LaserScan last_scan_;
	bool has_scan_ = false;

	rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
	rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr field_marker_pub_;
	rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr grid_marker_pub_;
	rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr cell_marker_pub_;
	rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr projection_marker_pub_;
};

int main(
	int argc,
	char ** argv)
{
	rclcpp::init(argc, argv);

	auto node =
		std::make_shared<MeasureTurnMeasureNode>();

	node->run();

	rclcpp::shutdown();

	return 0;
}
