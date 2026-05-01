#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "create_fundamentals/srv/diff_drive.hpp"

#include "geometry_msgs/msg/point.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "lilac_fundamentals/wall_detection/node_detection.hpp"

//for testing
//#include "wall_detection/node_detection.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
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
		}

		void run()
		{
			waitForService();

			all_points_.clear();

			RCLCPP_INFO(this->get_logger(), "waiting for first scan");
			const sensor_msgs::msg::LaserScan first_scan = waitForScan();

			const std::vector<ScanPoint> first_scan_points =
				convertScanToScanPoints(first_scan);

			appendGlobalPoints(
				first_scan_points,
				current_position_,
				degreesToRadians(0.0));

			turnDegrees(180.0);

			RCLCPP_INFO(this->get_logger(), "waiting for second scan");
			const sensor_msgs::msg::LaserScan second_scan = waitForScan();

			const std::vector<ScanPoint> second_scan_points =
				convertScanToScanPoints(second_scan);
			appendGlobalPoints(
				second_scan_points,
				current_position_,
				degreesToRadians(-30.0));

			const wall_detection::FieldDetectionResult result =
				wall_detection::detectFieldFromPoints(all_points_);

			if (!result.success) {
				RCLCPP_INFO(
					this->get_logger(),
					"%s",
					result.message.c_str());

				rclcpp::shutdown();
				return;
			}

			RCLCPP_INFO(
				this->get_logger(),
				"field center: x=%.3f y=%.3f",
				result.field.center.x,
				result.field.center.y);






			RCLCPP_INFO(
				this->get_logger(),
				"markers published");

			while (rclcpp::ok()) {
				publishVisualization(
					all_points_,
					result.selected_clusters,
					second_scan.header.frame_id);

				publishFieldVisualization(
					result.field,
					second_scan.header.frame_id);

				rclcpp::spin_some(shared_from_this());
				rclcpp::sleep_for(std::chrono::milliseconds(500));
			}
		}

	private:
		static constexpr double wheel_radius_ = 0.0326;
		static constexpr double wheel_base_ = 0.264;
		static constexpr double turn_speed_ = 4.5;
		static constexpr double driving_speed_ = 3.0;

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

		std::vector<ScanPoint> convertScanToScanPoints(
			const sensor_msgs::msg::LaserScan & scan) const
		{
			std::vector<ScanPoint> scan_points;

			std::size_t i;
			for (i = 0; i < scan.ranges.size(); ++i) {
				const float range = scan.ranges[i];

				if (!std::isfinite(range) || range <= 0.0f) {
					continue;
				}

				if (range < scan.range_min || range > scan.range_max) {
					continue;
				}

				const double angle =
					static_cast<double>(scan.angle_min) +
					static_cast<double>(i) * static_cast<double>(scan.angle_increment);

				scan_points.push_back(
					createScanPoint(
						normalizeAngle(angle),
						static_cast<double>(range)));
			}

			return scan_points;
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
			std::size_t i;
			for (i = 0; i < points.size(); ++i) {
				all_points_.push_back(points[i]);
			}
		}

		std::vector<wall_detection::Point2D> convertScanPointsToPoint2D(
			const std::vector<ScanPoint> & scan_points,
			const Position & position,
			const double angle_offset) const
		{
			std::vector<wall_detection::Point2D> points;

			// The laser is mounted forward of the robot center, so each scan must
			// be transformed from sensor polar coordinates into the robot/world
			// frame instead of being stitched as if it originated at the center.
			static constexpr double sensor_offset_x = 0.12;
			static constexpr double sensor_offset_y = 0.0;

			const double cos_robot = std::cos(position.rot);
			const double sin_robot = std::sin(position.rot);

			// Apply sensor angle offset (e.g., -30° for mounting misalignment)
			const double laser_rot = position.rot + angle_offset;
			const double cos_laser = std::cos(laser_rot);
			const double sin_laser = std::sin(laser_rot);

			std::size_t i;
			for (i = 0; i < scan_points.size(); ++i) {
				const double range = scan_points[i].range;
				const double theta = scan_points[i].angle;

				const double x_sensor = range * std::cos(theta);
				const double y_sensor = range * std::sin(theta);

				const double x_robot = sensor_offset_x + x_sensor;
				const double y_robot = sensor_offset_y + y_sensor;

				wall_detection::Point2D point;
				point.x = position.x + cos_laser * x_robot - sin_laser * y_robot;
				point.y = position.y + sin_laser * x_robot + cos_laser * y_robot;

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
			const double angle_rad =
				degreesToRadians(degrees);

			const double abs_angle_rad =
				std::abs(angle_rad);

			const double turn_time =
				(wheel_base_ * abs_angle_rad) /
				((turn_speed_ * 2.0) * wheel_radius_);

			RCLCPP_INFO(
				this->get_logger(),
				"turning %.1f degrees",
				degrees);

			if (degrees >= 0.0) {
				drive(-turn_speed_, turn_speed_);
			} else {
				drive(turn_speed_, -turn_speed_);
			}

			rclcpp::sleep_for(
				std::chrono::milliseconds(
					static_cast<int>(turn_time * 1000.0)));

			drive(0.0, 0.0);

			current_position_.rot =
				normalizeAngle(current_position_.rot + angle_rad);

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

		void printScanPoints(
			const std::string & name,
			const std::vector<ScanPoint> & scan_points) const
		{
			RCLCPP_INFO(
				this->get_logger(),
				"%s:",
				name.c_str());

			std::size_t i;
			for (i = 0; i < scan_points.size(); ++i) {
				RCLCPP_INFO(
					this->get_logger(),
					"%s[%zu]: angle=%.3f range=%.3f",
					name.c_str(),
					i,
					scan_points[i].angle,
					scan_points[i].range);
			}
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

			std::size_t i;
			for (i = 0; i < points.size(); ++i) {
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
			std::size_t i;
			for (i = 0; i < clusters.size(); ++i) {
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

			std::size_t i;
			for (i = 0; i < field.corners.size(); ++i) {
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

			for (i = 0; i < field.walls.size(); ++i) {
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

		std::vector<wall_detection::Point2D> all_points_;
		
		Position current_position_;

		rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
		rclcpp::Client<create_fundamentals::srv::DiffDrive>::SharedPtr client_;

		sensor_msgs::msg::LaserScan last_scan_;
		bool has_scan_ = false;
		
		rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
		rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr field_marker_pub_;
};

int main(
	int argc,
	char ** argv)
{
	rclcpp::init(argc, argv);

	auto node =
		std::make_shared<MeasureTurnMeasureNode>();

	node->run();

	return 0;
}
