#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "create_fundamentals/srv/diff_drive.hpp"

#include "geometry_msgs/msg/point.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "lilac_fundamentals/wall_detection/node_detection.hpp"

#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

class LaserTestNode : public rclcpp::Node
{
public:
	LaserTestNode()
	: Node("lasertest")
	{
		current_position_.x   = 0.0;
		current_position_.y   = 0.0;
		current_position_.rot = 0.0;

		client_ = this->create_client<create_fundamentals::srv::DiffDrive>("/diff_drive");

		scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
			"/scan_filtered",
			10,
			std::bind(&LaserTestNode::scanCallback, this, std::placeholders::_1));

		marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
			"wall_detection_markers", 10);

		field_marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
			"field_markers", 10);
	}

	void run()
	{
		waitForService();
		all_points_.clear();

		// ── Scan 1: vorwärts ─────────────────────────────────────────────────
		RCLCPP_INFO(get_logger(), "scan 1...");
		scanAndAppend(0.0);

		// ── 180° drehen ──────────────────────────────────────────────────────
		turnDegrees(180.0);

		// ── Scan 2: rückwärts (mit -30° Offset) ──────────────────────────────
		RCLCPP_INFO(get_logger(), "scan 2...");
		scanAndAppend(degreesToRadians(-30.0));

		const std::string frame_id = last_scan_.header.frame_id;

		RCLCPP_INFO(get_logger(), "scan complete — %zu points", all_points_.size());

		// ── Wanderkennung ─────────────────────────────────────────────────────
		const wall_detection::FieldDetectionResult result =
			wall_detection::detectFieldFromPoints(all_points_);

		if (!result.success) {
			RCLCPP_WARN(get_logger(), "%s", result.message.c_str());
		} else {
			RCLCPP_INFO(
				get_logger(),
				"detected %zu cluster(s), field center: x=%.3f y=%.3f",
				result.selected_clusters.size(),
				result.field.center.x,
				result.field.center.y);
		}

		// ── Visualisierung ────────────────────────────────────────────────────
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
			if (range > 0.78f) continue;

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
		const sensor_msgs::msg::LaserScan scan = waitForScan();
		const std::vector<ScanPoint> sp = convertScanToScanPoints(scan);
		const std::vector<wall_detection::Point2D> pts =
			convertScanPointsToPoint2D(sp, current_position_, angle_offset_rad);
		for (std::size_t i = 0; i < pts.size(); ++i) {
			all_points_.push_back(pts[i]);
		}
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

	// ── Visualisierung ────────────────────────────────────────────────────────

	void publishVisualization(
		const std::vector<wall_detection::Point2D> & points,
		const std::vector<wall_detection::Cluster> & clusters,
		const std::string & frame_id)
	{
		visualization_msgs::msg::MarkerArray marker_array;

		visualization_msgs::msg::Marker clear;
		clear.header.frame_id = frame_id;
		clear.header.stamp    = this->get_clock()->now();
		clear.action          = visualization_msgs::msg::Marker::DELETEALL;
		marker_array.markers.push_back(clear);

		// Ursprung (grüne Kugel)
		{
			visualization_msgs::msg::Marker m;
			m.header.frame_id    = frame_id;
			m.header.stamp       = this->get_clock()->now();
			m.ns                 = "wall_detection";
			m.id                 = 0;
			m.type               = visualization_msgs::msg::Marker::SPHERE;
			m.action             = visualization_msgs::msg::Marker::ADD;
			m.pose.position.x    = 0.0;
			m.pose.position.y    = 0.0;
			m.pose.position.z    = 0.0;
			m.pose.orientation.w = 1.0;
			m.scale.x = 0.15; m.scale.y = 0.15; m.scale.z = 0.15;
			m.color.r = 0.0f; m.color.g = 1.0f; m.color.b = 0.0f; m.color.a = 1.0f;
			marker_array.markers.push_back(m);
		}

		// Punkte (blau)
		{
			visualization_msgs::msg::Marker m;
			m.header.frame_id    = frame_id;
			m.header.stamp       = this->get_clock()->now();
			m.ns                 = "wall_detection";
			m.id                 = 1;
			m.type               = visualization_msgs::msg::Marker::POINTS;
			m.action             = visualization_msgs::msg::Marker::ADD;
			m.pose.orientation.w = 1.0;
			m.scale.x = 0.05; m.scale.y = 0.05;
			m.color.r = 0.0f; m.color.g = 0.0f; m.color.b = 1.0f; m.color.a = 1.0f;
			for (std::size_t i = 0; i < points.size(); ++i) {
				geometry_msgs::msg::Point p;
				p.x = points[i].x; p.y = points[i].y; p.z = 0.0;
				m.points.push_back(p);
			}
			marker_array.markers.push_back(m);
		}

		// Wände (rot)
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

			visualization_msgs::msg::Marker m;
			m.header.frame_id    = frame_id;
			m.header.stamp       = this->get_clock()->now();
			m.ns                 = "wall_detection";
			m.id                 = static_cast<int>(100 + i);
			m.type               = visualization_msgs::msg::Marker::LINE_STRIP;
			m.action             = visualization_msgs::msg::Marker::ADD;
			m.pose.orientation.w = 1.0;
			m.scale.x = 0.03;
			m.color.r = 1.0f; m.color.g = 0.0f; m.color.b = 0.0f; m.color.a = 1.0f;
			m.points.push_back(p1);
			m.points.push_back(p2);
			marker_array.markers.push_back(m);
		}

		marker_pub_->publish(marker_array);
	}

	void publishFieldVisualization(
		const wall_detection::Field & field,
		const std::string & frame_id)
	{
		visualization_msgs::msg::MarkerArray marker_array;

		visualization_msgs::msg::Marker clear;
		clear.header.frame_id = frame_id;
		clear.header.stamp    = this->get_clock()->now();
		clear.action          = visualization_msgs::msg::Marker::DELETEALL;
		marker_array.markers.push_back(clear);

		// Ecken (gelb)
		{
			visualization_msgs::msg::Marker m;
			m.header.frame_id    = frame_id;
			m.header.stamp       = this->get_clock()->now();
			m.ns                 = "field";
			m.id                 = 200;
			m.type               = visualization_msgs::msg::Marker::POINTS;
			m.action             = visualization_msgs::msg::Marker::ADD;
			m.pose.orientation.w = 1.0;
			m.scale.x = 0.08; m.scale.y = 0.08;
			m.color.r = 1.0f; m.color.g = 1.0f; m.color.b = 0.0f; m.color.a = 1.0f;
			for (std::size_t i = 0; i < field.corners.size(); ++i) {
				geometry_msgs::msg::Point p;
				p.x = field.corners[i].x; p.y = field.corners[i].y; p.z = 0.0;
				m.points.push_back(p);
			}
			marker_array.markers.push_back(m);
		}

		// Zellkanten: gemessen (gelb) / rekonstruiert (grün)
		visualization_msgs::msg::Marker present_wall, missing_wall;
		for (auto * mw : {&present_wall, &missing_wall}) {
			mw->header.frame_id    = frame_id;
			mw->header.stamp       = this->get_clock()->now();
			mw->ns                 = "field";
			mw->type               = visualization_msgs::msg::Marker::LINE_LIST;
			mw->action             = visualization_msgs::msg::Marker::ADD;
			mw->pose.orientation.w = 1.0;
			mw->scale.x            = 0.04;
		}
		present_wall.id = 201;
		present_wall.color.r = 1.0f; present_wall.color.g = 1.0f;
		present_wall.color.b = 0.0f; present_wall.color.a = 1.0f;
		missing_wall.id = 202;
		missing_wall.color.r = 0.0f; missing_wall.color.g = 1.0f;
		missing_wall.color.b = 0.0f; missing_wall.color.a = 1.0f;

		for (std::size_t i = 0; i < field.walls.size(); ++i) {
			const std::size_t next = (i + 1) % field.corners.size();
			geometry_msgs::msg::Point start, end;
			start.x = field.corners[i].x;    start.y = field.corners[i].y;    start.z = 0.0;
			end.x   = field.corners[next].x; end.y   = field.corners[next].y; end.z   = 0.0;
			if (field.walls[i]) {
				present_wall.points.push_back(start);
				present_wall.points.push_back(end);
			} else {
				missing_wall.points.push_back(start);
				missing_wall.points.push_back(end);
			}
		}
		marker_array.markers.push_back(present_wall);
		marker_array.markers.push_back(missing_wall);

		// Zellmitte (orange)
		{
			visualization_msgs::msg::Marker m;
			m.header.frame_id    = frame_id;
			m.header.stamp       = this->get_clock()->now();
			m.ns                 = "field";
			m.id                 = 203;
			m.type               = visualization_msgs::msg::Marker::SPHERE;
			m.action             = visualization_msgs::msg::Marker::ADD;
			m.pose.position.x    = field.center.x;
			m.pose.position.y    = field.center.y;
			m.pose.position.z    = 0.0;
			m.pose.orientation.w = 1.0;
			m.scale.x = 0.12; m.scale.y = 0.12; m.scale.z = 0.12;
			m.color.r = 1.0f; m.color.g = 0.5f; m.color.b = 0.0f; m.color.a = 1.0f;
			marker_array.markers.push_back(m);
		}

		field_marker_pub_->publish(marker_array);
	}

	Position current_position_;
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
	auto node = std::make_shared<LaserTestNode>();
	node->run();
	return 0;
}
