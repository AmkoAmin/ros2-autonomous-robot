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
			"grid_alignment_markers",
			10);
	}

	void run()
	{
		waitForService();
		all_points_.clear();

		// Step 1: 360° scan in two halves
		scanAndAppend(0.0);
		turnDegrees(180.0);
		scanAndAppend(0.0);

		const std::string frame_id = last_scan_.header.frame_id;

		wall_detection::FieldDetectionResult result =
			wall_detection::detectFieldFromPoints(all_points_);

		if (!result.success || result.selected_clusters.empty()) {
			RCLCPP_WARN(get_logger(), "no wall detected: %s", result.message.c_str());
			rclcpp::shutdown();
			return;
		}

		const wall_detection::Cluster & primary_wall = result.selected_clusters[0];

		RCLCPP_INFO(
			get_logger(),
			"primary wall: theta=%.1f deg, rho=%.3f m",
			primary_wall.theta_deg,
			primary_wall.rho);

		alignParallelToWall(primary_wall.theta_deg * M_PI / 180.0);

		while (rclcpp::ok()) {
			publishVisualization(all_points_, result.selected_clusters, frame_id);
			rclcpp::spin_some(shared_from_this());
			rclcpp::sleep_for(std::chrono::milliseconds(500));
		}
	}

private:
	static constexpr double wheel_radius_ = 0.0326;
	static constexpr double wheel_base_  = 0.264;
	static constexpr double turn_speed_  = 4.5;

	struct ScanPoint { double angle; double range; };
	struct Position  { double x; double y; double rot; };

	double degreesToRadians(double degrees) const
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
		std::vector<ScanPoint> points;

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
			points.push_back(p);
		}

		return points;
	}

	std::vector<wall_detection::Point2D> convertScanPointsToPoint2D(
		const std::vector<ScanPoint> & scan_points,
		const Position & position,
		const double angle_offset) const
	{
		static constexpr double sensor_offset_x = 0.12;
		static constexpr double sensor_offset_y = 0.0;

		const double laser_rot  = position.rot + angle_offset;
		const double cos_laser  = std::cos(laser_rot);
		const double sin_laser  = std::sin(laser_rot);

		std::vector<wall_detection::Point2D> points;

		for (const auto & sp : scan_points) {
			const double x_robot = sensor_offset_x + sp.range * std::cos(sp.angle);
			const double y_robot = sensor_offset_y + sp.range * std::sin(sp.angle);

			wall_detection::Point2D p;
			p.x = position.x + cos_laser * x_robot - sin_laser * y_robot;
			p.y = position.y + sin_laser * x_robot + cos_laser * y_robot;
			points.push_back(p);
		}

		return points;
	}

	void scanAndAppend(const double angle_offset_rad)
	{
		RCLCPP_INFO(get_logger(), "scanning...");
		const sensor_msgs::msg::LaserScan scan = waitForScan();
		const auto sp  = convertScanToScanPoints(scan);
		const auto pts = convertScanPointsToPoint2D(sp, current_position_, angle_offset_rad);
		for (const auto & p : pts) all_points_.push_back(p);
	}

	// Wall normal is at wall_normal_rad; the wall itself runs at +90°.
	// Pick the nearest 90° multiple so the robot faces along the wall.
	void alignParallelToWall(const double wall_normal_rad)
	{
		const double wall_dir = wall_normal_rad + M_PI / 2.0;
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

		RCLCPP_INFO(get_logger(), "turning %.1f deg", degrees);

		if (degrees >= 0.0) drive(-turn_speed_,  turn_speed_);
		else                 drive( turn_speed_, -turn_speed_);

		rclcpp::sleep_for(std::chrono::milliseconds(static_cast<int>(turn_time * 1000.0)));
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

	void publishVisualization(
		const std::vector<wall_detection::Point2D> & points,
		const std::vector<wall_detection::Cluster> & clusters,
		const std::string & frame_id)
	{
		visualization_msgs::msg::MarkerArray arr;

		visualization_msgs::msg::Marker clear;
		clear.header.frame_id = frame_id;
		clear.header.stamp    = get_clock()->now();
		clear.action          = visualization_msgs::msg::Marker::DELETEALL;
		arr.markers.push_back(clear);

		// Scan points
		visualization_msgs::msg::Marker pts;
		pts.header.frame_id = frame_id;
		pts.header.stamp    = get_clock()->now();
		pts.ns              = "scan";
		pts.id              = 0;
		pts.type            = visualization_msgs::msg::Marker::POINTS;
		pts.action          = visualization_msgs::msg::Marker::ADD;
		pts.pose.orientation.w = 1.0;
		pts.scale.x = 0.05;
		pts.scale.y = 0.05;
		pts.color.b = 1.0f;
		pts.color.a = 1.0f;
		for (const auto & p : points) {
			geometry_msgs::msg::Point gp;
			gp.x = p.x; gp.y = p.y; gp.z = 0.0;
			pts.points.push_back(gp);
		}
		arr.markers.push_back(pts);

		// Detected walls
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

			visualization_msgs::msg::Marker wall;
			wall.header.frame_id = frame_id;
			wall.header.stamp    = get_clock()->now();
			wall.ns              = "walls";
			wall.id              = static_cast<int>(i);
			wall.type            = visualization_msgs::msg::Marker::LINE_STRIP;
			wall.action          = visualization_msgs::msg::Marker::ADD;
			wall.pose.orientation.w = 1.0;
			wall.scale.x = 0.03;
			wall.color.r = 1.0f;
			wall.color.a = 1.0f;
			wall.points.push_back(p1);
			wall.points.push_back(p2);
			arr.markers.push_back(wall);
		}

		marker_pub_->publish(arr);
	}

	Position current_position_ = {0.0, 0.0, 0.0};
	std::vector<wall_detection::Point2D> all_points_;
	sensor_msgs::msg::LaserScan last_scan_;
	bool has_scan_ = false;

	rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
	rclcpp::Client<create_fundamentals::srv::DiffDrive>::SharedPtr client_;
	rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
};

int main(int argc, char ** argv)
{
	rclcpp::init(argc, argv);
	auto node = std::make_shared<GridAlignmentNode>();
	node->run();
	return 0;
}
