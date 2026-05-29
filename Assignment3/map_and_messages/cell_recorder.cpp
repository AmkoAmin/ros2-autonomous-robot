#include "rclcpp/rclcpp.hpp"

#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"

#include "lilac_fundamentals/msg/cell.hpp"

#include "lilac_fundamentals/wall_detection/types.hpp"
#include "lilac_fundamentals/wall_detection/point_hough_table.hpp"
#include "lilac_fundamentals/wall_detection/clusterings.hpp"

#include <chrono>
#include <cmath>
#include <functional>
#include <sstream>
#include <string>
#include <vector>

class CellRecorderNode : public rclcpp::Node
{
public:
	CellRecorderNode()
	: Node("cell_recorder")
	{
		declare_parameter("sector_half_width_deg", 15.0);
		declare_parameter("theta_half_range_deg", 30.0);
		declare_parameter("theta_step_deg", 1.0);
		declare_parameter("rho_threshold", 0.01);
		declare_parameter("min_score", 15);

		declare_parameter("dist_front_min", 0.16);
		declare_parameter("dist_front_max", 0.36);
		declare_parameter("dist_side_min", 0.22);
		declare_parameter("dist_side_max", 0.46);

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
			"cell_recorder ready (sector-based)");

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
		Free
	};

	struct SectorSpec
	{
		const char * name;
		double sector_center_deg;
		double theta_normal_center_deg;
		int32_t cell_label;
		double dist_min;
		double dist_max;
		bool use_y_axis;
	};

	struct SectorResult
	{
		WallResult wall;
		bool has_cluster;
		double rho;
		double theta_deg;
		int score;
		double intersect;
		std::size_t point_count;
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
		(void) msg;

		pending_measurement_ =
			true;

		RCLCPP_INFO(
			this->get_logger(),
			"measure request received");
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

	std::vector<wall_detection::Point2D> collectSectorPoints(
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
				static_cast<double>(range) * std::cos(angle);
			point.y =
				static_cast<double>(range) * std::sin(angle);

			points.push_back(point);
		}

		return points;
	}

	SectorResult evaluateSector(
		const sensor_msgs::msg::LaserScan & scan,
		const SectorSpec & spec,
		const double sector_half_width_deg,
		const double theta_half_range_deg,
		const double theta_step_deg,
		const double rho_threshold,
		const int min_score)
	{
		SectorResult result;
		result.wall =
			WallResult::Free;
		result.has_cluster =
			false;
		result.rho = 0.0;
		result.theta_deg = 0.0;
		result.score = 0;
		result.intersect = 0.0;
		result.point_count = 0;

		const std::vector<wall_detection::Point2D> points =
			collectSectorPoints(
				scan,
				spec.sector_center_deg,
				sector_half_width_deg);

		result.point_count =
			points.size();

		if (static_cast<int>(points.size()) < min_score) {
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

		const std::vector<wall_detection::Cluster> clusters =
			wall_detection::findBestClusters(
				table,
				rho_threshold,
				min_score);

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

		const double intersect =
			std::fabs(intersect_signed);

		result.intersect =
			intersect;

		if (intersect >= spec.dist_min && intersect <= spec.dist_max) {
			result.wall =
				WallResult::Wall;
		}

		return result;
	}

	std::string formatSectorResult(
		const SectorSpec & spec,
		const SectorResult & result) const
	{
		std::ostringstream out;
		out << spec.name << "=";

		if (result.wall == WallResult::Wall) {
			out << "Wall";
		} else {
			out << "Free";
		}

		out << "(pts=" << result.point_count;

		if (result.has_cluster) {
			out << ", rho=" << result.rho
			    << ", theta=" << result.theta_deg
			    << ", score=" << result.score
			    << ", intersect=" << result.intersect;
		} else {
			out << ", no_cluster";
		}

		out << ")";

		return out.str();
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

	void measureAndPublish()
	{
		const sensor_msgs::msg::LaserScan scan =
			waitForScan();

		if (scan.ranges.empty()) {
			publishError("empty scan");
			return;
		}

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

		const double d_front_min =
			getDouble("dist_front_min");

		const double d_front_max =
			getDouble("dist_front_max");

		const double d_side_min =
			getDouble("dist_side_min");

		const double d_side_max =
			getDouble("dist_side_max");

		const std::vector<SectorSpec> sectors = {
			{"front",   0.0,   0.0,
				lilac_fundamentals::msg::Cell::TOP,
				d_front_min, d_front_max, false},
			{"left",   90.0,  90.0,
				lilac_fundamentals::msg::Cell::LEFT,
				d_side_min, d_side_max, true},
			{"right", -90.0, -90.0,
				lilac_fundamentals::msg::Cell::RIGHT,
				d_side_min, d_side_max, true},
		};

		lilac_fundamentals::msg::Cell cell_msg;
		std::ostringstream debug;

		for (std::size_t i = 0; i < sectors.size(); ++i) {
			const SectorResult result =
				evaluateSector(
					scan,
					sectors[i],
					sector_half,
					theta_half,
					theta_step,
					rho_threshold,
					min_score);

			if (result.wall == WallResult::Wall) {
				cell_msg.walls.push_back(
					sectors[i].cell_label);
			}

			if (i > 0) {
				debug << " | ";
			}

			debug << formatSectorResult(sectors[i], result);
		}

		std_msgs::msg::String debug_msg;
		debug_msg.data = debug.str();
		cell_record_pub_->publish(debug_msg);

		RCLCPP_INFO(
			this->get_logger(),
			"%s",
			debug_msg.data.c_str());

		cell_pub_->publish(cell_msg);
	}

	rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
	rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr measure_request_sub_;
	rclcpp::Publisher<std_msgs::msg::String>::SharedPtr cell_record_pub_;
	rclcpp::Publisher<lilac_fundamentals::msg::Cell>::SharedPtr cell_pub_;

	sensor_msgs::msg::LaserScan last_scan_;
	bool has_scan_ = false;

	bool pending_measurement_ = false;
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
