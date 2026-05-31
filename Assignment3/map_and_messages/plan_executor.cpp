#include "rclcpp/rclcpp.hpp"
#include "rclcpp/executors/multi_threaded_executor.hpp"

#include "std_msgs/msg/bool.hpp"

#include "lilac_fundamentals/msg/grid.hpp"
#include "lilac_fundamentals/msg/pose.hpp"
#include "lilac_fundamentals/msg/cell.hpp"
#include "lilac_fundamentals/srv/execute_plan.hpp"

#include "create_fundamentals/srv/diff_drive.hpp"
#include "create_fundamentals/srv/play_song.hpp"

#include <algorithm>
#include <chrono>
#include <functional>
#include <future>
#include <sstream>
#include <string>
#include <vector>

using GridMsg = lilac_fundamentals::msg::Grid;
using PoseMsg = lilac_fundamentals::msg::Pose;
using CellMsg = lilac_fundamentals::msg::Cell;
using ExecutePlan = lilac_fundamentals::srv::ExecutePlan;

using DiffDrive = create_fundamentals::srv::DiffDrive;
using PlaySong = create_fundamentals::srv::PlaySong;

class Task2ExecutorNode : public rclcpp::Node
{
public:
	Task2ExecutorNode()
	: Node("task2_executor")
	{
		declare_parameter("cell_timeout_ms", 5000);
		declare_parameter("drive_timeout_ms", 60000);
		declare_parameter("lost_song", 1);

		service_callback_group_ =
			this->create_callback_group(
				rclcpp::CallbackGroupType::MutuallyExclusive);

		map_sub_ =
			this->create_subscription<GridMsg>(
				"/map",
				10,
				std::bind(
					&Task2ExecutorNode::mapCallback,
					this,
					std::placeholders::_1));

		pose_sub_ =
			this->create_subscription<PoseMsg>(
				"/pose",
				10,
				std::bind(
					&Task2ExecutorNode::poseCallback,
					this,
					std::placeholders::_1));

		cell_sub_ =
			this->create_subscription<CellMsg>(
				"/Cell",
				10,
				std::bind(
					&Task2ExecutorNode::cellCallback,
					this,
					std::placeholders::_1));

		measure_request_pub_ =
			this->create_publisher<std_msgs::msg::Bool>(
				"/measure_cell_request",
				10);

		pose_pub_ =
			this->create_publisher<PoseMsg>(
				"/pose",
				10);
				
		restart_launch_pub_ =
			this->create_publisher<std_msgs::msg::Bool>(
				"/restart_launch",
				10);

		execute_plan_service_ =
			this->create_service<ExecutePlan>(
				"/task2_execute_plan",
				std::bind(
					&Task2ExecutorNode::executePlanCallback,
					this,
					std::placeholders::_1,
					std::placeholders::_2),
				rmw_qos_profile_services_default,
				service_callback_group_);

		drive_segment_client_ =
			this->create_client<ExecutePlan>(
				"/drive_segment");

		diff_drive_client_ =
			this->create_client<DiffDrive>(
				"/diff_drive");

		play_song_client_ =
			this->create_client<PlaySong>(
				"/play_song");

		RCLCPP_INFO(
			this->get_logger(),
			"plan_executor_v2 ready");

		RCLCPP_INFO(
			this->get_logger(),
			"Service: /task2_execute_plan");
	}

private:
	static constexpr int HEADING_RIGHT = 0;
	static constexpr int HEADING_UP = 1;
	static constexpr int HEADING_LEFT = 2;
	static constexpr int HEADING_DOWN = 3;

	int getInt(
		const std::string & name)
	{
		return static_cast<int>(
			get_parameter(name).as_int());
	}

	bool containsWall(
		const CellMsg & cell,
		const int wall) const
	{
		return std::find(
			cell.walls.begin(),
			cell.walls.end(),
			wall) != cell.walls.end();
	}

	std::string wallToString(
		const int wall) const
	{
		if (wall == CellMsg::TOP) {
			return "T";
		}

		if (wall == CellMsg::RIGHT) {
			return "R";
		}

		if (wall == CellMsg::BOTTOM) {
			return "B";
		}

		if (wall == CellMsg::LEFT) {
			return "L";
		}

		return "?";
	}

	std::string headingToString(
		const int heading) const
	{
		if (heading == HEADING_RIGHT) {
			return "RIGHT";
		}

		if (heading == HEADING_UP) {
			return "UP";
		}

		if (heading == HEADING_LEFT) {
			return "LEFT";
		}

		if (heading == HEADING_DOWN) {
			return "DOWN";
		}

		return "UNKNOWN";
	}

	std::string cellToString(
		const CellMsg & cell) const
	{
		std::string result = "[";

		for (std::size_t i = 0; i < cell.walls.size(); ++i) {
			result += wallToString(cell.walls[i]);

			if (i + 1 < cell.walls.size()) {
				result += ", ";
			}
		}

		result += "]";
		return result;
	}

	std::string poseToString(
		const PoseMsg & pose) const
	{
		std::stringstream stream;

		stream
			<< "row=" << pose.row
			<< " column=" << pose.column
			<< " heading=" << pose.orientation
			<< " (" << headingToString(pose.orientation) << ")";

		return stream.str();
	}

	std::string mapToString(
		const GridMsg & map) const
	{
		std::stringstream stream;

		stream << "[";

		for (std::size_t row = 0; row < map.rows.size(); ++row) {
			stream << "[";

			for (std::size_t column = 0; column < map.rows[row].cells.size(); ++column) {
				stream << cellToString(map.rows[row].cells[column]);

				if (column + 1 < map.rows[row].cells.size()) {
					stream << ", ";
				}
			}

			stream << "]";

			if (row + 1 < map.rows.size()) {
				stream << ", ";
			}
		}

		stream << "]";
		return stream.str();
	}

	bool isInsideMap(
		const int row,
		const int column) const
	{
		if (!has_map_) {
			return false;
		}

		if (row < 0 || row >= static_cast<int>(latest_map_.rows.size())) {
			return false;
		}

		if (column < 0 ||
			column >= static_cast<int>(latest_map_.rows[row].cells.size()))
		{
			return false;
		}

		return true;
	}

	const CellMsg & getMapCell(
		const int row,
		const int column) const
	{
		return latest_map_.rows[row].cells[column];
	}

	int normalizeHeading(
		const int heading) const
	{
		int result =
			heading % 4;

		if (result < 0) {
			result += 4;
		}

		return result;
	}
	
	bool isValidMove(
		const int move) const
	{
		return move >= HEADING_RIGHT && move <= HEADING_DOWN;
	}


		std::string moveToString(
		const int move) const
	{
		if (move == HEADING_RIGHT) {
			return "RIGHT";
		}

		if (move == HEADING_UP) {
			return "UP";
		}

		if (move == HEADING_LEFT) {
			return "LEFT";
		}

		if (move == HEADING_DOWN) {
			return "DOWN";
		}

		return "UNKNOWN";
	}

	int wallForHeading(
		const int heading) const
	{
		if (heading == HEADING_RIGHT) {
			return CellMsg::RIGHT;
		}

		if (heading == HEADING_UP) {
			return CellMsg::TOP;
		}

		if (heading == HEADING_LEFT) {
			return CellMsg::LEFT;
		}

		return CellMsg::BOTTOM;
	}

	int backWallForHeading(
		const int heading) const
	{
		return wallForHeading(
			normalizeHeading(
				heading + 2));
	}

	int robotWallToMapWall(
		const int robot_wall,
		const int heading) const
	{
		if (robot_wall == CellMsg::TOP) {
			return wallForHeading(heading);
		}

		if (robot_wall == CellMsg::RIGHT) {
			return wallForHeading(
				normalizeHeading(
					heading - 1));
		}

		if (robot_wall == CellMsg::BOTTOM) {
			return wallForHeading(
				normalizeHeading(
					heading + 2));
		}

		if (robot_wall == CellMsg::LEFT) {
			return wallForHeading(
				normalizeHeading(
					heading + 1));
		}

		return robot_wall;
	}

	std::string observedAsMapWallsToString(
		const CellMsg & observed_cell,
		const int heading) const
	{
		CellMsg converted_cell;

		for (const int robot_wall : observed_cell.walls) {
			const int map_wall =
				robotWallToMapWall(
					robot_wall,
					heading);

			converted_cell.walls.push_back(map_wall);
		}

		return cellToString(converted_cell);
	}

	bool cellMatchesExpected(
		const CellMsg & observed_cell,
		const CellMsg & expected_map_cell,
		const int heading) const
	{
		std::vector<int> observed_map_walls;

		for (const int robot_wall : observed_cell.walls) {
			const int map_wall =
				robotWallToMapWall(
					robot_wall,
					heading);

			if (std::find(
				observed_map_walls.begin(),
				observed_map_walls.end(),
				map_wall) == observed_map_walls.end())
			{
				observed_map_walls.push_back(map_wall);
			}
		}

		for (const int observed_map_wall : observed_map_walls) {
			if (!containsWall(expected_map_cell, observed_map_wall)) {
				RCLCPP_WARN(
					this->get_logger(),
					"Observed wall %s is not in expected target cell %s",
					wallToString(observed_map_wall).c_str(),
					cellToString(expected_map_cell).c_str());

				return false;
			}
		}

		const int back_wall =
			backWallForHeading(heading);

		for (const int expected_wall : expected_map_cell.walls) {
			const bool observed =
				std::find(
					observed_map_walls.begin(),
					observed_map_walls.end(),
					expected_wall) != observed_map_walls.end();

			if (!observed && expected_wall != back_wall) {
				RCLCPP_WARN(
					this->get_logger(),
					"Expected wall %s was not observed. Back wall is %s",
					wallToString(expected_wall).c_str(),
					wallToString(back_wall).c_str());

				return false;
			}
		}

		return true;
	}

	PoseMsg calculateTargetPose(
		const PoseMsg & current_pose,
		const int move) const
	{
		PoseMsg target_pose =
			current_pose;

		target_pose.orientation =
			move;

		if (move == HEADING_RIGHT) {
			target_pose.column += 1;
		} else if (move == HEADING_UP) {
			target_pose.row -= 1;
		} else if (move == HEADING_LEFT) {
			target_pose.column -= 1;
		} else if (move == HEADING_DOWN) {
			target_pose.row += 1;
		}

		return target_pose;
	}

	void mapCallback(
		const GridMsg::SharedPtr msg)
	{
		latest_map_ =
			*msg;

		has_map_ =
			true;

		RCLCPP_INFO(
			this->get_logger(),
			"Map received: %zu rows",
			latest_map_.rows.size());

		RCLCPP_INFO(
			this->get_logger(),
			"Map content: %s",
			mapToString(latest_map_).c_str());
	}

	void poseCallback(
		const PoseMsg::SharedPtr msg)
	{
		latest_pose_ =
			*msg;

		has_pose_ =
			true;

		pose_counter_++;

		RCLCPP_INFO(
			this->get_logger(),
			"Pose received: %s",
			poseToString(latest_pose_).c_str());
	}

	void cellCallback(
		const CellMsg::SharedPtr msg)
	{
		latest_cell_ =
			*msg;

		has_cell_ =
			true;

		cell_counter_++;

		RCLCPP_INFO(
			this->get_logger(),
			"Cell received: %s",
			cellToString(latest_cell_).c_str());
	}

	void requestCellMeasurement(
		const bool back_is_free)
	{
		std_msgs::msg::Bool request;
		request.data =
			back_is_free;

		measure_request_pub_->publish(request);

		RCLCPP_INFO(
			this->get_logger(),
			"Requested cell measurement: back_is_free=%d",
			static_cast<int>(back_is_free));
	}

	bool waitForNewCell(
		const int previous_cell_counter)
	{
		const auto start =
			this->now();

		const int timeout_ms =
			getInt("cell_timeout_ms");

		while (rclcpp::ok()) {
			if (cell_counter_ > previous_cell_counter) {
				return true;
			}

			const auto elapsed =
				this->now() - start;

			if (elapsed.nanoseconds() >
				static_cast<int64_t>(timeout_ms) * 1000000)
			{
				return false;
			}

			rclcpp::sleep_for(
				std::chrono::milliseconds(20));
		}

		return false;
	}

	bool callDriveSegment(
		const int drive_direction)
	{
		if (!drive_segment_client_->wait_for_service(
			std::chrono::milliseconds(500)))
		{
			RCLCPP_WARN(
				this->get_logger(),
				"drive_segment service unavailable");

			return false;
		}

		auto request =
			std::make_shared<ExecutePlan::Request>();

		request->plan.clear();
		request->plan.push_back(drive_direction);

		RCLCPP_INFO(
			this->get_logger(),
			"Calling /drive_segment with absolute direction=%d (%s)",
			drive_direction,
			headingToString(drive_direction).c_str());

		auto future =
			drive_segment_client_->async_send_request(request);

		const int timeout_ms =
			getInt("drive_timeout_ms");

		const auto status =
			future.wait_for(
				std::chrono::milliseconds(timeout_ms));

		if (status != std::future_status::ready) {
			RCLCPP_WARN(
				this->get_logger(),
				"drive_segment timeout");

			return false;
		}

		const auto result =
			future.get();

		if (!result->success) {
			RCLCPP_WARN(
				this->get_logger(),
				"drive_segment returned success=false");

			return false;
		}

		RCLCPP_INFO(
			this->get_logger(),
			"drive_segment finished successfully");

		return true;
	}

	void stopMotors()
	{
		if (!diff_drive_client_->wait_for_service(
			std::chrono::milliseconds(300)))
		{
			RCLCPP_WARN(
				this->get_logger(),
				"diff_drive unavailable; cannot stop motors");

			return;
		}

		auto request =
			std::make_shared<DiffDrive::Request>();

		request->left =
			0.0f;

		request->right =
			0.0f;

		diff_drive_client_->async_send_request(request);

		RCLCPP_WARN(
			this->get_logger(),
			"Stop command sent");
	}

	void playLostSound()
	{
		if (!play_song_client_->wait_for_service(
			std::chrono::milliseconds(300)))
		{
			RCLCPP_WARN(
				this->get_logger(),
				"play_song unavailable; cannot play lost sound");

			return;
		}

		auto request =
			std::make_shared<PlaySong::Request>();

		request->number =
			static_cast<uint8_t>(
				getInt("lost_song"));

		play_song_client_->async_send_request(request);

		RCLCPP_WARN(
			this->get_logger(),
			"Lost sound requested");
	}

	void onLost(
		const std::string & reason)
	{
		RCLCPP_ERROR(
			this->get_logger(),
			"LOST: %s",
			reason.c_str());

		stopMotors();
		playLostSound();

		std_msgs::msg::Bool restart_msg;
		restart_msg.data =
			true;

		restart_launch_pub_->publish(restart_msg);

		RCLCPP_ERROR(
			this->get_logger(),
			"Restart launch requested");
	}

	void publishPose(
		const PoseMsg & pose)
	{
		latest_pose_ =
			pose;

		has_pose_ =
			true;

		pose_pub_->publish(pose);

		RCLCPP_INFO(
			this->get_logger(),
			"Pose updated and published: %s",
			poseToString(pose).c_str());
	}

	void executePlanCallback(
		const std::shared_ptr<ExecutePlan::Request> request,
		std::shared_ptr<ExecutePlan::Response> response)
	{
		RCLCPP_INFO(
			this->get_logger(),
			"execute_plan received with %zu moves",
			request->plan.size());

		if (!has_map_) {
			RCLCPP_WARN(
				this->get_logger(),
				"execute_plan rejected: no map received");

			response->success =
				false;

			return;
		}

		if (!has_pose_) {
			RCLCPP_WARN(
				this->get_logger(),
				"execute_plan rejected: no pose received / not localized");

			response->success =
				false;

			return;
		}

		PoseMsg current_pose =
			latest_pose_;

		RCLCPP_INFO(
			this->get_logger(),
			"Starting plan at pose: %s",
			poseToString(current_pose).c_str());

		for (std::size_t index = 0; index < request->plan.size(); ++index) {
			const int move =
				static_cast<int>(
					request->plan[index]);
			
			if (!isValidMove(move)) {
				onLost("plan contains invalid absolute move");
				response->success =
					false;
				return;
			}
			
			
			const PoseMsg target_pose =
				calculateTargetPose(
					current_pose,
					move);

			const int drive_direction =
				target_pose.orientation;

			RCLCPP_INFO(
				this->get_logger(),
				"Step %zu: current=%s move=%d (%s) target=%s drive_direction=%d (%s)",
				index,
				poseToString(current_pose).c_str(),
				move,
				moveToString(move).c_str(),
				poseToString(target_pose).c_str(),
				drive_direction,
				headingToString(drive_direction).c_str());

			if (!isInsideMap(
				current_pose.row,
				current_pose.column))
			{
				onLost("current pose is outside map");
				response->success =
					false;
				return;
			}

			if (!isInsideMap(
				target_pose.row,
				target_pose.column))
			{
				onLost("target pose is outside map");
				response->success =
					false;
				return;
			}

			const CellMsg current_map_cell =
				getMapCell(
					current_pose.row,
					current_pose.column);

			const CellMsg expected_target_cell =
				getMapCell(
					target_pose.row,
					target_pose.column);

			const int movement_wall =
				wallForHeading(
					drive_direction);

			RCLCPP_INFO(
				this->get_logger(),
				"Step %zu: current map cell=%s movement wall=%s expected target cell=%s",
				index,
				cellToString(current_map_cell).c_str(),
				wallToString(movement_wall).c_str(),
				cellToString(expected_target_cell).c_str());

			if (containsWall(
				current_map_cell,
				movement_wall))
			{
				onLost("plan tries to move through a wall");
				response->success =
					false;
				return;
			}

			if (!callDriveSegment(drive_direction)) {
				onLost("drive_segment failed");
				response->success =
					false;
				return;
			}

			const int previous_cell_counter =
				cell_counter_;

			requestCellMeasurement(true);

			if (!waitForNewCell(previous_cell_counter)) {
				onLost("cell measurement timeout");
				response->success =
					false;
				return;
			}

			RCLCPP_INFO(
				this->get_logger(),
				"Step %zu: observed robot cell=%s observed map cell=%s expected target cell=%s expected heading=%s",
				index,
				cellToString(latest_cell_).c_str(),
				observedAsMapWallsToString(
					latest_cell_,
					target_pose.orientation).c_str(),
				cellToString(expected_target_cell).c_str(),
				headingToString(target_pose.orientation).c_str());

			if (!cellMatchesExpected(
				latest_cell_,
				expected_target_cell,
				target_pose.orientation))
			{
				onLost("observed cell does not match expected target cell");
				response->success =
					false;
				return;
			}

			current_pose =
				target_pose;

			publishPose(
				current_pose);

			RCLCPP_INFO(
				this->get_logger(),
				"Step %zu accepted. Pose changed to %s",
				index,
				poseToString(current_pose).c_str());
		}

		RCLCPP_INFO(
			this->get_logger(),
			"execute_plan finished successfully");

		response->success =
			true;
	}

	GridMsg latest_map_;
	PoseMsg latest_pose_;
	CellMsg latest_cell_;

	bool has_map_ = false;
	bool has_pose_ = false;
	bool has_cell_ = false;

	int pose_counter_ = 0;
	int cell_counter_ = 0;

	rclcpp::CallbackGroup::SharedPtr service_callback_group_;

	rclcpp::Subscription<GridMsg>::SharedPtr map_sub_;
	rclcpp::Subscription<PoseMsg>::SharedPtr pose_sub_;
	rclcpp::Subscription<CellMsg>::SharedPtr cell_sub_;

	rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr measure_request_pub_;
	rclcpp::Publisher<PoseMsg>::SharedPtr pose_pub_;
	rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr restart_launch_pub_;

	rclcpp::Service<ExecutePlan>::SharedPtr execute_plan_service_;

	rclcpp::Client<ExecutePlan>::SharedPtr drive_segment_client_;
	rclcpp::Client<DiffDrive>::SharedPtr diff_drive_client_;
	rclcpp::Client<PlaySong>::SharedPtr play_song_client_;
};

int main(
	int argc,
	char ** argv)
{
	rclcpp::init(argc, argv);

	auto node =
		std::make_shared<Task2ExecutorNode>();

	rclcpp::executors::MultiThreadedExecutor executor;
	executor.add_node(node);
	executor.spin();

	rclcpp::shutdown();

	return 0;
}