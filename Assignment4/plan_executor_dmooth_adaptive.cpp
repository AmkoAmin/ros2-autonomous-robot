#include "rclcpp/rclcpp.hpp"
#include "rclcpp/executors/multi_threaded_executor.hpp"

#include "std_msgs/msg/bool.hpp"

#include "lilac_fundamentals/smooth_moves.hpp"
#include "lilac_fundamentals/msg/adaptive_cell.hpp"
#include "lilac_fundamentals/msg/cell.hpp"
#include "lilac_fundamentals/msg/cell_measurement_request.hpp"
#include "lilac_fundamentals/msg/grid.hpp"
#include "lilac_fundamentals/msg/pose.hpp"
#include "lilac_fundamentals/srv/execute_plan_smooth.hpp"

#include "create_fundamentals/srv/diff_drive.hpp"
#include "create_fundamentals/srv/play_song.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <cmath>
#include <sstream>
#include <string>
#include <vector>

using CellMsg = lilac_fundamentals::msg::Cell;
using AdaptiveCellMsg = lilac_fundamentals::msg::AdaptiveCell;
using CellMeasurementRequestMsg = lilac_fundamentals::msg::CellMeasurementRequest;
using DiffDrive = create_fundamentals::srv::DiffDrive;
using ExecutePlanSmooth = lilac_fundamentals::srv::ExecutePlanSmooth;
using GridMsg = lilac_fundamentals::msg::Grid;
using PlaySong = create_fundamentals::srv::PlaySong;
using PoseMsg = lilac_fundamentals::msg::Pose;

class SmoothAdaptivePlanExecutorNode : public rclcpp::Node
{
public:
    SmoothAdaptivePlanExecutorNode()
    : Node("smooth_adaptive_plan_executor")
    {
            declare_parameter("cell_timeout_ms", 5000);
            declare_parameter("lost_song", 1);
            declare_parameter("move_settle_ms", 0);

            declare_parameter("speed", 8.0);
            declare_parameter("wheel_radius", 0.0326);
            declare_parameter("wheel_base", 0.264);
            declare_parameter("radius_error_correction", 0.002);
            declare_parameter("turn_speed", 6.0);
            declare_parameter("turn_time_factor", 0.968);
            declare_parameter("short_wheel_ratio", 0.45);
            declare_parameter("short_time_speed_ratio", 28);
            declare_parameter("straight_time_speed_ratio", 26.3);
            declare_parameter("half_straight_time_speed_ratio", 13.15);
            declare_parameter("pause_after_plan", 0.2);
            declare_parameter("speed_initial_ratio", 0.5);
            declare_parameter("speedup_factor", 1.3);
            declare_parameter("wall_target_distance", 0.40);
            declare_parameter("wall_min_distance", 0.03);
            declare_parameter("wall_max_distance", 0.60);
            declare_parameter("wall_kp_factor", 0.5);
            declare_parameter("wall_max_delta_ratio", 0.3);
            declare_parameter("wall_sample_half_window", 4);
            declare_parameter("wall_control_period_ms", 20);

        service_callback_group_ =
            this->create_callback_group(
                rclcpp::CallbackGroupType::MutuallyExclusive);

        laser_callback_group_ =
            this->create_callback_group(
                rclcpp::CallbackGroupType::Reentrant);

        map_sub_ =
            this->create_subscription<GridMsg>(
                "/map",
                10,
                std::bind(
                    &SmoothAdaptivePlanExecutorNode::mapCallback,
                    this,
                    std::placeholders::_1));

        pose_sub_ =
            this->create_subscription<PoseMsg>(
                "/pose",
                10,
                std::bind(
                    &SmoothAdaptivePlanExecutorNode::poseCallback,
                    this,
                    std::placeholders::_1));

        cell_sub_ =
            this->create_subscription<AdaptiveCellMsg>(
                "/AdaptiveCell",
                10,
                std::bind(
                    &SmoothAdaptivePlanExecutorNode::cellCallback,
                    this,
                    std::placeholders::_1));

        rclcpp::SubscriptionOptions laser_options;
        laser_options.callback_group =
            laser_callback_group_;

        laser_sub_ =
            this->create_subscription<sensor_msgs::msg::LaserScan>(
                "/scan_filtered",
                1,
                std::bind(
                    &SmoothAdaptivePlanExecutorNode::laserCallback,
                    this,
                    std::placeholders::_1),
                laser_options);

        measure_request_pub_ =
            this->create_publisher<CellMeasurementRequestMsg>(
                "/cell_measurement_request",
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
            this->create_service<ExecutePlanSmooth>(
                "/task2_execute_plan_smooth",
                std::bind(
                    &SmoothAdaptivePlanExecutorNode::executePlanCallback,
                    this,
                    std::placeholders::_1,
                    std::placeholders::_2),
                rmw_qos_profile_services_default,
                service_callback_group_);

        diff_drive_client_ =
            this->create_client<DiffDrive>(
                "/diff_drive");

        play_song_client_ =
            this->create_client<PlaySong>(
                "/play_song");

        moves_ =
            std::make_unique<lilac_fundamentals::SmoothMoves>(
                *this,
                [this](
                    const double left,
                    const double right)
                {
                    drive(left, right);
                },
                [this]()
                {
                    stopMotors();
                },
                [this]()
                {
                    const SideWalls walls =
                        readSideWalls();

                    lilac_fundamentals::SmoothSideWalls result;
                    result.d_left =
                        walls.d_left;
                    result.d_right =
                        walls.d_right;
                    result.left_valid =
                        walls.left_valid;
                    result.right_valid =
                        walls.right_valid;

                    return result;
                },
                [this]()
                {
                    return obstacle_detected_.load();
                },
                [this](
                    const bool driving)
                {
                    driving_ =
                        driving;
                });

        RCLCPP_INFO(
            this->get_logger(),
            "smooth_adaptive_plan_executor ready");

        RCLCPP_INFO(
            this->get_logger(),
            "Service: /task2_execute_plan_smooth");
    }

    private:
        static constexpr int HEADING_RIGHT = 0;
        static constexpr int HEADING_UP = 1;
        static constexpr int HEADING_LEFT = 2;
        static constexpr int HEADING_DOWN = 3;
        static constexpr uint8_t POSITION_CENTER = 0;
        static constexpr uint8_t POSITION_BOUNDARY = 1;

    int getInt(
        const std::string & name)
    {
        return static_cast<int>(
            get_parameter(name).as_int());
    }

    double getDouble(
        const std::string & name)
    {
        return get_parameter(name).as_double();
    }

        uint8_t normalizeMotionPosition(
            const uint8_t position) const
        {
            if (position == POSITION_BOUNDARY) {
                return POSITION_BOUNDARY;
            }

            return POSITION_CENTER;
        }

        std::string motionPositionToString(
            const uint8_t position) const
        {
            if (normalizeMotionPosition(position) == POSITION_BOUNDARY) {
                return "boundary";
            }

            return "center";
        }

    std::string measurementModeToString(
        const uint8_t mode) const
    {
        if (mode == CellMeasurementRequestMsg::BOUNDARY) {
            return "boundary";
        }

        return "center";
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

    bool containsInt(
        const std::vector<int> & values,
        const int value) const
    {
        return std::find(
            values.begin(),
            values.end(),
            value) != values.end();
    }

    void addUnique(
        std::vector<int> & values,
        const int value) const
    {
        if (!containsInt(values, value)) {
            values.push_back(value);
        }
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

    std::string wallsToString(
        const std::vector<int32_t> & walls) const
    {
        std::string result = "[";

        for (std::size_t i = 0; i < walls.size(); ++i) {
            result += wallToString(walls[i]);

            if (i + 1 < walls.size()) {
                result += ", ";
            }
        }

        result += "]";
        return result;
    }

    std::string adaptiveCellToString(
        const AdaptiveCellMsg & cell) const
    {
        return
            "walls=" +
            wallsToString(cell.walls) +
            " unknown=" +
            wallsToString(cell.unknown_walls);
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

    bool isInsideMap(
        const int row,
        const int column) const
    {
        if (!has_map_) {
            return false;
        }

        if (row < 0 ||
            row >= static_cast<int>(latest_map_.rows.size()))
        {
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
        return
            move >= HEADING_RIGHT &&
            move <= HEADING_DOWN;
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
        const AdaptiveCellMsg & observed_cell,
        const int heading) const
    {
        std::vector<int32_t> converted_walls;

        for (const int robot_wall : observed_cell.walls) {
            converted_walls.push_back(
                robotWallToMapWall(
                    robot_wall,
                    heading));
        }

        return wallsToString(converted_walls);
    }

    bool cellMatchesExpected(
        const AdaptiveCellMsg & observed_cell,
        const CellMsg & expected_map_cell,
        const int heading) const
    {
        std::vector<int> observed_map_walls;
        std::vector<int> unknown_map_walls;

        for (const int robot_wall : observed_cell.walls) {
            const int map_wall =
                robotWallToMapWall(
                    robot_wall,
                    heading);

            addUnique(
                observed_map_walls,
                map_wall);
        }

        for (const int robot_wall : observed_cell.unknown_walls) {
            const int map_wall =
                robotWallToMapWall(
                    robot_wall,
                    heading);

            addUnique(
                unknown_map_walls,
                map_wall);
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
                containsInt(
                    observed_map_walls,
                    expected_wall);

            const bool unknown =
                containsInt(
                    unknown_map_walls,
                    expected_wall);

            if (!observed && !unknown && expected_wall != back_wall) {
                RCLCPP_WARN(
                    this->get_logger(),
                    "Expected wall %s was not observed or unknown. Back wall is %s",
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

    struct SideWalls
    {
        double d_left = 0.0;
        double d_right = 0.0;
        bool left_valid = false;
        bool right_valid = false;
    };

    void drive(
        const double left,
        const double right)
    {
        auto request =
            std::make_shared<DiffDrive::Request>();

        request->left =
            static_cast<float>(left);

        request->right =
            static_cast<float>(right);

        diff_drive_client_->async_send_request(request);
    }

    void laserCallback(
        const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        {
            std::lock_guard<std::mutex> lock(
                scan_mutex_);

            latest_scan_ =
                *msg;

            has_scan_ =
                true;
        }

        if (driving_ && !isPathClear()) {
            obstacle_detected_ =
                true;

            stopMotors();
        }
    }

    bool isPathClear()
    {
        std::lock_guard<std::mutex> lock(
            scan_mutex_);

        if (!has_scan_) {
            return true;
        }

        const int total =
            static_cast<int>(
                latest_scan_.ranges.size());

        if (total <= 0 ||
            latest_scan_.angle_increment <= 0.0f)
        {
            return true;
        }

        const int center =
            static_cast<int>(
                std::round(
                    -latest_scan_.angle_min /
                    latest_scan_.angle_increment));

        const float half_fov =
            30.0f *
            static_cast<float>(M_PI) /
            180.0f;

        const int window =
            static_cast<int>(
                std::round(
                    half_fov /
                    latest_scan_.angle_increment));

        float min_dist =
            std::numeric_limits<float>::infinity();

        for (int i = center - window; i <= center + window; ++i) {
            if (i < 0 || i >= total) {
                continue;
            }

            const float range =
                latest_scan_.ranges[i];

            if (std::isfinite(range) &&
                range >= latest_scan_.range_min &&
                range < min_dist)
            {
                min_dist =
                    range;
            }
        }

        return min_dist > 0.15f;
    }

    SideWalls readSideWalls()
    {
        SideWalls result;

        std::lock_guard<std::mutex> lock(
            scan_mutex_);

        if (!has_scan_) {
            return result;
        }

        const int total =
            static_cast<int>(
                latest_scan_.ranges.size());

        const double increment =
            latest_scan_.angle_increment;

        const double angle_min =
            latest_scan_.angle_min;

        if (increment <= 0.0 || total <= 0) {
            return result;
        }

        const int left_index =
            static_cast<int>(
                std::round(
                    (M_PI / 2.0 - angle_min) /
                    increment));

        const int right_index =
            static_cast<int>(
                std::round(
                    (-M_PI / 2.0 - angle_min) /
                    increment));

        const int window =
            getInt("wall_sample_half_window");

        const double wall_min =
            getDouble("wall_min_distance");

        const double wall_max =
            getDouble("wall_max_distance");

        const float range_min =
            latest_scan_.range_min;

        auto medianAround =
            [&](
                const int center_index,
                double & distance,
                bool & valid)
            {
                std::vector<float> values;
                values.reserve(
                    static_cast<std::size_t>(
                        2 * window + 1));

                for (int i = center_index - window;
                    i <= center_index + window;
                    ++i)
                {
                    if (i < 0 || i >= total) {
                        continue;
                    }

                    const float range =
                        latest_scan_.ranges[i];

                    if (std::isfinite(range) &&
                        range >= range_min)
                    {
                        values.push_back(range);
                    }
                }

                if (values.empty()) {
                    distance =
                        0.0;

                    valid =
                        false;

                    return;
                }

                std::sort(
                    values.begin(),
                    values.end());

                const double median =
                    values[values.size() / 2];

                distance =
                    median;

                valid =
                    median >= wall_min &&
                    median <= wall_max;
            };

        medianAround(
            left_index,
            result.d_left,
            result.left_valid);

        medianAround(
            right_index,
            result.d_right,
            result.right_valid);

        return result;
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
        const AdaptiveCellMsg::SharedPtr msg)
    {
        latest_cell_ =
            *msg;

        has_cell_ =
            true;

        cell_counter_++;

        RCLCPP_INFO(
            this->get_logger(),
            "Cell received: %s",
            adaptiveCellToString(latest_cell_).c_str());
    }

    void requestCellMeasurement(
        const uint8_t mode,
        const bool back_is_free)
    {
        CellMeasurementRequestMsg request;
        request.mode =
            mode;

        request.back_is_free =
            back_is_free;

        measure_request_pub_->publish(request);

        RCLCPP_INFO(
            this->get_logger(),
            "Requested cell measurement: mode=%s back_is_free=%d",
            measurementModeToString(mode).c_str(),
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

    bool settleAfterMove()
    {
        stopMotors();

        rclcpp::sleep_for(
            std::chrono::milliseconds(
                getInt("move_settle_ms")));

        return !obstacle_detected_.load();
    }

    bool executeInitialTurn(
        const int direction)
    {
        obstacle_detected_ =
            false;

        const bool success =
            moves_->executeTurnTo(direction);

        return settleAfterMove() && success;
    }

    bool executeHalfStraight(
        const int direction)
    {
        obstacle_detected_ =
            false;

        const bool success =
            moves_->executeHalfStraight(direction);

        return settleAfterMove() && success;
    }

    bool executeFullStraight(
        const int direction)
    {
        obstacle_detected_ =
            false;

        const bool success =
            moves_->executeFullStraight(direction);

        return settleAfterMove() && success;
    }

    bool executeCurve(
        const int from_direction,
        const int to_direction)
    {
        obstacle_detected_ =
            false;

        const bool success =
            moves_->executeCurve(
                from_direction,
                to_direction);

        return settleAfterMove() && success;
    }

    bool isSmoothTurn(
        const int from_direction,
        const int to_direction) const
    {
        const int diff =
            (to_direction - from_direction + 4) % 4;

        return diff == 1 || diff == 3;
    }

    void stopMotors()
    {
        if (!diff_drive_client_->wait_for_service(
            std::chrono::milliseconds(300)))
        {
            return;
        }

        auto request =
            std::make_shared<DiffDrive::Request>();

        request->left =
            0.0f;

        request->right =
            0.0f;

        diff_drive_client_->async_send_request(request);
    }

    void playLostSound()
    {
        if (!play_song_client_->wait_for_service(
            std::chrono::milliseconds(300)))
        {
            return;
        }

        auto request =
            std::make_shared<PlaySong::Request>();

        request->number =
            static_cast<uint8_t>(
                getInt("lost_song"));

        play_song_client_->async_send_request(request);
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

    bool measureBoundaryAndCheck(
        const std::size_t step_index,
        const PoseMsg & expected_pose,
        const CellMsg & expected_cell)
    {
        const int previous_cell_counter =
            cell_counter_;

        requestCellMeasurement(
            CellMeasurementRequestMsg::BOUNDARY,
            true);

        if (!waitForNewCell(previous_cell_counter)) {
            onLost("boundary cell measurement timeout");
            return false;
        }

        RCLCPP_INFO(
            this->get_logger(),
            "Step %zu: observed robot cell=%s observed map cell=%s expected target cell=%s",
            step_index,
            adaptiveCellToString(latest_cell_).c_str(),
            observedAsMapWallsToString(
                latest_cell_,
                expected_pose.orientation).c_str(),
            cellToString(expected_cell).c_str());

        if (!cellMatchesExpected(
            latest_cell_,
            expected_cell,
            expected_pose.orientation))
        {
            onLost("observed boundary cell does not match expected target cell");
            return false;
        }

        return true;
    }

    void executePlanCallback(
        const std::shared_ptr<ExecutePlanSmooth::Request> request,
        std::shared_ptr<ExecutePlanSmooth::Response> response)
    {
        RCLCPP_INFO(
            this->get_logger(),
            "smooth adaptive execute_plan received with %zu move(s)",
            request->plan.size());

        response->success =
            false;

        if (!has_map_) {
            RCLCPP_WARN(
                this->get_logger(),
                "execute_plan rejected: no map received");

            return;
        }

        if (!has_pose_) {
            RCLCPP_WARN(
                this->get_logger(),
                "execute_plan rejected: no pose received");

            return;
        }

        if (!diff_drive_client_->wait_for_service(
            std::chrono::seconds(2)))
        {
            RCLCPP_WARN(
                this->get_logger(),
                "execute_plan rejected: diff_drive service unavailable");

            return;
        }

        PoseMsg current_pose =
            latest_pose_;

        if (!isValidMove(current_pose.orientation)) {
            onLost("current pose has invalid heading");
            return;
        }

        if (request->plan.empty()) {
            motion_position_ =
                POSITION_CENTER;

            response->success =
                true;

            return;
        }

        motion_position_ =
            POSITION_CENTER;

        moves_->reset(
            current_pose.orientation,
            lilac_fundamentals::SmoothCellPosition::Center);

        const int first_direction =
            static_cast<int>(
                request->plan.front());

        if (!isValidMove(first_direction)) {
            onLost("plan contains invalid first move");
            return;
        }

        if (current_pose.orientation != first_direction) {
            RCLCPP_INFO(
                this->get_logger(),
                "Initial turn: %s -> %s",
                headingToString(current_pose.orientation).c_str(),
                headingToString(first_direction).c_str());

            if (!executeInitialTurn(first_direction)) {
                onLost("initial turn failed");
                return;
            }

            current_pose.orientation =
                first_direction;
        }

        for (std::size_t index = 0; index < request->plan.size(); ++index) {
            const int move =
                static_cast<int>(
                    request->plan[index]);

            if (!isValidMove(move)) {
                onLost("plan contains invalid absolute move");
                return;
            }

            const PoseMsg target_pose =
                calculateTargetPose(
                    current_pose,
                    move);

            if (!isInsideMap(
                current_pose.row,
                current_pose.column))
            {
                onLost("current pose is outside map");
                return;
            }

            if (!isInsideMap(
                target_pose.row,
                target_pose.column))
            {
                onLost("target pose is outside map");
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
                wallForHeading(move);

            if (containsWall(
                current_map_cell,
                movement_wall))
            {
                onLost("plan tries to move through a wall");
                return;
            }

            RCLCPP_INFO(
                this->get_logger(),
                "Step %zu: current=%s target=%s motion_position_before=%s",
                index,
                poseToString(current_pose).c_str(),
                poseToString(target_pose).c_str(),
                motionPositionToString(motion_position_).c_str());

            bool move_success =
                false;

            uint8_t next_motion_position =
                motion_position_;

            if (index == 0) {
                move_success =
                    executeHalfStraight(move);

                next_motion_position =
                    POSITION_BOUNDARY;
            } else if (move == current_pose.orientation) {
                move_success =
                    executeFullStraight(move);

                next_motion_position =
                    POSITION_BOUNDARY;
            } else if (isSmoothTurn(
                current_pose.orientation,
                move))
            {
                move_success =
                    executeCurve(
                        current_pose.orientation,
                        move);

                next_motion_position =
                    POSITION_BOUNDARY;
            } else {
                onLost("smooth adaptive plan contains unsupported U-turn");
                return;
            }

            if (!move_success) {
                onLost("smooth move primitive failed");
                return;
            }

            motion_position_ =
                next_motion_position;

            RCLCPP_INFO(
                this->get_logger(),
                "Step %zu: motion_position_after=%s, measuring boundary",
                index,
                motionPositionToString(motion_position_).c_str());

            if (!measureBoundaryAndCheck(
                index,
                target_pose,
                expected_target_cell))
            {
                return;
            }

            current_pose =
                target_pose;

            publishPose(
                current_pose);
        }

        if (motion_position_ != POSITION_BOUNDARY) {
            onLost("plan did not end at boundary before final half-straight");
            return;
        }

        if (!executeHalfStraight(current_pose.orientation)) {
            onLost("final half-straight to center failed");
            return;
        }

        motion_position_ =
            POSITION_CENTER;

        response->success =
            true;

        RCLCPP_INFO(
            this->get_logger(),
            "smooth adaptive execute_plan finished successfully at center");
    }

    GridMsg latest_map_;
    PoseMsg latest_pose_;
    AdaptiveCellMsg latest_cell_;
    sensor_msgs::msg::LaserScan latest_scan_;

    bool has_map_ = false;
    bool has_pose_ = false;
    bool has_cell_ = false;
    bool has_scan_ = false;

    std::mutex scan_mutex_;
    std::atomic<bool> driving_{false};
    std::atomic<bool> obstacle_detected_{false};

        int pose_counter_ = 0;
        int cell_counter_ = 0;
        uint8_t motion_position_ = POSITION_CENTER;

        rclcpp::CallbackGroup::SharedPtr service_callback_group_;
        rclcpp::CallbackGroup::SharedPtr laser_callback_group_;

    rclcpp::Subscription<GridMsg>::SharedPtr map_sub_;
    rclcpp::Subscription<PoseMsg>::SharedPtr pose_sub_;
    rclcpp::Subscription<AdaptiveCellMsg>::SharedPtr cell_sub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr laser_sub_;

    rclcpp::Publisher<CellMeasurementRequestMsg>::SharedPtr measure_request_pub_;
    rclcpp::Publisher<PoseMsg>::SharedPtr pose_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr restart_launch_pub_;

    rclcpp::Service<ExecutePlanSmooth>::SharedPtr execute_plan_service_;

    rclcpp::Client<DiffDrive>::SharedPtr diff_drive_client_;
    rclcpp::Client<PlaySong>::SharedPtr play_song_client_;
    std::unique_ptr<lilac_fundamentals::SmoothMoves> moves_;
};

int main(
    int argc,
    char ** argv)
{
    rclcpp::init(argc, argv);

    auto node =
        std::make_shared<SmoothAdaptivePlanExecutorNode>();

    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();

    rclcpp::shutdown();

    return 0;
}

