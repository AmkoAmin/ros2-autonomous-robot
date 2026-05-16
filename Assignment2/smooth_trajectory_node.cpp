#include "rclcpp/rclcpp.hpp"
#include "create_fundamentals/srv/diff_drive.hpp"
#include "lilac_fundamentals/srv/execute_plan.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <mutex>
#include <string>
#include <vector>

using DiffDrive = create_fundamentals::srv::DiffDrive;
using ExecutePlan = lilac_fundamentals::srv::ExecutePlan;

class SmoothTrajectoryNode : public rclcpp::Node {
public:
    SmoothTrajectoryNode() : Node("smooth_trajectory_node") {
        declare_parameter("speed", 12.0);

        declare_parameter("wheel_radius", 0.0326);
        declare_parameter("wheel_base", 0.264);
        declare_parameter("radius_error_correction", 0.002);

        declare_parameter("turn_speed", 6.0);
        declare_parameter("turn_time_factor", 0.968);

        declare_parameter("short_wheel_ratio", 0.51);
        declare_parameter("short_time_speed_ratio", 26.8);

        declare_parameter("straight_time_speed_ratio", 26.3);
        declare_parameter("half_straight_time_speed_ratio", 13.15);

        declare_parameter("pause_after_plan", 0.2);

        declare_parameter("speed_initial_ratio", 0.5);
        declare_parameter("speedup_factor", 1.3);

        client_ = create_client<DiffDrive>("diff_drive");

        service_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        laser_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);

        execute_plan_service_ = create_service<ExecutePlan>(
            "execute_plan",
            std::bind(&SmoothTrajectoryNode::executePlanCallback, this,
                      std::placeholders::_1, std::placeholders::_2),
            rmw_qos_profile_services_default,
            service_group_
        );

        rclcpp::SubscriptionOptions laser_options;
        laser_options.callback_group = laser_group_;
        laser_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
            "scan_filtered", 1,
            std::bind(&SmoothTrajectoryNode::laserCallback, this, std::placeholders::_1),
            laser_options
        );
    }

private:
    rclcpp::Client<DiffDrive>::SharedPtr client_;
    rclcpp::Service<ExecutePlan>::SharedPtr execute_plan_service_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr laser_sub_;
    rclcpp::CallbackGroup::SharedPtr service_group_;
    rclcpp::CallbackGroup::SharedPtr laser_group_;

    sensor_msgs::msg::LaserScan latest_scan_;
    bool scan_received_ = false;
    std::mutex mutex_;

    std::atomic<bool> driving_{false};
    std::atomic<bool> obstacle_detected_{false};
    double cruise_speed_ = 0.0;

    bool at_center_ = true;
    int current_direction_ = 1;

    void laserCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            latest_scan_ = *msg;
            scan_received_ = true;
        }
        if (driving_ && !isPathClear()) {
            obstacle_detected_ = true;
            stop();
        }
    }

    bool isPathClear() {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!scan_received_) {
            return true;
        }

        int total = static_cast<int>(latest_scan_.ranges.size());
        int center = static_cast<int>(std::round(-latest_scan_.angle_min / latest_scan_.angle_increment));
        const float HALF_FOV = 30.0f * static_cast<float>(M_PI) / 180.0f;
        int window = static_cast<int>(std::round(HALF_FOV / latest_scan_.angle_increment));

        float min_dist = std::numeric_limits<float>::infinity();
        for (int i = center - window; i <= center + window; ++i) {
            if (i < 0 || i >= total) continue;
            float r = latest_scan_.ranges[i];
            if (std::isfinite(r) && r >= latest_scan_.range_min && r < min_dist) {
                min_dist = r;
            }
        }

        return min_dist > 0.15f;
    }

    double getDouble(const std::string& name) {
        return get_parameter(name).as_double();
    }

    int getInt(const std::string& name) {
        return static_cast<int>(get_parameter(name).as_int());
    }

    bool isValidDirection(int direction) {
        return direction >= 0 && direction <= 3;
    }

    void drive(double left, double right) {
        auto request = std::make_shared<DiffDrive::Request>();
        request->left = left;
        request->right = right;
        client_->async_send_request(request);
    }

    void stop() {
        drive(0.0, 0.0);
    }

    void sleepSeconds(double seconds) {
        rclcpp::sleep_for(
            std::chrono::milliseconds(static_cast<int>(seconds * 1000.0))
        );
    }

    void interruptibleSleep(double seconds) {
        auto end = std::chrono::steady_clock::now()
                   + std::chrono::duration<double>(seconds);
        while (std::chrono::steady_clock::now() < end) {
            if (obstacle_detected_) return;
            rclcpp::sleep_for(std::chrono::milliseconds(10));
        }
    }

    double durationFromRatio(double time_speed_ratio, double speed) {
        return time_speed_ratio / speed;
    }

    double effectiveWheelRadius() {
        return getDouble("wheel_radius") - getDouble("radius_error_correction");
    }

    double turn180Time() {
        double turn_speed = getDouble("turn_speed");

        return (
            getDouble("wheel_base") * M_PI
        ) / (
            (turn_speed * 2.0) * effectiveWheelRadius()
        );
    }

    int turnDirection(int from_direction, int to_direction) {
        int turns_needed = (to_direction - from_direction + 4) % 4;

        if (turns_needed == 1) {
            return 1; // left
        }

        if (turns_needed == 3) {
            return 0; // right
        }

        return -1;
    }

    bool isUTurn(int from_direction, int to_direction) {
        int turns_needed = (to_direction - from_direction + 4) % 4;
        return turns_needed == 2;
    }

    void resetCruiseSpeed() {
        cruise_speed_ = getDouble("speed") * getDouble("speed_initial_ratio");
    }

    void applySpeedup() {
        double max_speed = getDouble("speed");
        cruise_speed_ = std::min(cruise_speed_ * getDouble("speedup_factor"), max_speed);
    }

    void driveHalfCellSegment() {
        double duration = getDouble("half_straight_time_speed_ratio") / cruise_speed_;

        driving_ = true;
        drive(cruise_speed_, cruise_speed_);
        interruptibleSleep(duration);
        driving_ = false;
    }

    void driveStraightFull(double /*speed*/) {
        RCLCPP_INFO(
            get_logger(),
            "Straight full: cruise_speed=%f (phase 1)",
            cruise_speed_
        );
        driveHalfCellSegment();
        if (obstacle_detected_) return;

        applySpeedup();
        RCLCPP_INFO(
            get_logger(),
            "Straight full: cruise_speed=%f (phase 2)",
            cruise_speed_
        );
        driveHalfCellSegment();

        if (!obstacle_detected_) {
            applySpeedup();
        }
    }

    void driveStraightHalf(double /*speed*/) {
        RCLCPP_INFO(
            get_logger(),
            "Straight half: cruise_speed=%f",
            cruise_speed_
        );
        driveHalfCellSegment();

        if (!obstacle_detected_) {
            applySpeedup();
        }

        at_center_ = !at_center_;
    }

    void driveShortCurve(double speed, int turn_direction) {
        double wheel_ratio = getDouble("short_wheel_ratio");
        double time_speed_ratio = getDouble("short_time_speed_ratio");
        double duration = durationFromRatio(time_speed_ratio, speed);

        double left_speed = speed;
        double right_speed = speed;

        if (turn_direction == 1) {
            left_speed = speed * wheel_ratio;
            right_speed = speed;
        } else if (turn_direction == 0) {
            left_speed = speed;
            right_speed = speed * wheel_ratio;
        } else {
            RCLCPP_ERROR(get_logger(), "Invalid turn direction");
            return;
        }

        RCLCPP_INFO(
            get_logger(),
            "Short curve: left=%f right=%f speed=%f wheel_ratio=%f time_speed_ratio=%f duration=%f turn_direction=%d",
            left_speed,
            right_speed,
            speed,
            wheel_ratio,
            time_speed_ratio,
            duration,
            turn_direction
        );

        resetCruiseSpeed();
        driving_ = true;
        drive(left_speed, right_speed);
        interruptibleSleep(duration);
        driving_ = false;

        at_center_ = false;
    }

    void turnInPlace180(double direction) {
        double turn_speed = getDouble("turn_speed");
        double duration = turn180Time() * getDouble("turn_time_factor");

        RCLCPP_INFO(
            get_logger(),
            "Turn in place 180: left=%f right=%f duration=%f",
            -direction * turn_speed,
            direction * turn_speed,
            duration
        );

        resetCruiseSpeed();
        drive(-direction * turn_speed, direction * turn_speed);
        sleepSeconds(duration);
    }

    void turnInPlace90(int turn_direction) {
        double turn_speed = getDouble("turn_speed");
        double duration = (turn180Time() / 2.0) * getDouble("turn_time_factor");

        double left_speed = 0.0;
        double right_speed = 0.0;

        if (turn_direction == 1) {
            left_speed = -turn_speed;
            right_speed = turn_speed;
        } else if (turn_direction == 0) {
            left_speed = turn_speed;
            right_speed = -turn_speed;
        } else {
            RCLCPP_ERROR(get_logger(), "Invalid turn direction for 90 degree turn");
            return;
        }

        RCLCPP_INFO(
            get_logger(),
            "Turn in place 90: left=%f right=%f duration=%f turn_direction=%d",
            left_speed,
            right_speed,
            duration,
            turn_direction
        );

        resetCruiseSpeed();
        drive(left_speed, right_speed);
        sleepSeconds(duration);
    }

    bool validatePlan(const std::vector<int>& plan) {
        if (!isValidDirection(current_direction_)) {
            RCLCPP_ERROR(
                get_logger(),
                "Invalid initial_direction=%d. Use 0, 1, 2, or 3.",
                current_direction_
            );
            return false;
        }

        for (int action : plan) {
            if (!isValidDirection(action)) {
                RCLCPP_ERROR(
                    get_logger(),
                    "Invalid plan action=%d. Use only 0, 1, 2, or 3.",
                    action
                );
                return false;
            }
        }

        return true;
    }

    void finishInCenter(double speed) {
        if (!at_center_) {
            RCLCPP_INFO(get_logger(), "Finishing with straight half to reach center");
            driveStraightHalf(speed);
        }
    }

    void alignToFirstDirection(int first_direction) {
        if (first_direction == current_direction_) {
            RCLCPP_INFO(get_logger(), "Initial alignment: already correct");
            return;
        }

        if (isUTurn(current_direction_, first_direction)) {
            RCLCPP_INFO(get_logger(), "Initial alignment: 180 degree turn");
            turnInPlace180(1.0);
            current_direction_ = first_direction;
            return;
        }

        int turn_direction = turnDirection(current_direction_, first_direction);

        RCLCPP_INFO(
            get_logger(),
            "Initial alignment: 90 degree turn, turn_direction=%d",
            turn_direction
        );

        turnInPlace90(turn_direction);
        current_direction_ = first_direction;
    }

    void executePlanCallback(
        const std::shared_ptr<ExecutePlan::Request> request,
        std::shared_ptr<ExecutePlan::Response> response)
    {
        if (!client_->wait_for_service(std::chrono::seconds(2))) {
            RCLCPP_ERROR(get_logger(), "diff_drive service not available");
            response->success = false;
            return;
        }

        double speed = getDouble("speed");
        at_center_ = true;
        obstacle_detected_ = false;
        resetCruiseSpeed();

        std::vector<int> plan;
        for (int32_t action : request->plan) {
            plan.push_back(static_cast<int>(action));
        }

        if (plan.empty()) {
            RCLCPP_ERROR(get_logger(), "Plan is empty");
            response->success = false;
            return;
        }

        if (!validatePlan(plan)) {
            stop();
            response->success = false;
            return;
        }

        RCLCPP_INFO(get_logger(), "Starting smooth trajectory with initial alignment");

        alignToFirstDirection(plan[0]);

        for (size_t i = 0; i < plan.size(); ++i) {
            int target_direction = plan[i];
            int next_direction = -1;

            if (i + 1 < plan.size()) {
                next_direction = plan[i + 1];
            }

            RCLCPP_INFO(
                get_logger(),
                "Index=%zu current=%d target=%d next=%d at_center=%d",
                i,
                current_direction_,
                target_direction,
                next_direction,
                at_center_
            );

            if (target_direction == current_direction_) {
                if (next_direction != -1 && next_direction != target_direction) {
                    if (isUTurn(target_direction, next_direction)) {
                        driveStraightFull(speed);
                    } else {
                        driveStraightHalf(speed);
                    }
                } else {
                    driveStraightFull(speed);
                }
            } else if (isUTurn(current_direction_, target_direction)) {
                RCLCPP_INFO(get_logger(), "U-turn detected");

                if (!at_center_) {
                    driveStraightHalf(speed);
                }

                if (!obstacle_detected_) {
                    turnInPlace180(1.0);
                    current_direction_ = target_direction;
                    driveStraightHalf(speed);
                }
            } else {
                int turn_direction = turnDirection(current_direction_, target_direction);
                driveShortCurve(speed, turn_direction);
                current_direction_ = target_direction;
            }

            if (obstacle_detected_) {
                RCLCPP_WARN(get_logger(), "Obstacle detected during drive, stopping plan.");
                response->success = false;
                return;
            }
        }

        finishInCenter(speed);

        stop();
        sleepSeconds(getDouble("pause_after_plan"));

        RCLCPP_INFO(get_logger(), "Smooth trajectory finished");
        response->success = true;
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<SmoothTrajectoryNode>();
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
    rclcpp::shutdown();
    return 0;
}
