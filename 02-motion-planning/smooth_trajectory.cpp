#include "rclcpp/rclcpp.hpp"
#include "create_fundamentals/srv/diff_drive.hpp"

#include <chrono>
#include <functional>
#include <string>
#include <vector>

using DiffDrive = create_fundamentals::srv::DiffDrive;

class SmoothTrajectoryNode : public rclcpp::Node {
public:
    SmoothTrajectoryNode() : Node("smooth_trajectory_node") {
        declare_parameter("speed", 10.0);
        declare_parameter("initial_direction", 1);
        declare_parameter("plan", std::vector<int64_t>{});

        declare_parameter("short_wheel_ratio", 0.506);
        declare_parameter("short_time_speed_ratio", 27.34);

        declare_parameter("straight_time_speed_ratio", 26.0);
        declare_parameter("half_straight_time_speed_ratio", 13.0);

        declare_parameter("finish_with_half_straight", false);
        declare_parameter("pause_after_plan", 0.2);

        client_ = create_client<DiffDrive>("diff_drive");

        timer_ = create_wall_timer(
            std::chrono::milliseconds(500),
            std::bind(&SmoothTrajectoryNode::runPlan, this)
        );
    }

private:
    rclcpp::Client<DiffDrive>::SharedPtr client_;
    rclcpp::TimerBase::SharedPtr timer_;

    bool started_ = false;
    int current_direction_ = 1;

    double getDouble(const std::string& name) {
        return get_parameter(name).as_double();
    }

    int getInt(const std::string& name) {
        return static_cast<int>(get_parameter(name).as_int());
    }

    bool getBool(const std::string& name) {
        return get_parameter(name).as_bool();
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

    double durationFromRatio(double time_speed_ratio, double speed) {
        return time_speed_ratio / speed;
    }

    int turnDirection(int from_direction, int to_direction) {
        int turns_needed = (to_direction - from_direction + 4) % 4;

        if (turns_needed == 1) {
            return 0; // right
        }

        if (turns_needed == 3) {
            return 1; // left
        }

        return -1;
    }

    void driveStraightFull(double speed) {
        double duration = durationFromRatio(
            getDouble("straight_time_speed_ratio"),
            speed
        );

        RCLCPP_INFO(
            get_logger(),
            "Straight full: speed=%f duration=%f",
            speed,
            duration
        );

        drive(speed, speed);
        sleepSeconds(duration);
    }

    void driveStraightHalf(double speed) {
        double duration = durationFromRatio(
            getDouble("half_straight_time_speed_ratio"),
            speed
        );

        RCLCPP_INFO(
            get_logger(),
            "Straight half: speed=%f duration=%f",
            speed,
            duration
        );

        drive(speed, speed);
        sleepSeconds(duration);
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

        drive(left_speed, right_speed);
        sleepSeconds(duration);
    }

    void executeAction(int target_direction, double speed) {
        if (target_direction == current_direction_) {
            driveStraightFull(speed);
            current_direction_ = target_direction;
            return;
        }

        int turn_direction = turnDirection(current_direction_, target_direction);

        if (turn_direction == -1) {
            RCLCPP_INFO(get_logger(), "U-turn detected, using two short left curves");
            driveStraightHalf(speed);
            driveShortCurve(speed, 1);
            driveShortCurve(speed, 1);
            current_direction_ = target_direction;
            return;
        }

        driveStraightHalf(speed);
        driveShortCurve(speed, turn_direction);
        current_direction_ = target_direction;
    }

    void runPlan() {
        if (started_) {
            return;
        }

        started_ = true;
        timer_->cancel();

        if (!client_->wait_for_service(std::chrono::seconds(2))) {
            RCLCPP_ERROR(get_logger(), "diff_drive service not available");
            return;
        }

        double speed = getDouble("speed");
        current_direction_ = getInt("initial_direction");

        auto plan = get_parameter("plan").as_integer_array();

        if (plan.empty()) {
            RCLCPP_ERROR(get_logger(), "Plan is empty");
            return;
        }

        RCLCPP_INFO(get_logger(), "Starting smooth trajectory with short curves only");

        for (int64_t action : plan) {
            int target_direction = static_cast<int>(action);

            RCLCPP_INFO(
                get_logger(),
                "Action=%d current_direction=%d",
                target_direction,
                current_direction_
            );

            executeAction(target_direction, speed);
        }

        if (getBool("finish_with_half_straight")) {
            driveStraightHalf(speed);
        }

        stop();
        sleepSeconds(getDouble("pause_after_plan"));

        RCLCPP_INFO(get_logger(), "Smooth trajectory finished");
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SmoothTrajectoryNode>());
    rclcpp::shutdown();
    return 0;
}
