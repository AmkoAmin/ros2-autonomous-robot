#include "rclcpp/rclcpp.hpp"
#include "create_fundamentals/srv/diff_drive.hpp"

#include <chrono>
#include <cmath>
#include <functional>
#include <string>
#include <vector>

using DiffDrive = create_fundamentals::srv::DiffDrive;

class SmoothTrajectoryNode : public rclcpp::Node {
public:
    SmoothTrajectoryNode() : Node("smooth_trajectory_node") {
        declare_parameter("speed", 12.0);
        declare_parameter("initial_direction", 1);
        declare_parameter("plan", std::vector<int64_t>{});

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
    bool at_center_ = true;
    int current_direction_ = 1;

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

        drive(left_speed, right_speed);
        sleepSeconds(duration);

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
        at_center_ = true;

        auto raw_plan = get_parameter("plan").as_integer_array();

        if (raw_plan.empty()) {
            RCLCPP_ERROR(get_logger(), "Plan is empty");
            return;
        }

        std::vector<int> plan;
        for (int64_t action : raw_plan) {
            plan.push_back(static_cast<int>(action));
        }

        if (!validatePlan(plan)) {
            stop();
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

                continue;
            }

            if (isUTurn(current_direction_, target_direction)) {
                RCLCPP_INFO(
                    get_logger(),
                    "U-turn detected, driving to center, turning, and leaving center"
                );

                if (!at_center_) {
                    driveStraightHalf(speed);
                }

                turnInPlace180(1.0);
                current_direction_ = target_direction;

                driveStraightHalf(speed);
                continue;
            }

            int turn_direction = turnDirection(current_direction_, target_direction);
            driveShortCurve(speed, turn_direction);
            current_direction_ = target_direction;
        }

        finishInCenter(speed);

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
