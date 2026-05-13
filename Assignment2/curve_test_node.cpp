
#include "rclcpp/rclcpp.hpp"
#include "create_fundamentals/srv/diff_drive.hpp"

#include <chrono>
#include <cmath>
#include <functional>

using DiffDrive = create_fundamentals::srv::DiffDrive;

class CurveTestNode : public rclcpp::Node {
public:
    CurveTestNode() : Node("curve_test_node") {
        declare_parameter("mode", 0);

        declare_parameter("speed", 6.0);
        declare_parameter("wheel_ratio", 0.75);
        declare_parameter("time_speed_ratio", 48.0);
        declare_parameter("direction", 1);

        declare_parameter("wheel_radius", 0.0326);
        declare_parameter("wheel_base", 0.264);
        declare_parameter("radius_error_correction", 0.002);

        declare_parameter("turn_balance_correction", 0.0);
        declare_parameter("turn_time_factor", 1.0);
        declare_parameter("turn_repetitions", 1);
        declare_parameter("turn_direction", 1);

        declare_parameter("straight_type", 0);
        declare_parameter("straight_full_time_speed_ratio", 26.0);
        declare_parameter("straight_half_time_speed_ratio", 13.0);
        declare_parameter("straight_repetitions", 1);

        client_ = create_client<DiffDrive>("diff_drive");

        timer_ = create_wall_timer(
            std::chrono::milliseconds(500),
            std::bind(&CurveTestNode::runTest, this)
        );
    }

private:
    rclcpp::Client<DiffDrive>::SharedPtr client_;
    rclcpp::TimerBase::SharedPtr timer_;
    bool started_ = false;

    double getDouble(const std::string& name) {
        return get_parameter(name).as_double();
    }

    int getInt(const std::string& name) {
        return static_cast<int>(get_parameter(name).as_int());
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

    double effectiveWheelRadius() {
        return getDouble("wheel_radius") - getDouble("radius_error_correction");
    }

    void runCurveTest() {
        double speed = getDouble("speed");
        double wheel_ratio = getDouble("wheel_ratio");
        double time_speed_ratio = getDouble("time_speed_ratio");
        int direction = getInt("direction");

        double duration = time_speed_ratio / speed;

        double left_speed = speed;
        double right_speed = speed;

        if (direction == 1) {
            left_speed = speed * wheel_ratio;
            right_speed = speed;
        } else {
            left_speed = speed;
            right_speed = speed * wheel_ratio;
        }

        RCLCPP_INFO(
            get_logger(),
            "Curve test: left=%f right=%f speed=%f wheel_ratio=%f time_speed_ratio=%f duration=%f direction=%d",
            left_speed,
            right_speed,
            speed,
            wheel_ratio,
            time_speed_ratio,
            duration,
            direction
        );

        drive(left_speed, right_speed);
        sleepSeconds(duration);
        stop();

        RCLCPP_INFO(get_logger(), "Curve test finished");
    }

    double computeTurn180Duration(double left_abs_speed, double right_abs_speed) {
        double angular_speed = (
            effectiveWheelRadius() * (left_abs_speed + right_abs_speed)
        ) / getDouble("wheel_base");

        return M_PI / angular_speed;
    }

    void runTurn180Test() {
        double speed = getDouble("speed");
        double balance_correction = getDouble("turn_balance_correction");
        double time_factor = getDouble("turn_time_factor");

        int repetitions = getInt("turn_repetitions");
        int turn_direction = getInt("turn_direction");

        double left_abs_speed = speed - balance_correction;
        double right_abs_speed = speed + balance_correction;

        if (left_abs_speed <= 0.0 || right_abs_speed <= 0.0) {
            RCLCPP_ERROR(
                get_logger(),
                "Invalid wheel speeds: left_abs=%f right_abs=%f",
                left_abs_speed,
                right_abs_speed
            );
            return;
        }

        double duration = computeTurn180Duration(speed, speed) * time_factor;

        double left_speed = 0.0;
        double right_speed = 0.0;

        if (turn_direction == 1) {
            left_speed = -left_abs_speed;
            right_speed = right_abs_speed;
        } else {
            left_speed = left_abs_speed;
            right_speed = -right_abs_speed;
        }

        RCLCPP_INFO(
            get_logger(),
            "180 test: left=%f right=%f speed=%f balance_correction=%f time_factor=%f duration=%f repetitions=%d turn_direction=%d",
            left_speed,
            right_speed,
            speed,
            balance_correction,
            time_factor,
            duration,
            repetitions,
            turn_direction
        );

        for (int i = 0; i < repetitions; ++i) {
            RCLCPP_INFO(
                get_logger(),
                "180 turn %d / %d",
                i + 1,
                repetitions
            );

            drive(left_speed, right_speed);
            sleepSeconds(duration);
        }

        stop();

        RCLCPP_INFO(get_logger(), "180 test finished");
    }

    void runStraightTest() {
        double speed = getDouble("speed");
        int straight_type = getInt("straight_type");
        int repetitions = getInt("straight_repetitions");

        double time_speed_ratio = 0.0;

        if (straight_type == 0) {
            time_speed_ratio = getDouble("straight_full_time_speed_ratio");
        } else if (straight_type == 1) {
            time_speed_ratio = getDouble("straight_half_time_speed_ratio");
        } else {
            RCLCPP_ERROR(get_logger(), "Invalid straight_type. Use 0=full or 1=half.");
            stop();
            return;
        }

        double duration = time_speed_ratio / speed;

        RCLCPP_INFO(
            get_logger(),
            "Straight test: speed=%f time_speed_ratio=%f duration=%f straight_type=%d repetitions=%d",
            speed,
            time_speed_ratio,
            duration,
            straight_type,
            repetitions
        );

        for (int i = 0; i < repetitions; ++i) {
            RCLCPP_INFO(
                get_logger(),
                "Straight %d / %d",
                i + 1,
                repetitions
            );

            drive(speed, speed);
            sleepSeconds(duration);
        }

        stop();

        RCLCPP_INFO(get_logger(), "Straight test finished");
    }

    void runTest() {
        if (started_) {
            return;
        }

        started_ = true;
        timer_->cancel();

        if (!client_->wait_for_service(std::chrono::seconds(2))) {
            RCLCPP_ERROR(get_logger(), "diff_drive service not available");
            return;
        }

        int mode = getInt("mode");

        if (mode == 0) {
            runCurveTest();
        } else if (mode == 1) {
            runTurn180Test();
        } else if (mode == 2) {
            runStraightTest();
        } else {
            RCLCPP_ERROR(
                get_logger(),
                "Invalid mode. Use 0=curve, 1=180 turn, 2=straight."
            );
            stop();
        }
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<CurveTestNode>());
    rclcpp::shutdown();
    return 0;
}
