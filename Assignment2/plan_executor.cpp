#include "rclcpp/rclcpp.hpp"
#include <cstdlib>
#include "create_fundamentals/srv/diff_drive.hpp"
#include "create_fundamentals/msg/sensor_packet.hpp"
#include "lilac_fundamentals/srv/execute_plan.hpp"

// Wheel properties
const double wheel_radius = 0.0326;
const double wheel_base = 0.264;
const double radius_error_correction = 0.002;

// Drive one meter
const double driving_speed = 3.0;
const double driving_distance = 0.8;
const double driving_time = driving_distance * (1.0 / (driving_speed * (wheel_radius - radius_error_correction)));

// Turn 90°
const double turn_speed = 1.5;
const double turn_angle = 0;
const double turn_time = (wheel_base * (M_PI / 2)) / ((turn_speed * 2.0) * (wheel_radius - radius_error_correction));

using DiffDrive = create_fundamentals::srv::DiffDrive;
using ExecutePlan = lilac_fundamentals::srv::ExecutePlan;

class PlanExecutor: public rclcpp::Node {
public:
    PlanExecutor() : Node("plan_executor"){
        diff_drive_client_ = this->create_client<DiffDrive>("diff_drive");

        execute_plan_service_ = this->create_service<ExecutePlan>("execute_plan", std::bind(&PlanExecutor::execute_plan_callback, this, std::placeholders::_1, std::placeholders::_2));
    }

private:
    rclcpp::Client<DiffDrive>::SharedPtr diff_drive_client_;
    rclcpp::Service<ExecutePlan>::SharedPtr execute_plan_service_;

    void drive(double left, double right) {
        auto request = std::make_shared<DiffDrive::Request>();
        request->left  = left;
        request->right = right;
        diff_drive_client_->async_send_request(request);
    }

    void driveStraight() {
        RCLCPP_INFO(rclcpp::get_logger("square"), "Driving one meter...");
        drive(driving_speed, driving_speed);
        rclcpp::sleep_for(std::chrono::milliseconds(static_cast<int>((driving_time) * 1000)));
        drive(0.0, 0.0);
        rclcpp::sleep_for(std::chrono::milliseconds(500));
    }

    void turn(double direction, double amount) {
        RCLCPP_INFO(rclcpp::get_logger("square"), "Turning 90 degrees left...");
        drive((direction) * -turn_speed, (direction) * turn_speed);
        rclcpp::sleep_for(std::chrono::milliseconds(static_cast<int>(amount * turn_time * 1000)));
        drive(0.0, 0.0);
        rclcpp::sleep_for(std::chrono::milliseconds(500));
    }

    void turnsToDo(int target_direction) {
        int turns_needed = (target_direction - current_direction_+ 4) % 4;

        if (turns_needed == 1) {
            turn(1, 1);
        } else if (turns_needed == 2) {
            turn(1, 2);
        } else if (turns_needed == 3) {
            turn(-1, 1);
        }

        current_direction_ = target_direction;
    }

    void execute_plan_callback(const std::shared_ptr<lilac_fundamentals::srv::ExecutePlan::Request> request, std::shared_ptr<lilac_fundamentals::srv::ExecutePlan::Response> response) {
        RCLCPP_INFO(this->get_logger(), "Starting plan, current_direction_ = %d", current_direction_);
        for (int action : request->plan) {
            RCLCPP_INFO(this->get_logger(), "Action: %d, turns needed: %d", action, (action - current_direction_ + 4) % 4);
            turnsToDo(action);
            driveStraight();
        }
        current_direction_ = 1;
        response->success = true;
    }
    int current_direction_ = 1;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PlanExecutor>());
    rclcpp::shutdown();
    return 0;
}