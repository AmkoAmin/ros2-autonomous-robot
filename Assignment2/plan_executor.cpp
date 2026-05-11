#include "rclcpp/rclcpp.hpp"
#include <cstdlib>
#include <limits>
#include <cmath>
#include "create_fundamentals/srv/diff_drive.hpp"
#include "create_fundamentals/msg/sensor_packet.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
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

        laser_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>("scan_filtered", 1, std::bind(&PlanExecutor::laser_callback, this, std::placeholders::_1));
    }

    void run() {
        while (rclcpp::ok()) {
            rclcpp::spin_some(this->shared_from_this());
        }
    }

private:
    rclcpp::Client<DiffDrive>::SharedPtr diff_drive_client_;
    rclcpp::Service<ExecutePlan>::SharedPtr execute_plan_service_;

    void laser_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
        latest_scan_ = *msg;
        scan_received_ = true;
    }

    bool isPathClear() {
        if (!scan_received_) {
            RCLCPP_INFO(this->get_logger(), "No laser data yet!");
            return false;
        }

        int total = static_cast<int>(latest_scan_.ranges.size());
        int center = static_cast<int>(std::round(-latest_scan_.angle_min / latest_scan_.angle_increment));
        const float HALF_FOV = 45.0f * static_cast<float>(M_PI) / 180.0f;
        int window = static_cast<int>(std::round(HALF_FOV / latest_scan_.angle_increment));

        float min_dist = std::numeric_limits<float>::infinity();
        for ( int i = center - window; i <= center + window; ++i) {
            if (i < 0 || i >= total) continue;
            float r = latest_scan_.ranges[i];
            if (std::isfinite(r) && r >= latest_scan_.range_min && r < min_dist) {
                min_dist = r;
            }
        }

        if (min_dist <= 0.8f) {
            RCLCPP_INFO(this->get_logger(), "Can't movoe, obstacle at %.2f m", min_dist);
            return false;
        }
        RCLCPP_INFO(this->get_logger(), "Path is clear (%.2f m)", min_dist);
        return true;
    }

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
            if(isPathClear()) {
                driveStraight();
            } else {
                RCLCPP_INFO(this->get_logger(), "Path is blocked, stopping plan.");
                response->success = false;
                // current_direction_ = 1;
                return;
            }
        }
        current_direction_ = 1;
        response->success = true;
    }
    int current_direction_ = 1;

    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr laser_sub_;
    sensor_msgs::msg::LaserScan latest_scan_;
    bool scan_received_ = false;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PlanExecutor>();
    node->run();
    rclcpp::shutdown();
    return 0;
}