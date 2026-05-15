#include "rclcpp/rclcpp.hpp"
#include <cstdlib>
#include <limits>
#include <cmath>
#include <mutex>
#include <string>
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

enum class State { IDLE, WAITING_SCAN, DRIVING, TURNING, END };

class PlanExecutor: public rclcpp::Node {
public:
    PlanExecutor() : Node("plan_executor"){
        diff_drive_client_ = this->create_client<DiffDrive>("diff_drive");

        service_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        laser_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);

        execute_plan_service_ = this->create_service<ExecutePlan>("execute_plan", std::bind(&PlanExecutor::execute_plan_callback, this, std::placeholders::_1, std::placeholders::_2, std::placeholders::_3), rmw_qos_profile_services_default, service_group_);
        // execute_plan_service_ = this->create_service<ExecutePlan>("execute_plan", std::bind(&PlanExecutor::execute_plan_callback, this, std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));

        rclcpp::SubscriptionOptions laser_options;
        laser_options.callback_group = laser_group_;
        laser_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>("scan_filtered", 1, std::bind(&PlanExecutor::laser_callback, this, std::placeholders::_1), laser_options);
        // laser_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>("scan_filtered", 1, std::bind(&PlanExecutor::laser_callback, this, std::placeholders::_1));

    }

    // void run() {
    //     while(rclcpp::ok() && !diff_drive_client_->wait_for_service(std::chrono::seconds(1))) {
    //         RCLCPP_INFO(this->get_logger(), "Waiting for diff_drive service...");
    //     }

    //     rclcpp::Rate rate(10);
    //     while (rclcpp::ok()) {
    //         rclcpp::spin_some(this->shared_from_this());
    //         if (plan_receiced_) {
    //             executePlan();
    //         }
    //         rate.sleep();
    //     }
    // }

private:
    rclcpp::Client<DiffDrive>::SharedPtr diff_drive_client_;
    rclcpp::Service<ExecutePlan>::SharedPtr execute_plan_service_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr laser_sub_;
    sensor_msgs::msg::LaserScan latest_scan_;
    bool scan_received_ = false;
    State state_ = State::END;

    rclcpp::CallbackGroup::SharedPtr service_group_;
    rclcpp::CallbackGroup::SharedPtr laser_group_;
    std::mutex mutex_;

    bool plan_received_ = false;
    bool plan_success_ = false;
    std::vector<int32_t> current_plan_;
    int plan_index_ = 0;
    int current_direction_ = 1;

    const char* to_string(State s) {
        switch(s) {
            case State::IDLE: return "IDLE";
            case State::END: return "END";
            case State::WAITING_SCAN: return "WAITING_SCAN";
            case State::DRIVING: return "DRIVING";
            case State::TURNING: return "TURNING";
        }
        return "";
    }

    void laser_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
        latest_scan_ = *msg;
        scan_received_ = true;
        State localState;
        State startState;
        bool localReceived;
        bool startReceived;
        bool localSuccess;
        bool startSuccess;
        int localIndex;
        int startIndex;
        std::vector<int32_t> localPlan;
        std::vector<int32_t> startPlan;

        {
            std::lock_guard<std::mutex> lock(mutex_);
            localState = state_;
            startState = state_;
            localReceived = plan_received_;
            startReceived = plan_received_;
            localSuccess = plan_success_;
            startSuccess = plan_success_;
            localIndex = plan_index_;
            startIndex = plan_index_;
            localPlan = current_plan_;
            startPlan = current_plan_;
            RCLCPP_INFO(this->get_logger(), "current state_: %s", to_string(state_));
        }

        if (localState == State::WAITING_SCAN) {
            if (isPathClear()) {
                localState = State::DRIVING;
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    state_ = State::DRIVING;
                }
                driveStraight();
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    state_ = State::IDLE;
                }
                RCLCPP_INFO(this->get_logger(), "Driving one cell!");
            } else {
                localReceived = false;
                localSuccess = false;
                localState = State::END;
                RCLCPP_INFO(this->get_logger(), "Plan is blocked. Stopping!");
            }
        } else if (localState == State::IDLE) {
            if(localIndex < localPlan.size()) {
                localState = State::TURNING;
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    state_ = State::TURNING;
                }
                turnsToDo(localPlan[localIndex]);
                localIndex++;
                scan_received_ = false;
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    state_ = State::WAITING_SCAN;
                }
                RCLCPP_INFO(this->get_logger(), "Now its turning time!");
            } else {
                localReceived = false;
                localSuccess = true;
                localState = State::END;
                RCLCPP_INFO(this->get_logger(), "Finished Plan!");
            }
        }

        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (startState == state_ ) {
                state_ = localState;
            }
            if (startIndex == plan_index_) {
                plan_index_ = localIndex;
            }
            if (startReceived == plan_received_) {
                plan_received_ = localReceived;
            }
            if (startSuccess == plan_success_) {
                plan_success_ = localSuccess;
            }
            if (startPlan == current_plan_) {
                current_plan_ = localPlan;
            }
        }
    }

    void execute_plan_callback(const std::shared_ptr<rmw_request_id_t> request_header, const std::shared_ptr<ExecutePlan::Request> request, std::shared_ptr<ExecutePlan::Response> response) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (plan_received_) {
                RCLCPP_WARN(this->get_logger(), "Already executing a plan, ignoring.");
                response->success = false;

                execute_plan_service_->send_response(*request_header, *response);

                return;
            }
            RCLCPP_INFO(this->get_logger(), "Plan received with %zu actions. Current response: %d", request->plan.size(), response->success);
            current_plan_ = request->plan;
            plan_received_ = true;
            plan_success_ = false;
            plan_index_ = 0;
            state_ = State::IDLE;
        }
        while(rclcpp::ok()) {
            State localState;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                localState = state_;
                // RCLCPP_INFO(this->get_logger(), "We are stuck in this loop :(, %s", to_string(state_));
            }
            if(localState != State::END) {

                rclcpp::sleep_for(std::chrono::milliseconds(100));
            } else {
                break;
            }
        }
        std::lock_guard<std::mutex> lock(mutex_);
        response->success = plan_success_;
    }

    // void execute_plan_callback(const std::shared_ptr<ExecutePlan::Request> request, std::shared_ptr<ExecutePlan::Response> response) {
    //     RCLCPP_INFO(this->get_logger(), "Starting plan, current_direction_ = %d", current_direction_);

    //     for (int action : request->plan) {
    //         RCLCPP_INFO(this->get_logger(), "Action: %d, turns needed: %d", action, (action - current_direction_ + 4) % 4);
    //         turnsToDo(action);

    //         scan_received_ = false;
    //         while(!scan_received_ && rclcpp::ok()) {
    //             rclcpp::spin_some(this->shared_from_this());
    //             rclcpp::sleep_for(std::chrono::milliseconds(10));
    //         }

    //         if (isPathClear()) {
    //             driveStraight();
    //         } else {
    //             RCLCPP_INFO(this->get_logger(), "Path is blocked, stopping plan.");
    //             // plan_received_ = false;
    //             response->success = false;
    //             // current_direction_ = 1;
    //             return;
    //         }
    //     }
    //     // current_direction_ = 1;
    //     // plan_received_ = false;
    //     response->success = true;
    // }

    bool isPathClear() {
        if (!scan_received_) {
            RCLCPP_INFO(this->get_logger(), "No laser data yet!");
            return false;
        }

        int total = static_cast<int>(latest_scan_.ranges.size());
        int center = static_cast<int>(std::round(-latest_scan_.angle_min / latest_scan_.angle_increment));
        const float HALF_FOV = 20.0f * static_cast<float>(M_PI) / 180.0f;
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
            RCLCPP_INFO(this->get_logger(), "Can't move, obstacle at %.2f m", min_dist);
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
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PlanExecutor>();
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
    // node->run();
    // rclcpp::spin(std::make_shared<PlanExecutor>());
    rclcpp::shutdown();
    return 0;
}