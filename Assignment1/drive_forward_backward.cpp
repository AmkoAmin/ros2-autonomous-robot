#include "rclcpp/rclcpp.hpp"
#include "create_fundamentals/srv/diff_drive.hpp"

#include <chrono>
#include <cmath>
#include <memory>

using namespace std::chrono_literals;

class DriveForwardBackwardNode : public rclcpp::Node
{
public:
    DriveForwardBackwardNode()
    : Node("drive_forward_backward")
    {
        client_ = this->create_client<create_fundamentals::srv::DiffDrive>("/diff_drive");
    }

    void run()
    {
        waitForService();

        static constexpr double distance = 0.40;  // 40 cm
        static constexpr double driving_speed_ = 3.0;
        static constexpr double wheel_radius_ = 0.0326;

        RCLCPP_INFO(get_logger(), "Starting forward/backward test");

        // Drive forward 40 cm
        RCLCPP_INFO(get_logger(), "Driving forward %.2f m", distance);
        driveDistance(distance, driving_speed_, wheel_radius_);

        rclcpp::sleep_for(1000ms);

        // Drive backward 40 cm
        RCLCPP_INFO(get_logger(), "Driving backward %.2f m", distance);
        driveDistance(-distance, driving_speed_, wheel_radius_);

        RCLCPP_INFO(get_logger(), "Test complete — robot should be back at start");
    }

private:
    void driveDistance(
        const double distance,
        const double driving_speed,
        const double wheel_radius)
    {
        const double drive_time = std::abs(distance) / (driving_speed * wheel_radius);
        RCLCPP_INFO(get_logger(), "driveDistance: %.3f m (time %.3f s)", distance, drive_time);

        if (distance >= 0.0) drive(driving_speed, driving_speed);
        else                 drive(-driving_speed, -driving_speed);

        rclcpp::sleep_for(std::chrono::milliseconds(static_cast<int>(drive_time * 1000.0)));
        drive(0.0, 0.0);

        rclcpp::sleep_for(500ms);
    }

    void drive(const double left, const double right)
    {
        auto req = std::make_shared<create_fundamentals::srv::DiffDrive::Request>();
        req->left = left;
        req->right = right;
        client_->async_send_request(req);
    }

    void waitForService()
    {
        while (!client_->wait_for_service(std::chrono::seconds(1))) {
            RCLCPP_INFO(get_logger(), "waiting for /diff_drive");
        }
    }

    rclcpp::Client<create_fundamentals::srv::DiffDrive>::SharedPtr client_;
};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<DriveForwardBackwardNode>();
    node->run();
    rclcpp::shutdown();
    return 0;
}
