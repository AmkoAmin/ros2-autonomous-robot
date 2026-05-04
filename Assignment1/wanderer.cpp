#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "create_fundamentals/srv/diff_drive.hpp"
#include <chrono>
#include <cmath>
#include <limits>

const float OBSTACLE_THRESHOLD = 0.22f;
const float DRIVE_SPEED        = 4.0f;
const float TURN_SPEED         = 2.0f;

using DiffDrive = create_fundamentals::srv::DiffDrive;

class Wanderer : public rclcpp::Node
{
public:
    Wanderer() : Node("wanderer"), scanReceived_(false)
    {
        sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "scan_filtered", 1,
            std::bind(&Wanderer::laserCallback, this, std::placeholders::_1));

        client_ = this->create_client<DiffDrive>("diff_drive");
    }

    void run()
    {
        while (rclcpp::ok() && !client_->wait_for_service(std::chrono::seconds(1))) {
            RCLCPP_INFO(this->get_logger(), "Waiting for diff_drive service...");
        }
        RCLCPP_INFO(this->get_logger(), "diff_drive service available — starting wanderer");

        rclcpp::Rate rate(10);
        while (rclcpp::ok()) {
            rclcpp::spin_some(shared_from_this());

            float dist = minFrontDistance();

            if (dist <= OBSTACLE_THRESHOLD) {
                RCLCPP_INFO(this->get_logger(), "Obstacle at %.2f m — turning in place", dist);
                drive(-TURN_SPEED, TURN_SPEED);
            } else {
                RCLCPP_INFO(this->get_logger(), "Path clear (%.2f m) — driving forward", dist);
                drive(DRIVE_SPEED, DRIVE_SPEED);
            }

            rate.sleep();
        }

        drive(0.0f, 0.0f);
    }

private:
    void laserCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        latestScan_   = *msg;
        scanReceived_ = true;
    }

    float minFrontDistance()
    {
        if (!scanReceived_) return std::numeric_limits<float>::infinity();

        const auto& scan  = latestScan_;
        int         total = static_cast<int>(scan.ranges.size());

        int center = static_cast<int>(std::round(-scan.angle_min / scan.angle_increment));

        const float HALF_FOV = 90.0f * static_cast<float>(M_PI) / 180.0f;
        int window = static_cast<int>(std::round(HALF_FOV / scan.angle_increment));

        float minDist = std::numeric_limits<float>::infinity();
        for (int i = center - window; i <= center + window; ++i) {
            if (i < 0 || i >= total) continue;
            float r = scan.ranges[i];
            if (std::isfinite(r) && r >= scan.range_min && r < minDist)
                minDist = r;
        }
        return minDist;
    }

    void drive(float left, float right)
    {
        auto request   = std::make_shared<DiffDrive::Request>();
        request->left  = left;
        request->right = right;
        client_->async_send_request(request);
    }

    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_;
    rclcpp::Client<DiffDrive>::SharedPtr client_;
    sensor_msgs::msg::LaserScan latestScan_;
    bool scanReceived_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<Wanderer>();
    node->run();
    rclcpp::shutdown();
    return 0;
}
