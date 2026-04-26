#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "create_fundamentals/srv/diff_drive.hpp"
#include <cmath>
#include <limits>
#include <chrono>

const float  OBSTACLE_THRESHOLD = 0.5f;
const float  DRIVE_SPEED        = 10.0f;
const float  TURN_SPEED         = 5.0f;
const double TURN_DURATION      = 1.0;

class Wanderer : public rclcpp::Node
{
public:
    Wanderer() : Node("wanderer"), scanReceived_(false), turnDir_(1)
    {
        sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "scan_filtered", 1,
            std::bind(&Wanderer::laserCallback, this, std::placeholders::_1));

        client_ = this->create_client<create_fundamentals::srv::DiffDrive>("diff_drive");
    }

    void run()
    {
        rclcpp::Rate rate(10);

        while (rclcpp::ok()) {
            rclcpp::spin_some(shared_from_this());

            float dist = minFrontDistance();

            if (dist < OBSTACLE_THRESHOLD) {
                RCLCPP_INFO(this->get_logger(), "Obstacle at %.2f m — turning %s",
                            dist, turnDir_ > 0 ? "left" : "right");
                callDiffDrive(-turnDir_ * TURN_SPEED, turnDir_ * TURN_SPEED);
                rclcpp::sleep_for(std::chrono::milliseconds(
                    static_cast<int>(TURN_DURATION * 1000)));
                turnDir_ = -turnDir_;
            } else {
                RCLCPP_INFO(this->get_logger(), "Path clear (%.2f m) — driving forward", dist);
                callDiffDrive(DRIVE_SPEED, DRIVE_SPEED);
            }

            rate.sleep();
        }

        callDiffDrive(0.0f, 0.0f);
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

        int total  = static_cast<int>(latestScan_.ranges.size());
        int center = total / 2;
        int window = total / 6; // roughly 60° in front

        float minDist = std::numeric_limits<float>::infinity();
        for (int i = center - window; i <= center + window; ++i) {
            if (i < 0 || i >= total) continue;
            float r = latestScan_.ranges[i];
            if (std::isfinite(r) && r < minDist)
                minDist = r;
        }
        return minDist;
    }

    void callDiffDrive(float left, float right)
    {
        auto request    = std::make_shared<create_fundamentals::srv::DiffDrive::Request>();
        request->left   = left;
        request->right  = right;
        client_->async_send_request(request);
    }

    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_;
    rclcpp::Client<create_fundamentals::srv::DiffDrive>::SharedPtr client_;
    sensor_msgs::msg::LaserScan latestScan_;
    bool scanReceived_;
    int  turnDir_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<Wanderer>();
    node->run();
    rclcpp::shutdown();
    return 0;
}
