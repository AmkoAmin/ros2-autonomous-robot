#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "create_fundamentals/srv/diff_drive.hpp"
#include <cmath>
#include <limits>
#include <chrono>
#include <csignal>
#include <atomic>

const float  OBSTACLE_THRESHOLD = 0.12f;
const float  DRIVE_SPEED        = 2.0f;
const float  TURN_SPEED         = 1.0f;
const double TURN_DURATION      = 1.0;

static std::atomic<bool> g_shutdown{false};

void signalHandler(int /*sig*/)
{
    g_shutdown.store(true);
}

class Wanderer : public rclcpp::Node
{
public:
    Wanderer() : Node("wanderer"), scanReceived_(false), turnDir_(1),
                 turning_(false)
    {
        sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "scan_filtered", 1,
            std::bind(&Wanderer::laserCallback, this, std::placeholders::_1));

        client_ = this->create_client<create_fundamentals::srv::DiffDrive>("diff_drive");
    }

    void run()
    {
        while (rclcpp::ok() && !g_shutdown &&
               !client_->wait_for_service(std::chrono::seconds(1))) {
            RCLCPP_INFO(this->get_logger(), "Waiting for diff_drive service...");
        }
        if (!rclcpp::ok() || g_shutdown) return;

        RCLCPP_INFO(this->get_logger(), "diff_drive service available — starting wanderer");

        rclcpp::Rate rate(10);

        while (rclcpp::ok() && !g_shutdown) {
            rclcpp::spin_some(shared_from_this());

            float dist = minFrontDistance();
            auto  now  = std::chrono::steady_clock::now();

            if (turning_) {
                double elapsed = std::chrono::duration<double>(now - turnStart_).count();
                if (elapsed >= TURN_DURATION) {
                    turning_ = false;
                    turnDir_ = -turnDir_;
                } else {
                    callDiffDrive(-turnDir_ * TURN_SPEED, turnDir_ * TURN_SPEED);
                }
            } else if (dist <= OBSTACLE_THRESHOLD) {
                RCLCPP_INFO(this->get_logger(), "Obstacle at %.2f m — turning %s",
                            dist, turnDir_ > 0 ? "left" : "right");
                callDiffDrive(-turnDir_ * TURN_SPEED, turnDir_ * TURN_SPEED);
                turning_   = true;
                turnStart_ = now;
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

        const auto& scan  = latestScan_;
        int         total = static_cast<int>(scan.ranges.size());

        // Index of the ray pointing straight ahead (angle = 0°)
        int center = static_cast<int>(std::round(-scan.angle_min / scan.angle_increment));

        // ±30° window around forward direction
        const float HALF_FOV = 90.0f * static_cast<float>(M_PI) / 180.0f;
        int window = static_cast<int>(std::round(HALF_FOV / scan.angle_increment));

        float minDist = std::numeric_limits<float>::infinity();
        for (int i = center - window; i <= center + window; ++i) {
            if (i < 0 || i >= total) continue;
            float r = scan.ranges[i];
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
    bool turning_;
    std::chrono::steady_clock::time_point turnStart_;
};

int main(int argc, char **argv)
{
    std::signal(SIGINT,  signalHandler);
    std::signal(SIGTERM, signalHandler);
    std::signal(SIGHUP,  signalHandler);

    rclcpp::init(argc, argv);
    auto node = std::make_shared<Wanderer>();
    node->run();
    rclcpp::shutdown();
    return 0;
}
