#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include <cmath>
#include <sstream>
#include <iomanip>

class LaserLogger : public rclcpp::Node
{
public:
    LaserLogger() : Node("laser_logger")
    {
        sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "scan_filtered", 1,
            std::bind(&LaserLogger::laserCallback, this, std::placeholders::_1));

        RCLCPP_INFO(this->get_logger(), "laser_logger started — waiting for scans on 'scan_filtered'");
    }

private:
    void laserCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        const int total = static_cast<int>(msg->ranges.size());

        RCLCPP_INFO(this->get_logger(),
                    "--- Scan #%lu | %d rays | angle_min=%.3f rad | angle_max=%.3f rad | "
                    "angle_increment=%.5f rad | range_min=%.2f m | range_max=%.2f m ---",
                    ++scanCount_, total,
                    msg->angle_min, msg->angle_max, msg->angle_increment,
                    msg->range_min, msg->range_max);

        std::ostringstream oss;
        oss << std::fixed << std::setprecision(3);

        for (int i = 0; i < total; ++i) {
            float angle_rad = msg->angle_min + i * msg->angle_increment;
            float angle_deg = angle_rad * 180.0f / static_cast<float>(M_PI);
            float r         = msg->ranges[i];

            oss << "[" << i << "] "
                << std::setw(7) << angle_deg << "° -> ";

            if (std::isfinite(r)) {
                oss << r << " m";
            } else if (std::isinf(r)) {
                oss << "inf";
            } else {
                oss << "nan";
            }
            oss << "\n";
        }

        RCLCPP_INFO(this->get_logger(), "\n%s", oss.str().c_str());
    }

    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_;
    unsigned long scanCount_ = 0;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<LaserLogger>());
    rclcpp::shutdown();
    return 0;
}
