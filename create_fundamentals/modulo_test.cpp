#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "create_fundamentals/srv/diff_drive.hpp"

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>

using namespace std::chrono_literals;

class ModuloTestNode : public rclcpp::Node
{
public:
    ModuloTestNode()
    : Node("modulo_test")
    {
        client_ = this->create_client<create_fundamentals::srv::DiffDrive>("/diff_drive");

        scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan_filtered",
            10,
            std::bind(&ModuloTestNode::scanCallback, this, std::placeholders::_1));
    }

    void run()
    {
        waitForService();

        // Parameters matching original algorithm
        static constexpr double sensor_offset = 0.12;
        static constexpr double cell_size = 0.8;
        static constexpr double target_sensor_dist = 0.4 - sensor_offset; // 0.28 m
        static constexpr double drive_step = 0.50;
        static constexpr double wall_threshold = 1.5;
        static constexpr double max_drive = 5.0;

        RCLCPP_INFO(get_logger(), "Starting Phase 4/5 test (assume aligned + 90deg)");

        // Wait for an initial scan
        sensor_msgs::msg::LaserScan s = waitForScan();
        double driven = 0.0;
        double measurement = getWallDistance();

        RCLCPP_INFO(get_logger(), "Initial measurement: %.3f m", measurement);

        // Phase 4: drive in steps until wall found or max_drive reached
        while ((!std::isfinite(measurement) || measurement > wall_threshold) && driven < max_drive) {
            RCLCPP_INFO(get_logger(), "Phase4: driving step %.2f m (driven so far %.2f m)", drive_step, driven);
            driveStraight50();
            driven += drive_step;
            measurement = getWallDistance();
            RCLCPP_INFO(get_logger(), "Phase4: driven=%.2f m, measurement=%.3f m", driven, measurement);
        }

        if (!std::isfinite(measurement) || measurement > wall_threshold) {
            RCLCPP_WARN(get_logger(), "Phase4: no wall found within %.1f m — aborting Phase5", max_drive);
            return;
        }

        RCLCPP_INFO(get_logger(), "Phase4: wall detected at %.3f m after driving %.2f m", measurement, driven);

        // Phase 5: first go back by the full driven distance, then center in the cell.
        RCLCPP_INFO(get_logger(), "Phase5: driving back full driven distance %.3f m", driven);
        // drive back in 0.5 m chunks using the precise helper; handle remainder
        double remaining = driven;
        while (remaining >= 0.5 - 1e-9) {
            driveBack50();
            remaining -= 0.5;
        }
        if (remaining > 1e-6) {
            driveDistance(-remaining);
        }

        const double corrected_measurement = measurement - sensor_offset;
            double modulo_value = std::fmod(driven + corrected_measurement, cell_size);
            if (modulo_value < 0.0) {
                modulo_value += cell_size;
            }
        const double center_offset = modulo_value - 0.4;

        RCLCPP_INFO(
            get_logger(),
            "Phase5: corrected_measurement=%.3f modulo=%.3f center_offset=%.3f",
            corrected_measurement,
            modulo_value,
            center_offset);

        if (center_offset < 0.0) {
            const double back_distance = 0.4 - modulo_value;
            RCLCPP_INFO(get_logger(), "Phase5: modulo < 0.4, driving back %.3f m", back_distance);
            driveDistance(-back_distance);
        } else if (center_offset > 0.0) {
            const double forward_distance = modulo_value - 0.4;
            RCLCPP_INFO(get_logger(), "Phase5: modulo > 0.4, driving forward %.3f m", forward_distance);
            driveDistance(forward_distance);
        } else {
            RCLCPP_INFO(get_logger(), "Phase5: already centered after returning");
        }

        RCLCPP_INFO(get_logger(), "Phase5: done — centered (sensor target %.3f m)", target_sensor_dist);
    }

private:
    static constexpr double wheel_radius_  = 0.0326;
    static constexpr double wheel_base_    = 0.264;
    static constexpr double turn_speed_    = 4.5;
    static constexpr double driving_speed_ = 3.0;
    // Empirically observed: backward motion is ~20% faster than forward
    static constexpr double backward_speed_factor_ = 1.2;

    // Small empirical correction used by precise 50cm helpers
    static constexpr double radius_error_correction_ = 0.002;

    void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        last_scan_ = *msg;
        has_scan_ = true;
    }

    sensor_msgs::msg::LaserScan waitForScan()
    {
        has_scan_ = false;
        while (rclcpp::ok() && !has_scan_) {
            rclcpp::spin_some(shared_from_this());
            rclcpp::sleep_for(50ms);
        }
        return last_scan_;
    }

    double getWallDistance()
    {
        const sensor_msgs::msg::LaserScan scan = waitForScan();
        const double cone = degreesToRadians(15.0);
        double min_dist = std::numeric_limits<double>::infinity();

        for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
            const double angle = static_cast<double>(scan.angle_min) + static_cast<double>(i) * static_cast<double>(scan.angle_increment);
            if (std::abs(normalizeAngle(angle)) > cone) continue;
            const float r = scan.ranges[i];
            if (!std::isfinite(r) || r <= scan.range_min || r >= scan.range_max) continue;
            // Artificially limit visible range to 1.0 m
            if (r > 1.0f) continue;
            if (static_cast<double>(r) < min_dist) min_dist = static_cast<double>(r);
        }
        return min_dist;
    }

    void driveDistance(const double distance)
    {
        const double nominal_linear_speed = driving_speed_ * wheel_radius_;
        const double actual_linear_speed = (distance < 0.0)
            ? nominal_linear_speed * backward_speed_factor_
            : nominal_linear_speed;

        const double drive_time = std::abs(distance) / actual_linear_speed;
        RCLCPP_INFO(get_logger(), "driveDistance: %.3f m (time %.3f s) nominal_speed=%.3f actual_speed=%.3f",
            distance, drive_time, nominal_linear_speed, actual_linear_speed);

        if (distance >= 0.0) drive(driving_speed_, driving_speed_);
        else                 drive(-driving_speed_, -driving_speed_);

        rclcpp::sleep_for(std::chrono::milliseconds(static_cast<int>(drive_time * 1000.0)));
        drive(0.0, 0.0);

        rclcpp::sleep_for(500ms);
    }

    // Precise 50cm forward using time-based helper from 50cmbacknforand90turn.cpp
    void driveStraight50()
    {
        const double driving_speed = driving_speed_;
        const double driving_timeF = 1.0 / (driving_speed * (wheel_radius_ - radius_error_correction_));
        const double half_time = driving_timeF / 2.0;
        RCLCPP_INFO(get_logger(), "driveStraight50: driving +0.50 m (time %.3f s)", half_time);
        drive(-driving_speed, -driving_speed);
        rclcpp::sleep_for(std::chrono::milliseconds(static_cast<int>(half_time * 1000.0)));
        drive(0.0, 0.0);
        rclcpp::sleep_for(500ms);
    }

    // Precise 50cm back using time-based helper
    void driveBack50()
    {
        const double driving_speed = driving_speed_;
        const double driving_timeB = 1.0 / (driving_speed * wheel_radius_);
        const double half_time = driving_timeB / 2.0;
        RCLCPP_INFO(get_logger(), "driveBack50: driving -0.50 m (time %.3f s)", half_time);
        drive(-driving_speed, -driving_speed);
        rclcpp::sleep_for(std::chrono::milliseconds(static_cast<int>(half_time * 1000.0)));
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

    double degreesToRadians(const double degrees) const { return degrees * M_PI / 180.0; }
    double normalizeAngle(double angle) const {
        while (angle >  M_PI) angle -= 2.0 * M_PI;
        while (angle <= -M_PI) angle += 2.0 * M_PI;
        return angle;
    }

    void waitForService()
    {
        while (!client_->wait_for_service(std::chrono::seconds(1))) {
            RCLCPP_INFO(get_logger(), "waiting for /diff_drive");
        }
    }

    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Client<create_fundamentals::srv::DiffDrive>::SharedPtr client_;
    sensor_msgs::msg::LaserScan last_scan_;
    bool has_scan_ = false;
};

int main(int argc, char ** argv)
{
    // Support a lightweight self-test mode that validates modulo and offset math
    // without starting the ROS node loop. Usage: ./modulo_test --self-test
    if (argc > 1 && std::string(argv[1]) == "--self-test") {
        // run a few representative scenarios
        std::cout << "Running self-test for modulo/offset logic\n";
        static constexpr double sensor_offset = 0.12;
        static constexpr double cell_size = 0.8;

        struct Case { double driven; double measurement; };
        Case cases[] = {
            {0.6, 0.52},   // typical measurement (sensor reading)
            {1.2, 0.30},
            {2.3, 0.75},
            {-0.8, 0.45}, // negative driven shouldn't normally happen here but test
        };

        for (const auto &c : cases) {
            const double corrected_measurement = c.measurement - sensor_offset;
            double modulo_value = std::fmod(c.driven + corrected_measurement, cell_size);
            if (modulo_value < 0.0) modulo_value += cell_size;
            const double center_offset = modulo_value - 0.4;
            std::cout
                << "driven=" << c.driven
                << " raw_meas=" << c.measurement
                << " corrected_meas=" << corrected_measurement
                << " modulo=" << modulo_value
                << " center_offset=" << center_offset
                << "\n";
        }

        std::cout << "Self-test done (note: this only validates math, not robot movement).\n";
        return 0;
    }

    rclcpp::init(argc, argv);
    auto node = std::make_shared<ModuloTestNode>();
    node->run();
    rclcpp::shutdown();
    return 0;
}