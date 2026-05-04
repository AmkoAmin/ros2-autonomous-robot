#include "rclcpp/rclcpp.hpp"
#include <cstdlib>
#include "create_fundamentals/srv/diff_drive.hpp"
#include "create_fundamentals/msg/sensor_packet.hpp"
#include <math.h>


// Wheel properties
const double wheel_radius = 0.0326;
const double wheel_base = 0.264;
const double radius_error_correction = 0.002;

// Drive one meter
const double driving_speed = 3.0;
const double driving_distance = 1.0;
const double driving_timeF = 1.0 / (driving_speed * (wheel_radius - radius_error_correction));
const double driving_timeB = 1.0 / (driving_speed * wheel_radius);

// Turn 90°
const double turn_speed = 1.5;
const double turn_angle = M_PI / 2;
const double turn_time = (wheel_base * turn_angle) / ((turn_speed * 2.0) * (wheel_radius - radius_error_correction));

using DiffDrive = create_fundamentals::srv::DiffDrive;

void sensorCallback(const create_fundamentals::msg::SensorPacket::SharedPtr msg) {
    RCLCPP_INFO(rclcpp::get_logger("square"),
        "left encoder: %f, right encoder: %f",
        msg->encoder_left, msg->encoder_right);
}

void drive(rclcpp::Client<DiffDrive>::SharedPtr client, double left, double right) {
    auto request = std::make_shared<DiffDrive::Request>();
    request->left  = left;
    request->right = right;
    client->async_send_request(request);
}

void driveStraight50(rclcpp::Client<DiffDrive>::SharedPtr client) {
    RCLCPP_INFO(rclcpp::get_logger("square"), "Driving one meter...");
    drive(client, -driving_speed, -driving_speed);
    rclcpp::sleep_for(std::chrono::milliseconds(static_cast<int>((driving_timeF/2.0) * 1000)));
    drive(client, 0.0, 0.0);
    rclcpp::sleep_for(std::chrono::milliseconds(500));
}

void driveBack50(rclcpp::Client<DiffDrive>::SharedPtr client) {
    RCLCPP_INFO(rclcpp::get_logger("square"), "Driving one meter...");
    drive(client, -driving_speed, -driving_speed);
    rclcpp::sleep_for(std::chrono::milliseconds(static_cast<int>((driving_timeB/2.0) * 1000)));
    drive(client, 0.0, 0.0);
    rclcpp::sleep_for(std::chrono::milliseconds(500));
}

void turnLeft(rclcpp::Client<DiffDrive>::SharedPtr client) {
    RCLCPP_INFO(rclcpp::get_logger("square"), "Turning 90 degrees left...");
    drive(client, -turn_speed, turn_speed);
    rclcpp::sleep_for(std::chrono::milliseconds(static_cast<int>(turn_time * 1000)));
    drive(client, 0.0, 0.0);
    rclcpp::sleep_for(std::chrono::milliseconds(500));
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("perfect_square");

  auto sub = node->create_subscription<create_fundamentals::msg::SensorPacket>(
      "sensor_packet", 10, sensorCallback);

  auto client = node->create_client<DiffDrive>("/diff_drive");
  while (!client->wait_for_service(std::chrono::seconds(1))) {
      RCLCPP_INFO(node->get_logger(), "Waiting for /diff_drive service...");
  }

  RCLCPP_INFO(node->get_logger(), "Starting square...");
  driveStraight50(client);
  driveBack50(client);
  RCLCPP_INFO(node->get_logger(), "Square complete!");

  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
