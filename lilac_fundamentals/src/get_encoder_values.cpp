#include "rclcpp/rclcpp.hpp"
#include <cstdlib>
#include "create_fundamentals/srv/diff_drive.hpp"
#include "create_fundamentals/msg/sensor_packet.hpp"

const double driving_speed = 3.0;
const double driving_time = 5.0;
const double turning_speed = 1.5;
const double turning_time = 17.5;

double encoder_value_left = 0.0;
double encoder_value_right = 0.0;

using DiffDrive = create_fundamentals::srv::DiffDrive;
using SensorPacket = create_fundamentals::msg::SensorPacket;

void sensorCallback(const SensorPacket::SharedPtr msg) {
    encoder_value_left = msg->encoder_left;
    encoder_value_right = msg->encoder_right;
}

void waitForFreshEncoder(rclcpp::Node::SharedPtr node) {
    auto timeout = node->now() + rclcpp::Duration::from_seconds(0.5);
    while(node->now() < timeout) {
	rclcpp::spin_some(node);
	rclcpp::sleep_for(std::chrono::milliseconds(10));
    }
}

void driveStraight(rclcpp::Node::SharedPtr node, rclcpp::Client<DiffDrive>::SharedPtr client) {
    waitForFreshEncoder(node);
    float before_left = encoder_value_left;
    float before_right = encoder_value_right;

    auto req = std::make_shared<DiffDrive::Request>();
    for (int i = 0; i < 5; i++) {
        req->left = req->right = driving_speed;
        client->async_send_request(req);
        rclcpp::sleep_for(std::chrono::seconds(static_cast<int>(driving_time)));

        req->left = req->right = 0.0;
        client->async_send_request(req);
        rclcpp::sleep_for(std::chrono::milliseconds(500));

        waitForFreshEncoder(node);
        RCLCPP_INFO(node->get_logger(), "Driving for 5 seconds: left: %f, right: %f", (encoder_value_left - before_left), (encoder_value_right - before_right));

        rclcpp::sleep_for(std::chrono::seconds(3));

        before_left = encoder_value_left;
        before_right = encoder_value_right;
    }
}

void do360(rclcpp::Node::SharedPtr node, rclcpp::Client<DiffDrive>::SharedPtr client) {
    waitForFreshEncoder(node);
    float before_left = encoder_value_left;
    float before_right = encoder_value_right;

    auto req = std::make_shared<DiffDrive::Request>();
    for (int i = 0; i < 5; i++) {
	req->left = turning_speed;
	req->right = -turning_speed;
	client->async_send_request(req);
	rclcpp::sleep_for(std::chrono::milliseconds(static_cast<int>(turning_time * 1000)));

	req->left = req->right = 0.0;
	client->async_send_request(req);
	rclcpp::sleep_for(std::chrono::milliseconds(500));

	waitForFreshEncoder(node);
	RCLCPP_INFO(node->get_logger(), "Turning for 17 seconds: left: %f, right: %f", (encoder_value_left - before_left), (encoder_value_right - before_right));
	rclcpp::sleep_for(std::chrono::seconds(3));

	before_left = encoder_value_left;
	before_right = encoder_value_right;
    }
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("encoder_test");
    auto sub = node->create_subscription<SensorPacket>("sensor_packet", 10, sensorCallback);
    auto client = node->create_client<DiffDrive>("/diff_drive");

    while(!client->wait_for_service(std::chrono::seconds(1))) {
	RCLCPP_INFO(node->get_logger(), "Waiting for /diff_drive...");
    }

    // driveStraight(node, client);
    do360(node, client);

    rclcpp::shutdown();
    return 0;
}
