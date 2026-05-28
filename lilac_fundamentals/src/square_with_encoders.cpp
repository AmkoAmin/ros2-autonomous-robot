#include "rclcpp/rclcpp.hpp"
#include "create_fundamentals/srv/diff_drive.hpp"
#include "create_fundamentals/msg/sensor_packet.hpp"

const double driving_speed = 3.0;
const double slow_speed = 1.0;
const double turn_speed = 1.5;
const double slow_turn = 0.3;
const double overshoot = 0.05;
const double encoder_1m = 31.00 - overshoot;
const double encoder_90R = 5.033 - (overshoot * 18);

using DiffDrive = create_fundamentals::srv::DiffDrive;
using SensorPacket = create_fundamentals::msg::SensorPacket;

enum class State { DRIVING, TURNING, DONE };

class SquareNode : public rclcpp::Node {
public:
    SquareNode() : Node("encoder_test"), state_(State::DRIVING), side_(0), snapshot_taken_(false) {
        sub_ = this->create_subscription<SensorPacket>(
            "sensor_packet", 10,
            std::bind(&SquareNode::sensorCallback, this, std::placeholders::_1));
        client_ = this->create_client<DiffDrive>("/diff_drive");

        // Wait for service before anything else
        while (!client_->wait_for_service(std::chrono::seconds(1)))
            RCLCPP_INFO(this->get_logger(), "Waiting for /diff_drive...");

        RCLCPP_INFO(this->get_logger(), "Ready — waiting for first encoder reading...");
    }

private:
    void sensorCallback(const SensorPacket::SharedPtr msg) {
        enc_left_ = msg->encoder_left;
        enc_right_ = msg->encoder_right;

        if (state_ == State::DONE) return;

        // Take a snapshot of the starting encoder value
        // once per motion segment
        if (!snapshot_taken_) {
            RCLCPP_INFO(this->get_logger(), "Overshoot %.3f", enc_right_ - start_right_);

            start_right_ = enc_right_;
            start_left_ = enc_left_;
            snapshot_taken_ = true;

            if (state_ == State::DRIVING) {
                RCLCPP_INFO(this->get_logger(), "Side %d — driving...", side_ + 1);
                sendCommandIfChanged(driving_speed, driving_speed);
            } else if (state_ == State::TURNING) {
                RCLCPP_INFO(this->get_logger(), "Side %d — turning...", side_ + 1);
                sendCommandIfChanged(-turn_speed, turn_speed);
            }
            return;
        }

        // Check progress
        float delta_right = enc_right_ - start_right_;
        float delta_left  = enc_left_  - start_left_;

        if (state_ == State::DRIVING) {
            float avg = (delta_left + delta_right) / 2.0;
            float remaining = encoder_1m - avg;

            float wheel_error = delta_left - delta_right;
            double correction = wheel_error * 0.1;

            double speed;

            if (avg >= encoder_1m * 0.65) {
                double t = remaining / (encoder_1m * 0.35);
                t = std::max(0.0, std::min(1.0, t));
                speed = slow_speed + (driving_speed - slow_speed) * t;
            } else {
                speed = driving_speed;
            }
            
            sendCommandIfChanged(speed - correction, speed + correction);
            RCLCPP_INFO(this->get_logger(), "Driving — avg: %.3f / %.3f error: %.3f", avg, encoder_1m, wheel_error);              

            if (remaining <= 0) {
                sendStop();
                rclcpp::sleep_for(std::chrono::milliseconds(500));
                RCLCPP_INFO(this->get_logger(), "Drive done.");
                state_          = State::TURNING;
                snapshot_taken_ = false;  // trigger new snapshot for turn
            }
  

        } else if (state_ == State::TURNING) {
            float remaining = encoder_90R - delta_right;

            double speed;

            if (delta_right >= encoder_90R * 0.65) {
                double t = remaining / (encoder_90R * 0.35);
                t = std::max(0.0, std::min(1.0, t));
                speed = slow_turn + (turn_speed - slow_turn) * t;
            } else {
                speed = turn_speed;
            }

            speed = quantizeSpeed(speed);
            sendCommandIfChanged(-speed, speed);
            
            RCLCPP_INFO(this->get_logger(), "Turning — R: %.3f / %.3f", delta_right, encoder_90R);

            if (remaining <= 0) {
                sendStop();
                RCLCPP_INFO(this->get_logger(), "Turn done.");
                side_++;
                rclcpp::sleep_for(std::chrono::milliseconds(2000));

                if (side_ >= 4) {
                    RCLCPP_INFO(this->get_logger(), "Square complete!");
                    state_ = State::DONE;
                } else {
                    state_  = State::DRIVING;
                    snapshot_taken_ = false;  // trigger new snapshot for next drive
                }
            }
        }

        last_left_ = enc_left_;
        last_right_ = enc_right_;
    }

    double quantizeSpeed(double speed, double step = 0.25) {
        return std::round(speed / step) * step;
    }

    void sendCommand(double left, double right) {
        auto req = std::make_shared<DiffDrive::Request>();
        req->left = left;
        req->right = right;
        client_->async_send_request(req);
    }

    void sendStop() {
        // Send stop several times to try overwrite queued commands
        for (int i = 0; i < 5; i++) {
            sendCommand(0.0, 0.0);
        }
        last_sent_left_ = 0.0;
        last_sent_right_ = 0.0;
    }

    void sendCommandIfChanged(double left, double right) {
        if (std::abs(left - last_sent_left_)  > kCommandThreshold_ ||
            std::abs(right - last_sent_right_) > kCommandThreshold_) {
            sendCommand(left, right);
            last_sent_left_ = left;
            last_sent_right_ = right;
        }
    }

    rclcpp::Subscription<SensorPacket>::SharedPtr sub_;
    rclcpp::Client<DiffDrive>::SharedPtr client_;

    State state_;
    int   side_;
    bool  snapshot_taken_;

    float enc_left_   = 0.0;
    float enc_right_  = 0.0;
    float start_left_ = 0.0;
    float start_right_= 0.0;
    float last_left_ = 0.0;
    float last_right_ = 0.0;
    float last_sent_left_ = -999.0;
    float last_sent_right_ = -999.0;
    static constexpr double kCommandThreshold_ = 0.05;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SquareNode>());
    rclcpp::shutdown();
    return 0;
}
