#include "lilac_fundamentals/smooth_moves.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <utility>

namespace lilac_fundamentals
{

SmoothMoves::SmoothMoves(
    rclcpp::Node & node,
    DriveCommand drive,
    StopCommand stop,
    ReadSideWalls read_side_walls,
    ObstacleDetected obstacle_detected,
    SetDriving set_driving)
: node_(node),
  drive_(std::move(drive)),
  stop_(std::move(stop)),
  read_side_walls_(std::move(read_side_walls)),
  obstacle_detected_(std::move(obstacle_detected)),
  set_driving_(std::move(set_driving))
{
}

void SmoothMoves::reset(
    const int initial_direction,
    const SmoothCellPosition initial_position)
{
    current_direction_ =
        initial_direction;

    position_ =
        initial_position;

    resetCruiseSpeed();
}

bool SmoothMoves::isValidDirection(
    const int direction) const
{
    return direction >= 0 && direction <= 3;
}

int SmoothMoves::currentDirection() const
{
    return current_direction_;
}

void SmoothMoves::setCurrentDirection(
    const int direction)
{
    current_direction_ =
        direction;
}

SmoothCellPosition SmoothMoves::position() const
{
    return position_;
}

bool SmoothMoves::isAtCenter() const
{
    return position_ == SmoothCellPosition::Center;
}

const char * SmoothMoves::positionName() const
{
    if (position_ == SmoothCellPosition::Center) {
        return "center";
    }

    return "boundary";
}

uint8_t SmoothMoves::positionAsMessageValue() const
{
    return static_cast<uint8_t>(position_);
}

int SmoothMoves::turnDirection(
    const int from_direction,
    const int to_direction) const
{
    const int turns_needed =
        (to_direction - from_direction + 4) % 4;

    if (turns_needed == 1) {
        return 1;
    }

    if (turns_needed == 3) {
        return 0;
    }

    return -1;
}

bool SmoothMoves::isUTurn(
    const int from_direction,
    const int to_direction) const
{
    const int turns_needed =
        (to_direction - from_direction + 4) % 4;

    return turns_needed == 2;
}

bool SmoothMoves::obstacleDetected() const
{
    return obstacle_detected_();
}

bool SmoothMoves::executeTurnTo(
    const int target_direction)
{
    if (!isValidDirection(target_direction)) {
        RCLCPP_ERROR(
            node_.get_logger(),
            "Invalid turn target direction=%d",
            target_direction);

        return false;
    }

    if (!isAtCenter()) {
        RCLCPP_ERROR(
            node_.get_logger(),
            "Turn requested from boundary; turns are only allowed at center");

        return false;
    }

    alignToFirstDirection(target_direction);
    return !obstacleDetected();
}

bool SmoothMoves::executeHalfStraight(
    const int direction)
{
    if (!isValidDirection(direction)) {
        RCLCPP_ERROR(
            node_.get_logger(),
            "Invalid half-straight direction=%d",
            direction);

        return false;
    }

    if (current_direction_ != direction) {
        if (!isAtCenter()) {
            RCLCPP_ERROR(
                node_.get_logger(),
                "Half straight requested with heading mismatch at boundary");

            return false;
        }

        alignToFirstDirection(direction);
    }

    driveStraightHalf();
    return !obstacleDetected();
}

bool SmoothMoves::executeFullStraight(
    const int direction)
{
    if (!isValidDirection(direction)) {
        RCLCPP_ERROR(
            node_.get_logger(),
            "Invalid full-straight direction=%d",
            direction);

        return false;
    }

    if (current_direction_ != direction) {
        RCLCPP_ERROR(
            node_.get_logger(),
            "Full straight requested for direction=%d while current_direction=%d",
            direction,
            current_direction_);

        return false;
    }

    if (isAtCenter()) {
        RCLCPP_ERROR(
            node_.get_logger(),
            "Full straight requested from center; adaptive plans use full straight boundary-to-boundary");

        return false;
    }

    driveStraightFull();
    return !obstacleDetected();
}

bool SmoothMoves::executeCurve(
    const int from_direction,
    const int to_direction)
{
    if (!isValidDirection(from_direction) ||
        !isValidDirection(to_direction))
    {
        RCLCPP_ERROR(
            node_.get_logger(),
            "Invalid curve directions from=%d to=%d",
            from_direction,
            to_direction);

        return false;
    }

    if (current_direction_ != from_direction) {
        RCLCPP_ERROR(
            node_.get_logger(),
            "Curve requested from direction=%d while current_direction=%d",
            from_direction,
            current_direction_);

        return false;
    }

    if (isAtCenter()) {
        RCLCPP_ERROR(
            node_.get_logger(),
            "Curve requested from center; curves are only allowed boundary-to-boundary");

        return false;
    }

    if (from_direction == to_direction ||
        isUTurn(from_direction, to_direction))
    {
        RCLCPP_ERROR(
            node_.get_logger(),
            "Curve requested for unsupported direction change from=%d to=%d",
            from_direction,
            to_direction);

        return false;
    }

    const int turn_direction =
        turnDirection(
            from_direction,
            to_direction);

    if (turn_direction < 0) {
        return false;
    }

    driveShortCurve(turn_direction);

    if (obstacleDetected()) {
        return false;
    }

    current_direction_ =
        to_direction;

    return true;
}

double SmoothMoves::getDouble(
    const std::string & name) const
{
    return node_.get_parameter(name).as_double();
}

int SmoothMoves::getInt(
    const std::string & name) const
{
    return static_cast<int>(
        node_.get_parameter(name).as_int());
}

void SmoothMoves::sleepSeconds(
    const double seconds) const
{
    rclcpp::sleep_for(
        std::chrono::milliseconds(
            static_cast<int>(
                seconds * 1000.0)));
}

void SmoothMoves::interruptibleSleep(
    const double seconds) const
{
    const auto end =
        std::chrono::steady_clock::now() +
        std::chrono::duration<double>(seconds);

    while (std::chrono::steady_clock::now() < end) {
        if (obstacleDetected()) {
            return;
        }

        rclcpp::sleep_for(
            std::chrono::milliseconds(10));
    }
}

double SmoothMoves::durationFromRatio(
    const double time_speed_ratio,
    const double speed) const
{
    return time_speed_ratio / speed;
}

double SmoothMoves::effectiveWheelRadius() const
{
    return
        getDouble("wheel_radius") -
        getDouble("radius_error_correction");
}

double SmoothMoves::turn180Time() const
{
    const double turn_speed =
        getDouble("turn_speed");

    return (
        getDouble("wheel_base") * M_PI
    ) / (
        (turn_speed * 2.0) * effectiveWheelRadius()
    );
}

double SmoothMoves::computeWallError(
    const SmoothSideWalls & walls) const
{
    const double target =
        getDouble("wall_target_distance");

    if (walls.left_valid && walls.right_valid) {
        return walls.d_left - walls.d_right;
    }

    if (walls.left_valid) {
        return walls.d_left - target;
    }

    if (walls.right_valid) {
        return target - walls.d_right;
    }

    return 0.0;
}

void SmoothMoves::resetCruiseSpeed()
{
    cruise_speed_ =
        getDouble("speed") *
        getDouble("speed_initial_ratio");
}

void SmoothMoves::applySpeedup()
{
    const double max_speed =
        getDouble("speed");

    cruise_speed_ =
        std::min(
            cruise_speed_ *
            getDouble("speedup_factor"),
            max_speed);
}

void SmoothMoves::togglePosition()
{
    if (position_ == SmoothCellPosition::Center) {
        position_ =
            SmoothCellPosition::Boundary;
        return;
    }

    position_ =
        SmoothCellPosition::Center;
}

void SmoothMoves::driveHalfCellSegment()
{
    const double duration =
        getDouble("half_straight_time_speed_ratio") /
        cruise_speed_;

    const double kp_factor =
        getDouble("wall_kp_factor");

    const double max_delta_ratio =
        getDouble("wall_max_delta_ratio");

    const int period_ms =
        getInt("wall_control_period_ms");

    const auto end =
        std::chrono::steady_clock::now() +
        std::chrono::duration<double>(duration);

    set_driving_(true);

    while (std::chrono::steady_clock::now() < end) {
        if (obstacleDetected()) {
            break;
        }

        const SmoothSideWalls walls =
            read_side_walls_();

        const double error =
            computeWallError(walls);

        const double kp =
            kp_factor * cruise_speed_;

        const double max_delta =
            max_delta_ratio * cruise_speed_;

        const double delta =
            std::clamp(
                kp * error,
                -max_delta,
                max_delta);

        drive_(
            cruise_speed_ - delta,
            cruise_speed_ + delta);

        rclcpp::sleep_for(
            std::chrono::milliseconds(period_ms));
    }

    set_driving_(false);
}

void SmoothMoves::driveStraightHalf()
{
    RCLCPP_INFO(
        node_.get_logger(),
        "Straight half: cruise_speed=%f position_before=%s",
        cruise_speed_,
        positionName());

    driveHalfCellSegment();

    if (obstacleDetected()) {
        return;
    }

    applySpeedup();
    togglePosition();

    RCLCPP_INFO(
        node_.get_logger(),
        "Straight half finished: position_after=%s",
        positionName());
}

void SmoothMoves::driveStraightFull()
{
    RCLCPP_INFO(
        node_.get_logger(),
        "Straight full: phase 1 position=%s",
        positionName());

    driveStraightHalf();

    if (obstacleDetected()) {
        return;
    }

    RCLCPP_INFO(
        node_.get_logger(),
        "Straight full: phase 2 position=%s",
        positionName());

    driveStraightHalf();
}

void SmoothMoves::driveShortCurve(
    const int turn_direction)
{
    const double speed =
        getDouble("speed");

    const double wheel_ratio =
        getDouble("short_wheel_ratio");

    const double time_speed_ratio =
        getDouble("short_time_speed_ratio");

    const double duration =
        durationFromRatio(
            time_speed_ratio,
            speed);

    double left_speed =
        speed;

    double right_speed =
        speed;

    if (turn_direction == 1) {
        left_speed =
            speed * wheel_ratio;

        right_speed =
            speed;
    } else if (turn_direction == 0) {
        left_speed =
            speed;

        right_speed =
            speed * wheel_ratio;
    } else {
        RCLCPP_ERROR(
            node_.get_logger(),
            "Invalid turn direction");

        return;
    }

    RCLCPP_INFO(
        node_.get_logger(),
        "Short curve: left=%f right=%f speed=%f wheel_ratio=%f time_speed_ratio=%f duration=%f turn_direction=%d position=%s",
        left_speed,
        right_speed,
        speed,
        wheel_ratio,
        time_speed_ratio,
        duration,
        turn_direction,
        positionName());

    resetCruiseSpeed();
    set_driving_(true);
    drive_(left_speed, right_speed);
    interruptibleSleep(duration);
    set_driving_(false);
}

void SmoothMoves::turnInPlace180(
    const double direction)
{
    const double turn_speed =
        getDouble("turn_speed");

    const double duration =
        turn180Time() *
        getDouble("turn_time_factor");

    RCLCPP_INFO(
        node_.get_logger(),
        "Turn in place 180: left=%f right=%f duration=%f position=%s",
        -direction * turn_speed,
        direction * turn_speed,
        duration,
        positionName());

    resetCruiseSpeed();
    drive_(
        -direction * turn_speed,
        direction * turn_speed);
    sleepSeconds(duration);
}

void SmoothMoves::turnInPlace90(
    const int turn_direction)
{
    const double turn_speed =
        getDouble("turn_speed");

    const double duration =
        (turn180Time() / 2.0) *
        getDouble("turn_time_factor");

    double left_speed =
        0.0;

    double right_speed =
        0.0;

    if (turn_direction == 1) {
        left_speed =
            -turn_speed;

        right_speed =
            turn_speed;
    } else if (turn_direction == 0) {
        left_speed =
            turn_speed;

        right_speed =
            -turn_speed;
    } else {
        RCLCPP_ERROR(
            node_.get_logger(),
            "Invalid turn direction for 90 degree turn");

        return;
    }

    RCLCPP_INFO(
        node_.get_logger(),
        "Turn in place 90: left=%f right=%f duration=%f turn_direction=%d position=%s",
        left_speed,
        right_speed,
        duration,
        turn_direction,
        positionName());

    resetCruiseSpeed();
    drive_(left_speed, right_speed);
    sleepSeconds(duration);
}

void SmoothMoves::finishInCenter()
{
    if (isAtCenter()) {
        return;
    }

    RCLCPP_INFO(
        node_.get_logger(),
        "Finishing with straight half to reach center");

    driveStraightHalf();
}

void SmoothMoves::alignToFirstDirection(
    const int first_direction)
{
    if (first_direction == current_direction_) {
        RCLCPP_INFO(
            node_.get_logger(),
            "Initial alignment: already correct");

        return;
    }

    if (isUTurn(current_direction_, first_direction)) {
        RCLCPP_INFO(
            node_.get_logger(),
            "Initial alignment: 180 degree turn");

        turnInPlace180(1.0);
        current_direction_ =
            first_direction;

        return;
    }

    const int turn_direction =
        turnDirection(
            current_direction_,
            first_direction);

    RCLCPP_INFO(
        node_.get_logger(),
        "Initial alignment: 90 degree turn, turn_direction=%d",
        turn_direction);

    turnInPlace90(turn_direction);
    current_direction_ =
        first_direction;
}

}  // namespace lilac_fundamentals

