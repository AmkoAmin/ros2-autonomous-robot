#ifndef LILAC_FUNDAMENTALS_SMOOTH_MOVES_HPP_
#define LILAC_FUNDAMENTALS_SMOOTH_MOVES_HPP_

#include "rclcpp/rclcpp.hpp"

#include <cstdint>
#include <functional>
#include <string>

namespace lilac_fundamentals
{

enum class SmoothCellPosition : uint8_t
{
    Center = 0,
    Boundary = 1
};

struct SmoothSideWalls
{
    double d_left = 0.0;
    double d_right = 0.0;
    bool left_valid = false;
    bool right_valid = false;
};

class SmoothMoves
{
public:
    using DriveCommand =
        std::function<void(double, double)>;
    using StopCommand =
        std::function<void()>;
    using ReadSideWalls =
        std::function<SmoothSideWalls()>;
    using ObstacleDetected =
        std::function<bool()>;
    using SetDriving =
        std::function<void(bool)>;

    SmoothMoves(
        rclcpp::Node & node,
        DriveCommand drive,
        StopCommand stop,
        ReadSideWalls read_side_walls,
        ObstacleDetected obstacle_detected,
        SetDriving set_driving);

    void reset(
        int initial_direction,
        SmoothCellPosition initial_position = SmoothCellPosition::Center);

    bool isValidDirection(
        int direction) const;

    int currentDirection() const;
    void setCurrentDirection(
        int direction);

    SmoothCellPosition position() const;
    bool isAtCenter() const;
    const char * positionName() const;
    uint8_t positionAsMessageValue() const;

    int turnDirection(
        int from_direction,
        int to_direction) const;

    bool isUTurn(
        int from_direction,
        int to_direction) const;

    bool obstacleDetected() const;

    bool executeTurnTo(
        int target_direction);
    bool executeHalfStraight(
        int direction);
    bool executeFullStraight(
        int direction);
    bool executeCurve(
        int from_direction,
        int to_direction);

    void resetCruiseSpeed();
    void driveStraightHalf();
    void driveStraightFull();
    void driveShortCurve(
        int turn_direction);
    void turnInPlace90(
        int turn_direction);
    void turnInPlace180(
        double direction);
    void finishInCenter();
    void alignToFirstDirection(
        int first_direction);

private:
    double getDouble(
        const std::string & name) const;
    int getInt(
        const std::string & name) const;

    void sleepSeconds(
        double seconds) const;
    void interruptibleSleep(
        double seconds) const;

    double durationFromRatio(
        double time_speed_ratio,
        double speed) const;
    double effectiveWheelRadius() const;
    double turn180Time() const;

    double computeWallError(
        const SmoothSideWalls & walls) const;
    void applySpeedup();
    void togglePosition();
    void driveHalfCellSegment();

    rclcpp::Node & node_;
    DriveCommand drive_;
    StopCommand stop_;
    ReadSideWalls read_side_walls_;
    ObstacleDetected obstacle_detected_;
    SetDriving set_driving_;

    SmoothCellPosition position_ = SmoothCellPosition::Center;
    int current_direction_ = 1;
    double cruise_speed_ = 0.0;
};

}  // namespace lilac_fundamentals

#endif  // LILAC_FUNDAMENTALS_SMOOTH_MOVES_HPP_

