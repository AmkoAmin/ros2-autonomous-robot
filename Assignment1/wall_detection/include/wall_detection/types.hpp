#ifndef WALL_DETECTION__TYPES_HPP_
#define WALL_DETECTION__TYPES_HPP_

#include <vector>

namespace wall_detection
{

struct Point2D
{
    double x;
    double y;
};

struct RhoPoint
{
    double rho;
    Point2D point;
};

struct HoughSample
{
    double theta_deg;
    double rho;
};

struct PointHoughRow
{
    Point2D point;
    std::vector<HoughSample> samples;
};

struct PointHoughTable
{
    std::vector<PointHoughRow> rows;
};

struct HoughConfig
{
    double theta_min_deg;
    double theta_max_deg;
    double theta_step_deg;

    double rho_min;
    double rho_max;
    double rho_step;
};

struct Cluster
{
    int theta_index;
    double theta_deg;
    double rho;
    int score;
    std::vector<Point2D> points;
};


struct WallPoint
{
    Point2D point;
    double distance_to_line;
    double projection;
};

struct WallSegment
{
    double theta_deg;
    double rho;
    int score;

    Point2D start_point;
    Point2D end_point;

    std::vector<WallPoint> supporting_points;
};

struct Field
{
    std::vector<Point2D> corners;
    Point2D center;
    std::vector<bool> walls;
};

struct LineEndpoints
{
    Point2D start_point;
    Point2D end_point;
};

}  // namespace wall_detection

#endif  // WALL_DETECTION__TYPES_HPP_
