#ifndef WALL_DETECTION__POINT_HOUGH_TABLE_HPP_
#define WALL_DETECTION__POINT_HOUGH_TABLE_HPP_

#include <vector>

#include "lilac_fundamentals/wall_detection/types.hpp"

namespace wall_detection
{

double degToRad(double deg);

double computeRho(const Point2D & point, double theta_deg);

PointHoughTable buildPointHoughTable(
  const std::vector<Point2D> & points,
  const HoughConfig & config);

}  // namespace wall_detection

#endif  // WALL_DETECTION__POINT_HOUGH_TABLE_HPP_
