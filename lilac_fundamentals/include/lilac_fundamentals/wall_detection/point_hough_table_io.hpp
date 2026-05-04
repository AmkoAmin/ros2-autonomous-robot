#ifndef WALL_DETECTION__POINT_HOUGH_TABLE_IO_HPP_
#define WALL_DETECTION__POINT_HOUGH_TABLE_IO_HPP_

#include <string>

#include "lilac_fundamentals/wall_detection/types.hpp"

namespace wall_detection
{

bool writePointHoughTableToCsv(
  const PointHoughTable & table,
  const std::string & file_path);

}  // namespace wall_detection

#endif  // WALL_DETECTION__POINT_HOUGH_TABLE_IO_HPP_
