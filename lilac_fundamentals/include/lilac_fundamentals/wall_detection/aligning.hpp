#ifndef WALL_DETECTION_ALIGNING_HPP
#define WALL_DETECTION_ALIGNING_HPP

#include <vector>

#include "lilac_fundamentals/wall_detection/wall_extraction.hpp"

namespace wall_detection
{

struct Grid
{
	Point2D origin;
	Point2D main_direction;
	Point2D normal_direction;
	double spacing;
	std::vector<Point2D> points;
};

Grid extractGrid(
	const std::vector<Cluster> & clusters,
	double wall_length,
	double parallel_angle_threshold_deg,
	int grid_radius);

}

#endif
