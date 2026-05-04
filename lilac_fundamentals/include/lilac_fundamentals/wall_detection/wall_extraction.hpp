#ifndef WALL_DETECTION__WALL_EXTRACTION_HPP_
#define WALL_DETECTION__WALL_EXTRACTION_HPP_

#include <vector>

#include "lilac_fundamentals/wall_detection/types.hpp"

namespace wall_detection
{

Field createEmptyField();

LineEndpoints findLineEndpoints(
    const Cluster & cluster);

Point2D computeCenterFromCorners(
    const std::vector<Point2D> & corners);
    
bool areWallsParallel(
    const Cluster & first,
    const Cluster & second,
    double parallel_angle_threshold_deg);

Point2D computeLineIntersection(
    const Cluster & first,
    const Cluster & second);
    
    
double squaredDistance(
    const Point2D & first,
    const Point2D & second);

Point2D selectFartherEndpoint(
    const LineEndpoints & endpoints,
    const Point2D & reference_point);

void sortCornersIntoField(
    Field & field,
    const std::vector<Point2D> & raw_corners);

Field extractFieldFromFourWalls(
    const std::vector<Cluster> & clusters);

Field extractFieldFromThreeWalls(
    const std::vector<Cluster> & clusters,
    double parallel_angle_threshold_deg);

Field extractFieldFromTwoIntersectingWalls(
    const std::vector<Cluster> & clusters,
    double min_wall_length,
    double parallel_angle_threshold_deg);
    
Field extractFieldFromTwoParallelWalls(
    const std::vector<Cluster> & clusters,
    double min_wall_length,
    double parallel_angle_threshold_deg);

Field extractFieldFromOneWall(
    const std::vector<Cluster> & clusters,
    double min_wall_length,
    double parallel_angle_threshold_deg);

Field extractField(
    const std::vector<Cluster> & clusters,
    double min_wall_length,
    double parallel_angle_threshold_deg);

}  // namespace wall_detection

#endif  // WALL_DETECTION__WALL_EXTRACTION_HPP_
