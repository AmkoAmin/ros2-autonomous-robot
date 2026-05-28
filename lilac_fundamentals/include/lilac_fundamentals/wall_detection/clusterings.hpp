#ifndef WALL_DETECTION__CLUSTERINGS_HPP_
#define WALL_DETECTION__CLUSTERINGS_HPP_

#include <vector>

#include "lilac_fundamentals/wall_detection/types.hpp"

namespace wall_detection
{

std::vector<RhoPoint> collectRhoPointsForTheta(
    const PointHoughTable & table,
    int theta_index);

std::vector<Cluster> buildClusters(
    const std::vector<RhoPoint> & rho_points,
    double rho_threshold);

std::vector<Cluster> findClustersForTheta(
    const PointHoughTable & table,
    int theta_index,
    double rho_threshold,
    int min_score);

std::vector<Cluster> findBestClusters(
    const PointHoughTable & table,
    double rho_threshold,
    int min_score);

std::vector<Cluster> selectTopClusters(
    const std::vector<Cluster> & clusters,
    int max_results,
    int min_score,
    double min_theta_deg_distance,
    double min_rho_distance);
    
std::vector<Cluster> makeGrid(
    const std::vector<Cluster> & selected_clusters,
    double wall_distance,
    double orthogonal_threshold_deg);

}  // namespace wall_detection

#endif  // WALL_DETECTION__CLUSTERINGS_HPP_
