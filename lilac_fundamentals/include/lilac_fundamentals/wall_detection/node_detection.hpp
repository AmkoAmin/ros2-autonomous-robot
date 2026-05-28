#ifndef WALL_DETECTION_NODE_DETECTION_HPP
#define WALL_DETECTION_NODE_DETECTION_HPP

#include <string>
#include <vector>

// Local test package includes.
// For robot workspace with lilac_fundamentals, switch these includes back:
//
// #include "lilac_fundamentals/wall_detection/clusterings.hpp"
// #include "lilac_fundamentals/wall_detection/types.hpp"
// #include "lilac_fundamentals/wall_detection/point_hough_table.hpp"
// #include "lilac_fundamentals/wall_detection/wall_extraction.hpp"

#include "lilac_fundamentals/wall_detection/clusterings.hpp"
#include "lilac_fundamentals/wall_detection/types.hpp"
#include "lilac_fundamentals/wall_detection/point_hough_table.hpp"
#include "lilac_fundamentals/wall_detection/wall_extraction.hpp"

namespace wall_detection
{
	struct FieldDetectionConfig
	{
		double theta_min_deg;
		double theta_max_deg;
		double theta_step_deg;

		double rho_threshold;
		int min_score;

		int max_results;
		int selection_min_score;
		double min_theta_deg_distance;
		double min_rho_distance;

		double min_wall_length;
		double parallel_angle_threshold_deg;
		
		bool enable_grid_correction;
		double grid_wall_distance;
	};

	struct FieldDetectionResult
	{
		bool success;
		std::string message;

		Field field;
		std::vector<Cluster> best_clusters;
		std::vector<Cluster> selected_clusters;
	};

	FieldDetectionConfig createDefaultFieldDetectionConfig();

	FieldDetectionResult detectFieldFromPoints(
		const std::vector<Point2D> & points);

	FieldDetectionResult detectFieldFromPoints(
		const std::vector<Point2D> & points,
		const FieldDetectionConfig & config);
}

#endif
