#include "lilac_fundamentals/wall_detection/node_detection.hpp"
#include <cmath>
#include <vector>
#include <iostream>

namespace wall_detection
{
	FieldDetectionConfig createDefaultFieldDetectionConfig()
	{
		FieldDetectionConfig config;

		config.theta_min_deg = -90.0;
		config.theta_max_deg = 90.0;
		config.theta_step_deg = 1.0;

		config.rho_threshold = 0.004;
		config.min_score = 70.0;

		config.max_results = 4;
		config.selection_min_score = 70.0;
		config.min_theta_deg_distance = 50.0;
		config.min_rho_distance = 0.5;

		config.min_wall_length = 0.8;
		config.parallel_angle_threshold_deg = 20.0;
		
		config.grid_wall_distance = 0.8;
		config.enable_grid_correction = false;

			return config;
		}

	FieldDetectionResult detectFieldFromPoints(
		const std::vector<Point2D> & points)
	{
		const FieldDetectionConfig config =
			createDefaultFieldDetectionConfig();

		return detectFieldFromPoints(
			points,
			config);
	}

	FieldDetectionResult detectFieldFromPoints(
		const std::vector<Point2D> & points,
		const FieldDetectionConfig & config)
	{
		FieldDetectionResult result;
		result.success = false;
		result.message = "No points received";

		if (points.empty()) {
			return result;
		}

		HoughConfig hough_config;
		hough_config.theta_min_deg = config.theta_min_deg;
		hough_config.theta_max_deg = config.theta_max_deg;
		hough_config.theta_step_deg = config.theta_step_deg;

		const PointHoughTable table =
			buildPointHoughTable(
				points,
				hough_config);

		result.best_clusters =
			findBestClusters(
				table,
				config.rho_threshold,
				config.min_score);

		result.selected_clusters =
			selectTopClusters(
				result.best_clusters,
				config.max_results,
				config.selection_min_score,
				config.min_theta_deg_distance,
				config.min_rho_distance);
				
				
		if (false) {
		    result.selected_clusters = makeGrid(
			result.selected_clusters,
			config.grid_wall_distance,
			config.min_theta_deg_distance);
		}
				


		result.field =
			extractField(
				result.selected_clusters,
				config.min_wall_length,
				config.parallel_angle_threshold_deg);

		result.success = true;
		result.message =
			"Detected " +
			std::to_string(result.selected_clusters.size()) +
			" clusters";

		return result;
	}
}
