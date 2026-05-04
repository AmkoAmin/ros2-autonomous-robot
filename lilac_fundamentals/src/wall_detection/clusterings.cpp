#include "lilac_fundamentals/wall_detection/clusterings.hpp"

#include <algorithm>
#include <cmath>

namespace wall_detection
{

//Internal Function
namespace
{

	bool compareClustersByScore(
	    	const Cluster & left,
	    	const Cluster & right)
	{
		if (left.score != right.score) {
		return left.score > right.score;
	    	}

	    	return left.theta_index < right.theta_index;
		}
	
		bool compareRhoPoints(
	    	const RhoPoint & left,
	    	const RhoPoint & right)
		{
	    	return left.rho < right.rho;
		}

	} 
	
	bool isAxisAlignedCluster(
		    const Cluster & cluster,
		    double angle_threshold_deg)
		{
		    const double theta =
			cluster.theta_deg;

		    const bool near_vertical =
			std::fabs(theta) <= angle_threshold_deg;

		    const bool near_horizontal =
			std::fabs(std::fabs(theta) - 90.0) <= angle_threshold_deg;

		    return near_vertical || near_horizontal;
		}

	//gets every point for a single rho in the table
	std::vector<RhoPoint> collectRhoPointsForTheta(
    		const PointHoughTable & table,
    		int theta_index)
		{
    			std::vector<RhoPoint> rho_points;

			std::size_t row_index;
			for (row_index = 0; row_index < table.rows.size(); ++row_index) {
				RhoPoint rho_point;
				rho_point.rho = table.rows[row_index].samples[theta_index].rho;
				rho_point.point = table.rows[row_index].point;
				rho_points.push_back(rho_point);
			}

    			return rho_points;
		}
	//creates clusters for a single theta
	std::vector<Cluster> buildClusters(
	    	const std::vector<RhoPoint> & rho_points,
	    	double rho_threshold)
	{
	    	std::vector<Cluster> clusters;

	    	if (rho_points.empty()) {
			return clusters;
	    	}

		// Sort rho samples of a theta so nearby rho values can be grouped into clusters.
	    	std::vector<RhoPoint> sorted_rho_points = rho_points;
	    	std::sort(
			sorted_rho_points.begin(),
			sorted_rho_points.end(),
			compareRhoPoints);

		//starts cluster with first value
		double current_sum = sorted_rho_points[0].rho;
		int current_count = 1;
		double current_reference = sorted_rho_points[0].rho;

    		std::vector<Point2D> current_points;
    		current_points.push_back(sorted_rho_points[0].point);

		// Walk through the sorted rho values, add nearby samples to the current cluster
	    	std::size_t i;
	    	for (i = 1; i < sorted_rho_points.size(); ++i) {
			const double rho = sorted_rho_points[i].rho;

			//add sample to cluster
			if (std::fabs(rho - current_reference) <= rho_threshold) {
		    		current_sum += rho;
		    		current_count += 1;
		    		current_reference = current_sum / static_cast<double>(current_count);
		    		current_points.push_back(sorted_rho_points[i].point);
		    	//and start a new cluster when the rho gap becomes too large.
			} else {
		    		Cluster cluster;
		    		cluster.rho = current_sum / static_cast<double>(current_count);
		    		cluster.score = current_count;
		    		cluster.points = current_points;
		    		clusters.push_back(cluster);

		    		current_sum = rho;
		    		current_count = 1;
		    		current_reference = rho;

		    		current_points.clear();
		    		current_points.push_back(sorted_rho_points[i].point);
			}
	    	}

    		Cluster cluster;
    		cluster.rho = current_sum / static_cast<double>(current_count);
    		cluster.score = current_count;
    		cluster.points = current_points;
    		clusters.push_back(cluster);

    		return clusters;
	}
	//find all clusters for a single theta which fullfill the min score
	std::vector<Cluster> findClustersForTheta(
	    	const PointHoughTable & table,
	    	int theta_index,
	    	double rho_threshold,
	    	int min_score)
	{
	    	std::vector<Cluster> result;

		const std::vector<RhoPoint> rho_points =
		    collectRhoPointsForTheta(table, theta_index);
		
		//creates cluster for the theta
		const std::vector<Cluster> clusters =
		    buildClusters(rho_points, rho_threshold);
		
		//a cluster has an index,(theta), degree(in a 1 degree step for cluster it is the same as index but for future speedup with coarse and fine searching it could be important, a rho(distance to our robot(0,0)), a score, and our points of the cluster
	    	std::size_t i;
	    	for (i = 0; i < clusters.size(); ++i) {
			if (clusters[i].score < min_score) {
		    		continue;
			}

			Cluster cluster;
			cluster.theta_index = theta_index;
			cluster.theta_deg = table.rows[0].samples[theta_index].theta_deg;
			cluster.rho = clusters[i].rho;
			cluster.score = clusters[i].score;
			cluster.points = clusters[i].points;

			result.push_back(cluster);
	    	}

	    	return result;
	}

	//find best clusters just merges the cluster of every theta so we can use select top clusters for a smaller array of clusters
	std::vector<Cluster> findBestClusters(
	    	const PointHoughTable & table,
	    	double rho_threshold,
	    	int min_score)
	{
	    	std::vector<Cluster> best_clusters;

	    	if (table.rows.empty()) {
			return best_clusters;
	    	}

	    	const int sample_count = static_cast<int>(table.rows[0].samples.size());

	    	int theta_index;
	    	for (theta_index = 0; theta_index < sample_count; ++theta_index) {
			const std::vector<Cluster> theta_clusters =
		    		findClustersForTheta(
		        	table,
		        	theta_index,
		        	rho_threshold,
		        	min_score);

			std::size_t i;
			for (i = 0; i < theta_clusters.size(); ++i) {
		    		best_clusters.push_back(theta_clusters[i]);
			}
	    	}

	    	return best_clusters;
	}

	//select top clusters chooses now the clusters for our wall we want: a max result of clusters in our rectangle assignment probably 4 , a cluster needs a score to be a wall (min score) if we choose a cluster we dont want to select clusters which are close in position and degre, so we just want clusters with same theta but different row or with same rho and different theta 
	std::vector<Cluster> selectTopClusters(
    const std::vector<Cluster> & best_clusters,
    int max_results,
    int min_score,
    double min_theta_deg_distance,
    double min_rho_distance)
{
    std::vector<Cluster> filtered_clusters;
    std::vector<Cluster> candidates;

    std::size_t i;
    for (i = 0; i < best_clusters.size(); ++i) {
        if (best_clusters[i].score < min_score) {
            continue;
        }

        if (!isAxisAlignedCluster(best_clusters[i], 10.0)) {
            continue;
        }

        candidates.push_back(best_clusters[i]);
    }

    std::sort(
        candidates.begin(),
        candidates.end(),
        compareClustersByScore);

    std::size_t candidate_index;
    for (candidate_index = 0; candidate_index < candidates.size(); ++candidate_index) {
        const Cluster & candidate = candidates[candidate_index];

        bool too_close = false;

        std::size_t selected_index;
        for (selected_index = 0; selected_index < filtered_clusters.size(); ++selected_index) {
            const double theta_distance =
                std::fabs(candidate.theta_deg - filtered_clusters[selected_index].theta_deg);

            const double rho_distance =
                std::fabs(candidate.rho - filtered_clusters[selected_index].rho);

            const double wrapped_rho_distance =
                std::fabs(candidate.rho + filtered_clusters[selected_index].rho);

            const bool normal_duplicate =
                theta_distance <= min_theta_deg_distance &&
                rho_distance <= min_rho_distance;

            const bool wrapped_duplicate =
                theta_distance >= 180.0 - min_theta_deg_distance &&
                wrapped_rho_distance <= min_rho_distance;

            if (normal_duplicate || wrapped_duplicate) {
                too_close = true;
                break;
            }
        }

        if (too_close) {
            continue;
        }

        filtered_clusters.push_back(candidate);

        if (static_cast<int>(filtered_clusters.size()) >= max_results) {
            break;
        }
    }

    return filtered_clusters;
}

}  // namespace wall_detection
