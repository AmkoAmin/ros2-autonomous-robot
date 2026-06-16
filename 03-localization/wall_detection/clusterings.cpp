#include "lilac_fundamentals/wall_detection/clusterings.hpp"

#include <algorithm>
#include <cmath>

namespace wall_detection
{

//Internal Function
//Internal Function
namespace
{

const double PI = 3.14159265358979323846;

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

bool compareClusterRho(
    const Cluster & left,
    const Cluster & right)
{
    return left.rho < right.rho;
}

double degToRad(
    double degree)
{
    return degree * PI / 180.0;
}

double normalizeThetaDeg(
    double theta_deg)
{
    while (theta_deg < -90.0) {
        theta_deg += 180.0;
    }

    while (theta_deg >= 90.0) {
        theta_deg -= 180.0;
    }

    return theta_deg;
}

double angleDistanceDeg(
    double left_deg,
    double right_deg)
{
    const double left =
        normalizeThetaDeg(left_deg);

    const double right =
        normalizeThetaDeg(right_deg);

    double distance =
        std::fabs(left - right);

    if (distance > 90.0) {
        distance = 180.0 - distance;
    }

    return distance;
}

int findBestScoreIndex(
    const std::vector<Cluster> & clusters)
{
    int best_index = 0;

    std::size_t i;
    for (i = 1; i < clusters.size(); ++i) {
        if (clusters[i].score > clusters[best_index].score) {
            best_index = static_cast<int>(i);
        }
    }

    return best_index;
}

Point2D projectPointToLine(
    const Point2D & point,
    double theta_deg,
    double rho)
{
    const double theta =
        degToRad(theta_deg);

    const double normal_x =
        std::cos(theta);

    const double normal_y =
        std::sin(theta);

    const double distance =
        point.x * normal_x +
        point.y * normal_y -
        rho;

    Point2D projected_point;
    projected_point.x = point.x - distance * normal_x;
    projected_point.y = point.y - distance * normal_y;

    return projected_point;
}

void projectClusterPoints(
    Cluster & cluster)
{
    std::size_t i;
    for (i = 0; i < cluster.points.size(); ++i) {
        cluster.points[i] = projectPointToLine(
            cluster.points[i],
            cluster.theta_deg,
            cluster.rho);
    }
}

double computeClusterRhoFromPoints(
    const Cluster & cluster)
{
    if (cluster.points.empty()) {
        return cluster.rho;
    }

    const double theta =
        degToRad(cluster.theta_deg);

    const double normal_x =
        std::cos(theta);

    const double normal_y =
        std::sin(theta);

    double rho_sum = 0.0;

    std::size_t i;
    for (i = 0; i < cluster.points.size(); ++i) {
        rho_sum +=
            cluster.points[i].x * normal_x +
            cluster.points[i].y * normal_y;
    }

    return rho_sum / static_cast<double>(cluster.points.size());
}

void updateClusterRhoFromPoints(
    Cluster & cluster)
{
    cluster.rho =
        computeClusterRhoFromPoints(cluster);
}

int findBestGroupScoreIndex(
    const std::vector<Cluster> & group)
{
    int best_index = 0;

    std::size_t i;
    for (i = 1; i < group.size(); ++i) {
        if (group[i].score > group[best_index].score) {
            best_index = static_cast<int>(i);
        }
    }

    return best_index;
}

void snapPairRhoToDistanceKeepBest(
    std::vector<Cluster> & group,
    double wall_distance)
{
    if (group.size() != 2) {
        return;
    }

    const int reference_index =
        findBestGroupScoreIndex(group);

    const int other_index =
        1 - reference_index;

    const double reference_rho =
        group[reference_index].rho;

    const double other_rho =
        group[other_index].rho;

    const double positive_rho =
        reference_rho + wall_distance;

    const double negative_rho =
        reference_rho - wall_distance;

    if (std::fabs(other_rho - positive_rho) <
        std::fabs(other_rho - negative_rho)) {
        group[other_index].rho = positive_rho;
    } else {
        group[other_index].rho = negative_rho;
    }
}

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
	    std::vector<Cluster> selected_clusters;
	    std::vector<Cluster> candidates;

	    std::size_t i;
	    for (i = 0; i < best_clusters.size(); ++i) {
		if (best_clusters[i].score >= min_score) {
		    candidates.push_back(best_clusters[i]);
		}
	    }

	    std::sort(
		candidates.begin(),
		candidates.end(),
		compareClustersByScore);

	    if (candidates.empty()) {
		return selected_clusters;
	    }

	    std::vector<Cluster> parallel_group;
	    std::vector<Cluster> orthogonal_group;

	    const double reference_theta =
		candidates[0].theta_deg;

	    parallel_group.push_back(candidates[0]);
	    selected_clusters.push_back(candidates[0]);

	    std::size_t candidate_index;
	    for (candidate_index = 1; candidate_index < candidates.size(); ++candidate_index) {
		const Cluster & candidate =
		    candidates[candidate_index];

		double candidate_theta =
		    candidate.theta_deg;

		double normalized_reference_theta =
		    reference_theta;

		while (candidate_theta < 0.0) {
		    candidate_theta += 180.0;
		}

		while (candidate_theta >= 180.0) {
		    candidate_theta -= 180.0;
		}

		while (normalized_reference_theta < 0.0) {
		    normalized_reference_theta += 180.0;
		}

		while (normalized_reference_theta >= 180.0) {
		    normalized_reference_theta -= 180.0;
		}

		double theta_distance =
		    std::fabs(candidate_theta - normalized_reference_theta);

		if (theta_distance > 90.0) {
		    theta_distance = 180.0 - theta_distance;
		}

		const bool is_parallel =
		    theta_distance <= min_theta_deg_distance;

		const bool is_orthogonal =
		    theta_distance >= 90.0 - min_theta_deg_distance;

		if (is_parallel) {
		    if (parallel_group.size() >= 2) {
		        continue;
		    }

		    bool rho_too_close = false;

		    std::size_t selected_index;
		    for (selected_index = 0; selected_index < parallel_group.size(); ++selected_index) {
		        const double rho_distance =
		            std::fabs(candidate.rho - parallel_group[selected_index].rho);

		        if (rho_distance < min_rho_distance) {
		            rho_too_close = true;
		            break;
		        }
		    }

		    if (rho_too_close) {
		        continue;
		    }

		    parallel_group.push_back(candidate);
		    selected_clusters.push_back(candidate);

		} else if (is_orthogonal) {
		    if (orthogonal_group.size() >= 2) {
		        continue;
		    }

		    bool rho_too_close = false;

		    std::size_t selected_index;
		    for (selected_index = 0; selected_index < orthogonal_group.size(); ++selected_index) {
		        const double rho_distance =
		            std::fabs(candidate.rho - orthogonal_group[selected_index].rho);

		        if (rho_distance < min_rho_distance) {
		            rho_too_close = true;
		            break;
		        }
		    }

		    if (rho_too_close) {
		        continue;
		    }

		    orthogonal_group.push_back(candidate);
		    selected_clusters.push_back(candidate);
		}

		if (static_cast<int>(selected_clusters.size()) >= max_results) {
		    break;
		}
	    }

	    return selected_clusters;
	}
	
	
	
	std::vector<Cluster> makeGrid(
    const std::vector<Cluster> & selected_clusters,
    double wall_distance,
    double orthogonal_threshold_deg)
{
    std::vector<Cluster> corrected_clusters;

    if (selected_clusters.empty()) {
        return corrected_clusters;
    }

    const int reference_index = findBestScoreIndex(selected_clusters);
    const double reference_theta =
        normalizeThetaDeg(selected_clusters[reference_index].theta_deg);

    const double orthogonal_theta =
        normalizeThetaDeg(reference_theta + 90.0);

    std::vector<Cluster> parallel_group;
    std::vector<Cluster> orthogonal_group;

    std::size_t i;
    for (i = 0; i < selected_clusters.size(); ++i) {
        Cluster cluster = selected_clusters[i];

        const double distance_to_reference =
            angleDistanceDeg(cluster.theta_deg, reference_theta);

        const double distance_to_orthogonal =
            angleDistanceDeg(cluster.theta_deg, orthogonal_theta);

        if (distance_to_reference <= distance_to_orthogonal) {
            cluster.theta_deg = reference_theta;
            parallel_group.push_back(cluster);
        } else if (distance_to_orthogonal <= orthogonal_threshold_deg) {
            cluster.theta_deg = orthogonal_theta;
            orthogonal_group.push_back(cluster);
        }
    }

    for (i = 0; i < parallel_group.size(); ++i) {
    updateClusterRhoFromPoints(parallel_group[i]);
}

for (i = 0; i < orthogonal_group.size(); ++i) {
    updateClusterRhoFromPoints(orthogonal_group[i]);
}

snapPairRhoToDistanceKeepBest(
    parallel_group,
    wall_distance);

snapPairRhoToDistanceKeepBest(
    orthogonal_group,
    wall_distance);

    for (i = 0; i < parallel_group.size(); ++i) {
        projectClusterPoints(parallel_group[i]);
        corrected_clusters.push_back(parallel_group[i]);
    }

    for (i = 0; i < orthogonal_group.size(); ++i) {
        projectClusterPoints(orthogonal_group[i]);
        corrected_clusters.push_back(orthogonal_group[i]);
    }

    return corrected_clusters;
}

}  // namespace wall_detection
