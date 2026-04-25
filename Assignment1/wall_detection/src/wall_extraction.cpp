#include "wall_detection/wall_extraction.hpp"

#include <cmath>
#include "rclcpp/rclcpp.hpp"

namespace wall_detection
{

	namespace
	{

		constexpr double PI = 3.14159265358979323846;

	}

	// Field extraction:
	// We reconstruct the field depending on how many wall clusters were detected.
	// The algorithm handles different cases separately:
	// 4 walls, 3 walls, 2 intersecting walls, 2 parallel walls, and 1 wall.
	// Each case creates four corners, sorts them into the field order,
	// and marks only the actually measured walls as true.
	Field createEmptyField()
	{
		    Field field{};
		    field.corners.resize(4);
		    field.walls.resize(4, false);
		    field.center.x = 0.0;
		    field.center.y = 0.0;
		    return field;
	}
	
	//for the single line and the both double line cases we need to find the endpoint of our walls to construct our field
	LineEndpoints findLineEndpoints(
	    	const Cluster & cluster)
	{
		// Convert the Hough angle to radians.
		const double theta_rad = cluster.theta_deg * PI / 180.0;

		// Normal vector of the detected line.
		const double nx = std::cos(theta_rad);
		const double ny = std::sin(theta_rad);

		// Direction vector along the detected line.
		const double tx = -std::sin(theta_rad);
		const double ty = std::cos(theta_rad);

		// Closest point on the line to the origin.
		const double p0x = cluster.rho * nx;
		const double p0y = cluster.rho * ny;

		double min_projection = 0.0;
		double max_projection = 0.0;
		bool first_point = true;
		
		// Project all cluster points onto the line direction.
    		// The smallest and largest projection define the segment endpoints.
		for (std::size_t i = 0; i < cluster.points.size(); ++i) {
			const double dx = cluster.points[i].x - p0x;
			const double dy = cluster.points[i].y - p0y;
			const double projection = dx * tx + dy * ty;

			if (first_point) {
				    min_projection = projection;
				    max_projection = projection;
				    first_point = false;
			} else {
				    if (projection < min_projection) {
						min_projection = projection;
				    }

				    if (projection > max_projection) {
						max_projection = projection;
				    }
			}
		}

		LineEndpoints endpoints;

		endpoints.start_point.x = p0x + min_projection * tx;
		endpoints.start_point.y = p0y + min_projection * ty;

		// Convert the minimum and maximum projections back to 2D points.
		endpoints.end_point.x = p0x + max_projection * tx;
		endpoints.end_point.y = p0y + max_projection * ty;

		return endpoints;
		}

	Point2D computeCenterFromCorners(
		const std::vector<Point2D> & corners)
	{
		Point2D center{};
		center.x = 0.0;
		center.y = 0.0;

		for (std::size_t i = 0; i < corners.size(); ++i) {
			center.x += corners[i].x;
			center.y += corners[i].y;
		}

		center.x /= static_cast<double>(corners.size());
		center.y /= static_cast<double>(corners.size());

		return center;
		}

	double squaredDistance(
		const Point2D & first,
		const Point2D & second)
	{
		// Compute squared Euclidean distance.
		// This avoids an unnecessary square root when only comparisons are needed.
		const double dx = first.x - second.x;
		const double dy = first.y - second.y;

		return dx * dx + dy * dy;
	}
	


	Point2D selectFartherEndpoint(
		const LineEndpoints & endpoints,
		const Point2D & reference_point)
	{
		// Pick the endpoint that is farther away from the given reference point.
		// In our extraction logic, the reference point is usually an intersection,
		// so this returns the free outer endpoint of a wall segment.
		if (squaredDistance(endpoints.start_point, reference_point) >
		squaredDistance(endpoints.end_point, reference_point))
		{
			return endpoints.start_point;
		}

		return endpoints.end_point;
	}

	void sortCornersIntoField(
		Field & field,
		const std::vector<Point2D> & raw_corners)
	{
		// Compute the field center from the four raw corner candidates.
		const Point2D center = computeCenterFromCorners(raw_corners);

		// Sort the corners into a fixed order:
		// corners[0] = bottom-left
		// corners[1] = bottom-right
		// corners[2] = top-right
		// corners[3] = top-left
		for (std::size_t i = 0; i < raw_corners.size(); ++i) {
			if (raw_corners[i].x <= center.x && raw_corners[i].y <= center.y) {
			    	field.corners[0] = raw_corners[i];
			} else if (raw_corners[i].x > center.x && raw_corners[i].y <= center.y) {
			    	field.corners[1] = raw_corners[i];
			} else if (raw_corners[i].x > center.x && raw_corners[i].y > center.y) {
			    	field.corners[2] = raw_corners[i];
			} else {
			    	field.corners[3] = raw_corners[i];
			}
		}

		// Store the center directly in the field as well.
		field.center = center;
	}


	//this needs now our paramter for what is parrallel also we need to wrap around 180 degree because -90 = 90 degree wall with same rho
	bool areWallsParallel(
		const Cluster & first,
		const Cluster & second,
		double parallel_angle_threshold_deg)
	{
		const double theta_distance = std::fabs(first.theta_deg - second.theta_deg);
		const double wrapped_theta_distance = std::min(theta_distance, 180.0 - theta_distance);

		return wrapped_theta_distance <= parallel_angle_threshold_deg;
	}

	Point2D computeLineIntersection(
		const Cluster & first,
		const Cluster & second)
	{
		const double theta1_rad = first.theta_deg * PI / 180.0;
		const double theta2_rad = second.theta_deg * PI / 180.0;

		const double a1 = std::cos(theta1_rad);
		const double b1 = std::sin(theta1_rad);
		const double a2 = std::cos(theta2_rad);
		const double b2 = std::sin(theta2_rad);

		const double det = a1 * b2 - a2 * b1;

		// This function assumes that the two walls are not parallel.
		Point2D intersection;
		intersection.x = (first.rho * b2 - second.rho * b1) / det;
		intersection.y = (a1 * second.rho - a2 * first.rho) / det;

		return intersection;
	}


	//4 walls case we use the logic that all we can construct our 4 corners just by the intersection of the walls our easiest case
	Field extractFieldFromFourWalls(
		const std::vector<Cluster> & clusters,
		double parallel_angle_threshold_deg)
	{
		Field field = createEmptyField();

		// We know there are four walls.
		// Two of them must be parallel to the first wall.
		int parallel_index = 1;
		for (int i = 1; i < 4; ++i) {
			if (areWallsParallel(
				clusters[0],
				clusters[i],
				parallel_angle_threshold_deg))
			{
				parallel_index = i;
				break;
			}
		}

		// Split the four walls into two parallel groups.
		std::vector<Cluster> group_a(2);
		std::vector<Cluster> group_b(2);

		group_a[0] = clusters[0];
		group_a[1] = clusters[parallel_index];

		int group_b_index = 0;
		for (int i = 1; i < 4; ++i) {
			if (i == parallel_index) {
				continue;
			}

			group_b[group_b_index] = clusters[i];
			group_b_index += 1;
		}

		// Every wall from group A intersects every wall from group B.
		// These four intersections are the four field corners.
		std::vector<Point2D> raw_corners(4);
		raw_corners[0] = computeLineIntersection(group_a[0], group_b[0]);
		raw_corners[1] = computeLineIntersection(group_a[0], group_b[1]);
		raw_corners[2] = computeLineIntersection(group_a[1], group_b[0]);
		raw_corners[3] = computeLineIntersection(group_a[1], group_b[1]);

		sortCornersIntoField(field, raw_corners);

		// In the four-wall case, every edge of the field is present.
		field.walls[0] = true;
		field.walls[1] = true;
		field.walls[2] = true;
		field.walls[3] = true;

		return field;
	}

	// In the three-wall case, two walls are parallel and one wall intersects both. The two intersections give two real corners, 
	//The missing side is reconstructed by using the distance between the intersections as field depth and the parallel walls as direction references.
	Field extractFieldFromThreeWalls(
		const std::vector<Cluster> & clusters,
		double parallel_angle_threshold_deg)
	{
		Field field = createEmptyField();

		//other than with 4 walls we need to remeber which corner is which to fill the boolean of the walls later on wall is false
		struct CornerCandidate
		{
			Point2D point;
			bool measured;
		};
		//1.: // Find the two parallel walls and the single intersecting wall.
		int first_parallel_index = 0;
		int second_parallel_index = 1;
		int single_index = 2;

		if (areWallsParallel(clusters[0], clusters[1], parallel_angle_threshold_deg)) {
			first_parallel_index = 0;
			second_parallel_index = 1;
			single_index = 2;
		} else if (areWallsParallel(clusters[0], clusters[2], parallel_angle_threshold_deg)) {
			first_parallel_index = 0;
			second_parallel_index = 2;
			single_index = 1;
		} else {
			first_parallel_index = 1;
			second_parallel_index = 2;
			single_index = 0;
		}

		std::vector<Cluster> parallel_walls(2);
		parallel_walls[0] = clusters[first_parallel_index];
		parallel_walls[1] = clusters[second_parallel_index];

		Cluster single_wall = clusters[single_index];

		// The single wall intersects both parallel walls and gives two real corners.
		const Point2D first_corner =
		computeLineIntersection(parallel_walls[0], single_wall);
		const Point2D second_corner =
		computeLineIntersection(parallel_walls[1], single_wall);

		// Use the distance between the two intersections as reconstruction depth.
		const double depth_dx = second_corner.x - first_corner.x;
		const double depth_dy = second_corner.y - first_corner.y;
		const double depth = std::sqrt(depth_dx * depth_dx + depth_dy * depth_dy);

		// Use the endpoints of the parallel walls only to determine the outward direction.
		const LineEndpoints first_parallel_endpoints =
		findLineEndpoints(parallel_walls[0]);
		const LineEndpoints second_parallel_endpoints =
		findLineEndpoints(parallel_walls[1]);

		Point2D first_direction =
		selectFartherEndpoint(first_parallel_endpoints, first_corner);
		Point2D second_direction =
		selectFartherEndpoint(second_parallel_endpoints, second_corner);

		first_direction.x -= first_corner.x;
		first_direction.y -= first_corner.y;

		second_direction.x -= second_corner.x;
		second_direction.y -= second_corner.y;

		const double first_length =
		std::sqrt(first_direction.x * first_direction.x + first_direction.y * first_direction.y);
		const double second_length =
		std::sqrt(second_direction.x * second_direction.x + second_direction.y * second_direction.y);

		// Reconstruct the two missing corners along the parallel wall directions.
		Point2D third_corner;
		third_corner.x = first_corner.x + depth * first_direction.x / first_length;
		third_corner.y = first_corner.y + depth * first_direction.y / first_length;

		Point2D fourth_corner;
		fourth_corner.x = second_corner.x + depth * second_direction.x / second_length;
		fourth_corner.y = second_corner.y + depth * second_direction.y / second_length;

		// Store which corners are measured and which ones are reconstructed.
		std::vector<CornerCandidate> raw_corners(4);
		raw_corners[0] = {first_corner, true};
		raw_corners[1] = {second_corner, true};
		raw_corners[2] = {third_corner, false};
		raw_corners[3] = {fourth_corner, false};

		std::vector<Point2D> raw_points(4);
		for (std::size_t i = 0; i < raw_corners.size(); ++i) {
			raw_points[i] = raw_corners[i].point;
		}

		sortCornersIntoField(field, raw_points);

		// Mark the three measured walls as true and the reconstructed missing wall as false.
		std::vector<bool> corner_measured(4, false);

		
		for (std::size_t i = 0; i < raw_corners.size(); ++i) {
			if (raw_corners[i].point.x <= field.center.x && raw_corners[i].point.y <= field.center.y) {
				corner_measured[0] = raw_corners[i].measured;
			} else if (raw_corners[i].point.x > field.center.x && raw_corners[i].point.y <= field.center.y) {
				corner_measured[1] = raw_corners[i].measured;
			} else if (raw_corners[i].point.x > field.center.x && raw_corners[i].point.y > field.center.y) {
				corner_measured[2] = raw_corners[i].measured;
			} else {
				corner_measured[3] = raw_corners[i].measured;
			}
		}

		// Decide for each sorted edge whether it was measured or reconstructed:
		// measured-measured = single real wall,
		// reconstructed-reconstructed = missing wall,
		// mixed = one of the parallel real walls.
		for (std::size_t i = 0; i < field.walls.size(); ++i) {
			const std::size_t next = (i + 1) % field.corners.size();

			if (corner_measured[i] && corner_measured[next]) {
				field.walls[i] = true;
			} else if (!corner_measured[i] && !corner_measured[next]) {
				field.walls[i] = false;
			} else {
				field.walls[i] = true;
			}
		}

		return field;
	}

	// In the two-intersecting-wall case, the two detected walls give one real corner.
	// From each wall, we take the endpoint farther away from this corner as the outer corner.
	// At least one of these outer corners should be inside the visible range (i guess ????).
	// The fourth corner is reconstructed from the two measured edge directions.
	Field extractFieldFromTwoIntersectingWalls(
		const std::vector<Cluster> & clusters,
		double max_visible_distance,
		double parallel_angle_threshold_deg)
	{
		Field field = createEmptyField();
		
		//remember the corners
		struct CornerCandidate
		{
			Point2D point;
			bool is_intersection;
		};

		// The two walls intersect in one measured corner.
		const Point2D intersection =
		computeLineIntersection(clusters[0], clusters[1]);

		// For each wall, use the endpoint farther away from the intersection
		// to get the measured direction and length.
		const LineEndpoints first_endpoints = findLineEndpoints(clusters[0]);
		const LineEndpoints second_endpoints = findLineEndpoints(clusters[1]);

		Point2D first_direction =
		    selectFartherEndpoint(first_endpoints, intersection);
		Point2D second_direction =
		    selectFartherEndpoint(second_endpoints, intersection);

		first_direction.x -= intersection.x;
		first_direction.y -= intersection.y;

		second_direction.x -= intersection.x;
		second_direction.y -= intersection.y;

		const double first_length =
		    std::sqrt(first_direction.x * first_direction.x + first_direction.y * first_direction.y);
		const double second_length =
		    std::sqrt(second_direction.x * second_direction.x + second_direction.y * second_direction.y);

		// Use the longer measured wall length for both reconstructed directions.
		const double edge_length =
		    std::max(first_length, second_length);

		Point2D first_corner;
		first_corner.x = intersection.x + edge_length * first_direction.x / first_length;
		first_corner.y = intersection.y + edge_length * first_direction.y / first_length;

		Point2D second_corner;
		second_corner.x = intersection.x + edge_length * second_direction.x / second_length;
		second_corner.y = intersection.y + edge_length * second_direction.y / second_length;

		// Reconstruct the opposite corner using the parallelogram rule.
		Point2D fourth_corner;
		fourth_corner.x = first_corner.x + second_corner.x - intersection.x;
		fourth_corner.y = first_corner.y + second_corner.y - intersection.y;
		// Mark which corners come from measured geometry.
		std::vector<CornerCandidate> raw_corners(4);
		raw_corners[0] = {intersection, true};
		raw_corners[1] = {first_corner, false};
		raw_corners[2] = {second_corner, false};
		raw_corners[3] = {fourth_corner, false};

		std::vector<Point2D> raw_points(4);
		for (std::size_t i = 0; i < raw_corners.size(); ++i) {
			raw_points[i] = raw_corners[i].point;
		}

		sortCornersIntoField(field, raw_points);

		std::vector<bool> corner_is_intersection(4, false);

		// Rebuild which sorted corner is the actual intersection corner.
		for (std::size_t i = 0; i < raw_corners.size(); ++i) {
			if (raw_corners[i].point.x <= field.center.x && raw_corners[i].point.y <= field.center.y) {
				corner_is_intersection[0] = raw_corners[i].is_intersection;
			} else if (raw_corners[i].point.x > field.center.x && raw_corners[i].point.y <= field.center.y) {
				corner_is_intersection[1] = raw_corners[i].is_intersection;
			} else if (raw_corners[i].point.x > field.center.x && raw_corners[i].point.y > field.center.y) {
				corner_is_intersection[2] = raw_corners[i].is_intersection;
			} else {
				corner_is_intersection[3] = raw_corners[i].is_intersection;
			}
		}

		// Only the two edges touching the intersection are real measured walls.
		for (std::size_t i = 0; i < field.walls.size(); ++i) {
			const std::size_t next = (i + 1) % field.corners.size();
			field.walls[i] = corner_is_intersection[i] || corner_is_intersection[next];
		}

		return field;
	}

	// In the two-parallel-wall case, both detected walls are measured walls. 
	// but dont intersect so we need to get the edges from endpoints of the lines
	//We suggest that one line(longer line) is measured complete and both endpoints are the
	// corners we then extend the other line on this length from the endpoint which is closer to us(other endpoint could be out of range)
	Field extractFieldFromTwoParallelWalls(
		const std::vector<Cluster> & clusters,
		double min_wall_length,
		double parallel_angle_threshold_deg)
	{
		Field field = createEmptyField();
		(void)min_wall_length;
		(void)parallel_angle_threshold_deg;

		struct CornerCandidate
		{
			Point2D point;
			int wall_index;
		};

		const LineEndpoints first_endpoints = findLineEndpoints(clusters[0]);
		const LineEndpoints second_endpoints = findLineEndpoints(clusters[1]);

		// we dont exactly know which endpoint goes to which endpoint on both parrallel walls there is the possbility that both lines 
		// have opposite direction then the endpoint of the one wall needs to be connected with the startpoint of the other line
		const double pairing_a_distance =
		squaredDistance(first_endpoints.start_point, second_endpoints.start_point) +
		squaredDistance(first_endpoints.end_point, second_endpoints.end_point);

		const double pairing_b_distance =
		squaredDistance(first_endpoints.start_point, second_endpoints.end_point) +
		squaredDistance(first_endpoints.end_point, second_endpoints.start_point);

		Point2D first_start = first_endpoints.start_point;
		Point2D first_end = first_endpoints.end_point;
		Point2D second_start;
		Point2D second_end;

		if (pairing_a_distance <= pairing_b_distance) {
			second_start = second_endpoints.start_point;
			second_end = second_endpoints.end_point;
		} else {
			second_start = second_endpoints.end_point;
			second_end = second_endpoints.start_point;
		}

		//now we need to check which of the both walls (start to endpoint of each lines is longer because if we are in an rectangle of size 1x1 meters we know that 
		//at least 1 wall should be i range completly the second wall could be parts of it out of range so we make both walls the same length
		const double first_length =
		std::sqrt(squaredDistance(first_start, first_end));
		const double second_length =
		std::sqrt(squaredDistance(second_start, second_end));

		std::vector<CornerCandidate> raw_corners(4);

		if (first_length >= second_length) {
			const double dx = second_end.x - second_start.x;
			const double dy = second_end.y - second_start.y;

			Point2D reconstructed_second_end;
			reconstructed_second_end.x = second_start.x + first_length * dx / second_length;
			reconstructed_second_end.y = second_start.y + first_length * dy / second_length;

			raw_corners[0] = {first_start, 0};
			raw_corners[1] = {first_end, 0};
			raw_corners[2] = {reconstructed_second_end, 1};
			raw_corners[3] = {second_start, 1};
		} else {
			const double dx = first_end.x - first_start.x;
			const double dy = first_end.y - first_start.y;

			Point2D reconstructed_first_end;
			reconstructed_first_end.x = first_start.x + second_length * dx / first_length;
			reconstructed_first_end.y = first_start.y + second_length * dy / first_length;

			raw_corners[0] = {first_start, 0};
			raw_corners[1] = {reconstructed_first_end, 0};
			raw_corners[2] = {second_end, 1};
			raw_corners[3] = {second_start, 1};
		}

		// now we just Sort the reconstructed corners into our fixed field order.
		// Then transfer the wall index information from the raw corners to the sorted corners so we know between which corners our walls are.
		// An edge is measured if both neighboring sorted corners belong to the same wall.
		std::vector<Point2D> raw_points(4);
		for (std::size_t i = 0; i < raw_corners.size(); ++i) {
			raw_points[i] = raw_corners[i].point;
		}

		sortCornersIntoField(field, raw_points);

		std::vector<int> corner_wall_index(4, -1);
		std::vector<bool> used_raw_corner(4, false);

		for (std::size_t sorted_index = 0; sorted_index < field.corners.size(); ++sorted_index) {
			double best_distance = 0.0;
			int best_raw_index = -1;
			bool first_candidate = true;

			for (std::size_t raw_index = 0; raw_index < raw_corners.size(); ++raw_index) {
				if (used_raw_corner[raw_index]) {
					continue;
				}

				const double distance =
				squaredDistance(field.corners[sorted_index], raw_corners[raw_index].point);

				if (first_candidate || distance < best_distance) {
					best_distance = distance;
					best_raw_index = static_cast<int>(raw_index);
					first_candidate = false;
				}
			}

			if (best_raw_index >= 0) {
				corner_wall_index[sorted_index] = raw_corners[best_raw_index].wall_index;
				used_raw_corner[best_raw_index] = true;
			}
		}

		for (std::size_t i = 0; i < field.walls.size(); ++i) {
			const std::size_t next = (i + 1) % field.corners.size();
			field.walls[i] = (corner_wall_index[i] == corner_wall_index[next]);
		}

		return field;
	}

	// In the one-wall case, we have the least information.
	// This case only works reliably if the full wall was measured.
	// If the wall is only partially visible, the robot may need to move and scan again.
	// If the full wall is visible, we use its length as the field edge length
	// and extend it perpendicular to reconstruct the rectangle.
	Field extractFieldFromOneWall(
		const std::vector<Cluster> & clusters,
		double min_wall_length,
		double parallel_angle_threshold_deg)
	{
		Field field = createEmptyField();
		
		(void)parallel_angle_threshold_deg;

		const LineEndpoints endpoints = findLineEndpoints(clusters[0]);

		const Point2D first_corner = endpoints.start_point;
		const Point2D second_corner = endpoints.end_point;

		const double dx = second_corner.x - first_corner.x;
		const double dy = second_corner.y - first_corner.y;

		const double wall_length = std::sqrt(dx * dx + dy * dy);

		//if the wall is shorter then min we return an empty field in this case we need to move the robot to get a better sensoring position
		if (wall_length <= min_wall_length) {
			return field;
		}

		// Compute the perpendicular wall direction and build two possible rectangles,
		// one on each side of the measured wall later we just look which rectangle is closer to the robots origin 
		// not the best method we could make it easier later but it works TODO calculate the direction of the robot to the wall and construct just one rectangle 
		//based on this information
		const double nx = -dy / wall_length;
		const double ny = dx / wall_length;

		Point2D third_corner_a;
		third_corner_a.x = second_corner.x + wall_length * nx;
		third_corner_a.y = second_corner.y + wall_length * ny;

		Point2D fourth_corner_a;
		fourth_corner_a.x = first_corner.x + wall_length * nx;
		fourth_corner_a.y = first_corner.y + wall_length * ny;

		Point2D third_corner_b;
		third_corner_b.x = second_corner.x - wall_length * nx;
		third_corner_b.y = second_corner.y - wall_length * ny;

		Point2D fourth_corner_b;
		fourth_corner_b.x = first_corner.x - wall_length * nx;
		fourth_corner_b.y = first_corner.y - wall_length * ny;

		std::vector<Point2D> raw_corners_a(4);
		raw_corners_a[0] = first_corner;
		raw_corners_a[1] = second_corner;
		raw_corners_a[2] = third_corner_a;
		raw_corners_a[3] = fourth_corner_a;

		std::vector<Point2D> raw_corners_b(4);
		raw_corners_b[0] = first_corner;
		raw_corners_b[1] = second_corner;
		raw_corners_b[2] = third_corner_b;
		raw_corners_b[3] = fourth_corner_b;

		Point2D origin{};
		origin.x = 0.0;
		origin.y = 0.0;

		const Point2D center_a = computeCenterFromCorners(raw_corners_a);
		const Point2D center_b = computeCenterFromCorners(raw_corners_b);

		const double distance_a = squaredDistance(center_a, origin);
		const double distance_b = squaredDistance(center_b, origin);

		//sort corners in directions
		if (distance_a <= distance_b) {
			sortCornersIntoField(field, raw_corners_a);
		} else {
			sortCornersIntoField(field, raw_corners_b);
		}

		//In this case we just have one wall which is true so we  Mark all edges as reconstructed first.
		// Then find the sorted edge that matches the measured wall endpoints and make this wall true.
		field.walls[0] = false;
		field.walls[1] = false;
		field.walls[2] = false;
		field.walls[3] = false;

		// Compare points with tolerance to avoid exact floating point comparison.
		auto samePoint = [](const Point2D & first, const Point2D & second) -> bool {
			return squaredDistance(first, second) < 1e-6;
		};

		for (std::size_t i = 0; i < field.walls.size(); ++i) {
			const std::size_t next = (i + 1) % field.corners.size();

			const bool forward_match =
			samePoint(field.corners[i], first_corner) &&
			samePoint(field.corners[next], second_corner);

			const bool backward_match =
			samePoint(field.corners[i], second_corner) &&
			samePoint(field.corners[next], first_corner);

			if (forward_match || backward_match) {
				field.walls[i] = true;
				break;
			}
		}

		return field;
		}

	// this function is the case decididing function to Select the correct field reconstruction case based on 
	// the number of detected clusters (and for 2 we need to check if they are parrallel).
	Field extractField(
		const std::vector<Cluster> & clusters,
		double min_wall_length,
		double parallel_angle_threshold_deg)
	{
		if (clusters.size() == 4) {
			return extractFieldFromFourWalls(
			clusters,
			parallel_angle_threshold_deg);
		}

		if (clusters.size() == 3) {
			return extractFieldFromThreeWalls(
			clusters,
			parallel_angle_threshold_deg);
		}

		if (clusters.size() == 2) {
			if (areWallsParallel(
			clusters[0],
			clusters[1],
			parallel_angle_threshold_deg))
			{
				return extractFieldFromTwoParallelWalls(
				clusters,
				min_wall_length,
				parallel_angle_threshold_deg);
			}

			return extractFieldFromTwoIntersectingWalls(
			clusters,
			min_wall_length,
			parallel_angle_threshold_deg);
		}

		if (clusters.size() == 1) {
			return extractFieldFromOneWall(
			clusters,
			min_wall_length,
			parallel_angle_threshold_deg);
		}

	    Field field{};
	    return field;
	}

}
