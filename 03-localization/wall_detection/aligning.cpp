#include "lilac_fundamentals/wall_detection/aligning.hpp"

#include <cmath>
#include <cstddef>
#include <vector>

namespace wall_detection
{

namespace
{

constexpr double PI = 3.14159265358979323846;
constexpr double EPSILON = 1e-6;

Grid createEmptyGrid()
{
	Grid grid{};

	grid.origin.x = 0.0;
	grid.origin.y = 0.0;

	grid.main_direction.x = 1.0;
	grid.main_direction.y = 0.0;

	grid.normal_direction.x = 0.0;
	grid.normal_direction.y = 1.0;

	grid.spacing = 0.0;

	return grid;
}

LineEndpoints findGridLineEndpoints(
	const Cluster & cluster)
{
	const double theta_rad = cluster.theta_deg * PI / 180.0;

	const double nx = std::cos(theta_rad);
	const double ny = std::sin(theta_rad);

	const double tx = -std::sin(theta_rad);
	const double ty = std::cos(theta_rad);

	const double p0x = cluster.rho * nx;
	const double p0y = cluster.rho * ny;

	double min_projection = 0.0;
	double max_projection = 0.0;
	bool first_point = true;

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

	LineEndpoints endpoints{};

	endpoints.start_point.x = p0x + min_projection * tx;
	endpoints.start_point.y = p0y + min_projection * ty;

	endpoints.end_point.x = p0x + max_projection * tx;
	endpoints.end_point.y = p0y + max_projection * ty;

	return endpoints;
}

double gridSquaredDistance(
	const Point2D & first,
	const Point2D & second)
{
	const double dx = first.x - second.x;
	const double dy = first.y - second.y;

	return dx * dx + dy * dy;
}

double gridVectorLength(
	const Point2D & vector)
{
	return std::sqrt(vector.x * vector.x + vector.y * vector.y);
}

bool normalizeGridVector(
	Point2D & vector)
{
	const double length = gridVectorLength(vector);

	if (length <= EPSILON) {
		return false;
	}

	vector.x /= length;
	vector.y /= length;

	return true;
}

Point2D subtractGridPoints(
	const Point2D & first,
	const Point2D & second)
{
	Point2D result{};
	result.x = first.x - second.x;
	result.y = first.y - second.y;
	return result;
}

double gridDotProduct(
	const Point2D & first,
	const Point2D & second)
{
	return first.x * second.x + first.y * second.y;
}

Point2D rotateGridDirectionLeft90(
	const Point2D & direction)
{
	Point2D result{};
	result.x = -direction.y;
	result.y = direction.x;
	return result;
}

bool areGridLinesParallel(
	const Cluster & first,
	const Cluster & second,
	double parallel_angle_threshold_deg)
{
	const double theta_distance =
		std::fabs(first.theta_deg - second.theta_deg);

	const double wrapped_theta_distance =
		std::min(theta_distance, 180.0 - theta_distance);

	return wrapped_theta_distance <= parallel_angle_threshold_deg;
}

bool findGridIntersectingPair(
	const std::vector<Cluster> & clusters,
	double parallel_angle_threshold_deg,
	int & first_index,
	int & second_index)
{
	for (std::size_t i = 0; i < clusters.size(); ++i) {
		for (std::size_t j = i + 1; j < clusters.size(); ++j) {
			if (!areGridLinesParallel(
				clusters[i],
				clusters[j],
				parallel_angle_threshold_deg))
			{
				first_index = static_cast<int>(i);
				second_index = static_cast<int>(j);
				return true;
			}
		}
	}

	return false;
}

Point2D computeGridLineIntersection(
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

	Point2D intersection{};

	if (std::fabs(det) <= EPSILON) {
		return intersection;
	}

	intersection.x = (first.rho * b2 - second.rho * b1) / det;
	intersection.y = (a1 * second.rho - a2 * first.rho) / det;

	return intersection;
}

Point2D selectFartherGridEndpoint(
	const LineEndpoints & endpoints,
	const Point2D & reference_point)
{
	if (gridSquaredDistance(endpoints.start_point, reference_point) >
		gridSquaredDistance(endpoints.end_point, reference_point))
	{
		return endpoints.start_point;
	}

	return endpoints.end_point;
}

Point2D getSignedGridDirectionFromIntersection(
	const Cluster & wall,
	const Point2D & intersection)
{
	const LineEndpoints endpoints =
		findGridLineEndpoints(wall);

	const Point2D endpoint =
		selectFartherGridEndpoint(endpoints, intersection);

	Point2D direction =
		subtractGridPoints(endpoint, intersection);

	normalizeGridVector(direction);

	return direction;
}

Grid buildGridFromIntersection(
	const Point2D & origin,
	const Point2D & main_direction,
	const Point2D & normal_direction,
	double spacing,
	int radius)
{
	Grid grid = createEmptyGrid();

	grid.origin = origin;
	grid.main_direction = main_direction;
	grid.normal_direction = normal_direction;
	grid.spacing = spacing;

	for (int x = -radius; x <= radius; ++x) {
		for (int y = -radius; y <= radius; ++y) {
			Point2D point{};

			point.x =
				origin.x +
				static_cast<double>(x) * spacing * main_direction.x +
				static_cast<double>(y) * spacing * normal_direction.x;

			point.y =
				origin.y +
				static_cast<double>(x) * spacing * main_direction.y +
				static_cast<double>(y) * spacing * normal_direction.y;

			grid.points.push_back(point);
		}
	}

	return grid;
}

Grid extractGridFromIntersectingWalls(
	const std::vector<Cluster> & clusters,
	double wall_length,
	double parallel_angle_threshold_deg,
	int grid_radius)
{
	Grid grid = createEmptyGrid();

	int first_index = -1;
	int second_index = -1;

	if (!findGridIntersectingPair(
		clusters,
		parallel_angle_threshold_deg,
		first_index,
		second_index))
	{
		return grid;
	}

	const Cluster & main_wall = clusters[static_cast<std::size_t>(first_index)];
	const Cluster & second_wall = clusters[static_cast<std::size_t>(second_index)];

	const Point2D intersection =
		computeGridLineIntersection(main_wall, second_wall);

	Point2D main_direction =
		getSignedGridDirectionFromIntersection(main_wall, intersection);

	if (!normalizeGridVector(main_direction)) {
		return grid;
	}

	Point2D normal_direction =
		rotateGridDirectionLeft90(main_direction);

	Point2D measured_second_direction =
		getSignedGridDirectionFromIntersection(second_wall, intersection);

	if (!normalizeGridVector(measured_second_direction)) {
		return grid;
	}

	if (gridDotProduct(normal_direction, measured_second_direction) < 0.0) {
		normal_direction.x = -normal_direction.x;
		normal_direction.y = -normal_direction.y;
	}

	return buildGridFromIntersection(
		intersection,
		main_direction,
		normal_direction,
		wall_length,
		grid_radius);
}

}

Grid extractGrid(
	const std::vector<Cluster> & clusters,
	double wall_length,
	double parallel_angle_threshold_deg,
	int grid_radius)
{
	if (clusters.size() < 2) {
		return createEmptyGrid();
	}

	if (wall_length <= EPSILON) {
		return createEmptyGrid();
	}

	if (grid_radius < 0) {
		return createEmptyGrid();
	}

	return extractGridFromIntersectingWalls(
		clusters,
		wall_length,
		parallel_angle_threshold_deg,
		grid_radius);
}

}
