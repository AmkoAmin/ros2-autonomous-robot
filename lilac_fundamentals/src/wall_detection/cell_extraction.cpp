#include "lilac_fundamentals/wall_detection/cell_extraction.hpp"

#include <cmath>
#include <string>
#include <vector>

namespace wall_detection
{
	namespace
	{
		double dot(
			const Point2D & first,
			const Point2D & second)
		{
			return first.x * second.x + first.y * second.y;
		}
		
		struct ProjectedWallPoint
{
			double along = 0.0;
			double distance = 0.0;
		};

		enum class LocalWallIndex
		{
			None,
			Front,
			Right,
			Back,
			Left
		};

		Point2D add(
			const Point2D & first,
			const Point2D & second)
		{
			Point2D result;
			result.x = first.x + second.x;
			result.y = first.y + second.y;
			return result;
		}

		Point2D subtract(
			const Point2D & first,
			const Point2D & second)
		{
			Point2D result;
			result.x = first.x - second.x;
			result.y = first.y - second.y;
			return result;
		}

		Point2D scale(
			const Point2D & vector,
			const double factor)
		{
			Point2D result;
			result.x = vector.x * factor;
			result.y = vector.y * factor;
			return result;
		}
		
		Point2D localToGlobalPoint(
			const Point2D & cell_center,
			const Point2D & forward,
			const Point2D & right,
			const double x,
			const double y)
		{
			Point2D result;

			result.x =
				cell_center.x +
				x * forward.x +
				y * right.x;

			result.y =
				cell_center.y +
				x * forward.y +
				y * right.y;

			return result;
		}
		
		WallState wallStateFromProjectedPoints(
			const std::vector<ProjectedWallPoint> & points,
			const CellExtractionConfig & config)
		{
			if (static_cast<int>(points.size()) < config.min_points_per_wall) {
				return WallState::Free;
			}

			double min_along = points[0].along;
			double max_along = points[0].along;

			for (const ProjectedWallPoint & point : points) {
				if (point.along < min_along) {
					min_along = point.along;
				}

				if (point.along > max_along) {
					max_along = point.along;
				}
			}

			const double coverage =
				max_along - min_along;

			if (coverage < config.min_wall_coverage) {
				return WallState::Free;
			}

			return WallState::Wall;
		}

		Point2D getForwardVector(
			const Grid & grid,
			const GridDirection direction)
		{
			if (direction == GridDirection::MainPositive) {
				return grid.main_direction;
			}

			if (direction == GridDirection::NormalPositive) {
				return grid.normal_direction;
			}

			if (direction == GridDirection::MainNegative) {
				return scale(grid.main_direction, -1.0);
			}

			return scale(grid.normal_direction, -1.0);
		}

		Point2D getRightVector(
			const Grid & grid,
			const GridDirection direction)
		{
			if (direction == GridDirection::MainPositive) {
				return scale(grid.normal_direction, -1.0);
			}

			if (direction == GridDirection::NormalPositive) {
				return grid.main_direction;
			}

			if (direction == GridDirection::MainNegative) {
				return grid.normal_direction;
			}

			return scale(grid.main_direction, -1.0);
		}

		bool hasNearbyGridPoint(
			const Grid & grid,
			const Point2D & target,
			const double max_distance)
		{
			const double max_distance_squared =
				max_distance * max_distance;

			for (const Point2D & grid_point : grid.points) {
				const double dx =
					grid_point.x - target.x;

				const double dy =
					grid_point.y - target.y;

				const double distance_squared =
					dx * dx + dy * dy;

				if (distance_squared <= max_distance_squared) {
					return true;
				}
			}

			return false;
		}

		bool hasFourCellCorners(
			const Grid & grid,
			const Point2D & center)
		{
			const double half_spacing =
				0.5 * grid.spacing;

			const double corner_tolerance =
				0.20 * grid.spacing;

			const Point2D main_offset =
				scale(
					grid.main_direction,
					half_spacing);

			const Point2D normal_offset =
				scale(
					grid.normal_direction,
					half_spacing);

			const Point2D corner_1 =
				add(
					add(center, main_offset),
					normal_offset);

			const Point2D corner_2 =
				subtract(
					add(center, main_offset),
					normal_offset);

			const Point2D corner_3 =
				add(
					subtract(center, main_offset),
					normal_offset);

			const Point2D corner_4 =
				subtract(
					subtract(center, main_offset),
					normal_offset);

			return
				hasNearbyGridPoint(grid, corner_1, corner_tolerance) &&
				hasNearbyGridPoint(grid, corner_2, corner_tolerance) &&
				hasNearbyGridPoint(grid, corner_3, corner_tolerance) &&
				hasNearbyGridPoint(grid, corner_4, corner_tolerance);
		}

		bool containsRobotPosition(
			const Grid & grid,
			const Point2D & cell_center,
			const Point2D & robot_position,
			const double margin)
		{
			const Point2D delta =
				subtract(
					robot_position,
					cell_center);

			const double main_coordinate =
				dot(
					delta,
					grid.main_direction);

			const double normal_coordinate =
				dot(
					delta,
					grid.normal_direction);

			const double half_spacing =
				0.5 * grid.spacing + margin;

			return
				std::fabs(main_coordinate) <= half_spacing &&
				std::fabs(normal_coordinate) <= half_spacing;
		}

		std::vector<Point2D> createCellCenterCandidates(
			const Grid & grid)
		{
			std::vector<Point2D> candidates;

			const double half_spacing =
				0.5 * grid.spacing;

			const Point2D main_offset =
				scale(
					grid.main_direction,
					half_spacing);

			const Point2D normal_offset =
				scale(
					grid.normal_direction,
					half_spacing);

			for (const Point2D & grid_point : grid.points) {
				candidates.push_back(
					add(
						add(grid_point, main_offset),
						normal_offset));

				candidates.push_back(
					subtract(
						add(grid_point, main_offset),
						normal_offset));

				candidates.push_back(
					add(
						subtract(grid_point, main_offset),
						normal_offset));

				candidates.push_back(
					subtract(
						subtract(grid_point, main_offset),
						normal_offset));
			}

			return candidates;
		}

		Point2D estimateCellCenterContainingRobot(
			const Grid & grid,
			const Point2D & robot_position,
			const GridDirection view_direction)
		{
			const Point2D forward =
				getForwardVector(
					grid,
					view_direction);

			const std::vector<Point2D> candidates =
				createCellCenterCandidates(grid);

			Point2D best_center = robot_position;
			double best_forward_score = 0.0;
			bool has_best_center = false;

			const double robot_margin =
				0.10 * grid.spacing;

			for (const Point2D & candidate : candidates) {
				if (!hasFourCellCorners(grid, candidate)) {
					continue;
				}

				if (!containsRobotPosition(
					grid,
					candidate,
					robot_position,
					robot_margin))
				{
					continue;
				}

				const Point2D delta =
					subtract(
						candidate,
						robot_position);

				const double forward_score =
					dot(
						delta,
						forward);

				if (!has_best_center || forward_score > best_forward_score) {
					has_best_center = true;
					best_forward_score = forward_score;
					best_center = candidate;
				}
			}

			if (has_best_center) {
				return best_center;
			}

			double best_distance = 0.0;
			bool has_fallback_center = false;

			for (const Point2D & candidate : candidates) {
				if (!hasFourCellCorners(grid, candidate)) {
					continue;
				}

				const double dx =
					candidate.x - robot_position.x;

				const double dy =
					candidate.y - robot_position.y;

				const double distance =
					dx * dx + dy * dy;

				if (!has_fallback_center || distance < best_distance) {
					has_fallback_center = true;
					best_distance = distance;
					best_center = candidate;
				}
			}

			return best_center;
		}

		WallState wallStateFromPointCount(
			const int count,
			const int min_points)
		{
			if (count >= min_points) {
				return WallState::Wall;
			}

			return WallState::Free;
		}
	}

	CellExtractionResult extractObservedCell(
	const std::vector<Point2D> & points,
	const Grid & grid,
	const Point2D & robot_position,
	const GridDirection view_direction,
	const CellExtractionConfig & config)
{
	CellExtractionResult result;

	if (grid.points.empty() || grid.spacing <= 0.0) {
		return result;
	}

	const Point2D forward =
		getForwardVector(
			grid,
			view_direction);

	const Point2D right =
		getRightVector(
			grid,
			view_direction);

	result.cell_center =
		estimateCellCenterContainingRobot(
			grid,
			robot_position,
			view_direction);

	const double half_spacing =
		0.5 * grid.spacing;

	const double side_limit =
		half_spacing + config.wall_side_margin;

	std::vector<ProjectedWallPoint> front_projected_points;
	std::vector<ProjectedWallPoint> right_projected_points;
	std::vector<ProjectedWallPoint> back_projected_points;
	std::vector<ProjectedWallPoint> left_projected_points;

	for (const Point2D & point : points) {
		const Point2D delta =
			subtract(
				point,
				result.cell_center);

		const double x =
			dot(
				delta,
				forward);

		const double y =
			dot(
				delta,
				right);

		const double front_distance =
			std::fabs(x - half_spacing);

		const double right_distance =
			std::fabs(y - half_spacing);

		const double back_distance =
			std::fabs(x + half_spacing);

		const double left_distance =
			std::fabs(y + half_spacing);

		LocalWallIndex nearest_wall =
			LocalWallIndex::None;

		double nearest_distance =
			config.wall_projection_tolerance;

		double nearest_along =
			0.0;

		double projected_x =
			0.0;

		double projected_y =
			0.0;

		if (std::fabs(y) <= side_limit &&
			front_distance <= nearest_distance)
		{
			nearest_wall =
				LocalWallIndex::Front;

			nearest_distance =
				front_distance;

			nearest_along =
				y;

			projected_x =
				half_spacing;

			projected_y =
				y;
		}

		if (std::fabs(x) <= side_limit &&
			right_distance <= nearest_distance)
		{
			nearest_wall =
				LocalWallIndex::Right;

			nearest_distance =
				right_distance;

			nearest_along =
				x;

			projected_x =
				x;

			projected_y =
				half_spacing;
		}

		if (std::fabs(y) <= side_limit &&
			back_distance <= nearest_distance)
		{
			nearest_wall =
				LocalWallIndex::Back;

			nearest_distance =
				back_distance;

			nearest_along =
				y;

			projected_x =
				-half_spacing;

			projected_y =
				y;
		}

		if (std::fabs(x) <= side_limit &&
			left_distance <= nearest_distance)
		{
			nearest_wall =
				LocalWallIndex::Left;

			nearest_distance =
				left_distance;

			nearest_along =
				x;

			projected_x =
				x;

			projected_y =
				-half_spacing;
		}
		

		if (nearest_wall == LocalWallIndex::Front) {
			projected_x = half_spacing;
			projected_y = nearest_along;
		} else if (nearest_wall == LocalWallIndex::Right) {
			projected_x = nearest_along;
			projected_y = half_spacing;
		} else if (nearest_wall == LocalWallIndex::Back) {
			projected_x = -half_spacing;
			projected_y = nearest_along;
		} else if (nearest_wall == LocalWallIndex::Left) {
			projected_x = nearest_along;
			projected_y = -half_spacing;
		}

		if (nearest_wall == LocalWallIndex::None) {
			continue;
		}
		

		if (nearest_wall == LocalWallIndex::Front) {
			projected_x = half_spacing;
			projected_y = nearest_along;
		} else if (nearest_wall == LocalWallIndex::Right) {
			projected_x = nearest_along;
			projected_y = half_spacing;
		} else if (nearest_wall == LocalWallIndex::Back) {
			projected_x = -half_spacing;
			projected_y = nearest_along;
		} else if (nearest_wall == LocalWallIndex::Left) {
			projected_x = nearest_along;
			projected_y = -half_spacing;
		}

		const Point2D projected_global_point =
			localToGlobalPoint(
				result.cell_center,
				forward,
				right,
				projected_x,
				projected_y);

		result.projection_original_points.push_back(point);
		result.projection_projected_points.push_back(projected_global_point);

		ProjectedWallPoint projected_point;
		projected_point.along =
			nearest_along;
		projected_point.distance =
			nearest_distance;

		if (nearest_wall == LocalWallIndex::Front) {
			front_projected_points.push_back(projected_point);
		} else if (nearest_wall == LocalWallIndex::Right) {
			right_projected_points.push_back(projected_point);
		} else if (nearest_wall == LocalWallIndex::Back) {
			back_projected_points.push_back(projected_point);
		} else if (nearest_wall == LocalWallIndex::Left) {
			left_projected_points.push_back(projected_point);
		}
	}

	result.front_points =
		static_cast<int>(front_projected_points.size());

	result.right_points =
		static_cast<int>(right_projected_points.size());

	result.back_points =
		static_cast<int>(back_projected_points.size());

	result.left_points =
		static_cast<int>(left_projected_points.size());

	result.cell.front =
		wallStateFromProjectedPoints(
			front_projected_points,
			config);

	result.cell.right =
		wallStateFromProjectedPoints(
			right_projected_points,
			config);

	result.cell.left =
		wallStateFromProjectedPoints(
			left_projected_points,
			config);

	if (config.back_is_free) {
		result.cell.back =
			WallState::Free;
	} else {
		result.cell.back =
			WallState::Unknown;
	}

	result.success = true;
	return result;
}

std::string wallStateToString(
	const WallState state)
{
	if (state == WallState::Wall) {
		return "Wall";
	}

	if (state == WallState::Free) {
		return "Free";
	}

	return "Unknown";
}

std::string observedCellToString(
	const ObservedCell & cell)
{
	return
		"front=" + wallStateToString(cell.front) +
		" right=" + wallStateToString(cell.right) +
		" back=" + wallStateToString(cell.back) +
		" left=" + wallStateToString(cell.left);
}

std::string gridDirectionToString(
	const GridDirection direction)
{
	if (direction == GridDirection::MainPositive) {
		return "MainPositive";
	}

	if (direction == GridDirection::NormalPositive) {
		return "NormalPositive";
	}

	if (direction == GridDirection::MainNegative) {
		return "MainNegative";
	}

	return "NormalNegative";
}
	
	namespace
{
	struct WallChoice
	{
		WallState state = WallState::Unknown;
		MapWall wall = MapWall::T;
	};

	bool containsWall(
		const std::vector<MapWall> & walls,
		const MapWall wall)
	{
		for (const MapWall & current_wall : walls) {
			if (current_wall == wall) {
				return true;
			}
		}

		return false;
	}

	std::vector<MapWall> sortWallsForOutput(
		const std::vector<MapWall> & walls)
	{
		std::vector<MapWall> sorted_walls;

		if (containsWall(walls, MapWall::T)) {
			sorted_walls.push_back(MapWall::T);
		}

		if (containsWall(walls, MapWall::L)) {
			sorted_walls.push_back(MapWall::L);
		}

		if (containsWall(walls, MapWall::R)) {
			sorted_walls.push_back(MapWall::R);
		}

		if (containsWall(walls, MapWall::B)) {
			sorted_walls.push_back(MapWall::B);
		}

		return sorted_walls;
	}

	MapWall mapFrontWall(
		const RobotMapRotation rotation)
	{
		if (rotation == RobotMapRotation::u) {
			return MapWall::T;
		}

		if (rotation == RobotMapRotation::r) {
			return MapWall::R;
		}

		if (rotation == RobotMapRotation::d) {
			return MapWall::B;
		}

		return MapWall::L;
	}

	MapWall mapRightWall(
		const RobotMapRotation rotation)
	{
		if (rotation == RobotMapRotation::u) {
			return MapWall::R;
		}

		if (rotation == RobotMapRotation::r) {
			return MapWall::B;
		}

		if (rotation == RobotMapRotation::d) {
			return MapWall::L;
		}

		return MapWall::T;
	}

	MapWall mapBackWall(
		const RobotMapRotation rotation)
	{
		if (rotation == RobotMapRotation::u) {
			return MapWall::B;
		}

		if (rotation == RobotMapRotation::r) {
			return MapWall::L;
		}

		if (rotation == RobotMapRotation::d) {
			return MapWall::T;
		}

		return MapWall::R;
	}

	MapWall mapLeftWall(
		const RobotMapRotation rotation)
	{
		if (rotation == RobotMapRotation::u) {
			return MapWall::L;
		}

		if (rotation == RobotMapRotation::r) {
			return MapWall::T;
		}

		if (rotation == RobotMapRotation::d) {
			return MapWall::R;
		}

		return MapWall::B;
	}

	void generateCasesRecursive(
		const std::vector<WallChoice> & choices,
		const std::size_t index,
		GeneratedCellCase current_case,
		std::vector<GeneratedCellCase> & result)
	{
		if (index >= choices.size()) {
			current_case.walls =
				sortWallsForOutput(current_case.walls);

			result.push_back(current_case);
			return;
		}

		const WallChoice choice =
			choices[index];

		if (choice.state == WallState::Wall) {
			current_case.walls.push_back(choice.wall);

			generateCasesRecursive(
				choices,
				index + 1,
				current_case,
				result);

			return;
		}

		if (choice.state == WallState::Free) {
			generateCasesRecursive(
				choices,
				index + 1,
				current_case,
				result);

			return;
		}

		generateCasesRecursive(
			choices,
			index + 1,
			current_case,
			result);

		current_case.walls.push_back(choice.wall);

		generateCasesRecursive(
			choices,
			index + 1,
			current_case,
			result);
	}

	std::vector<WallChoice> createWallChoicesForRotation(
		const ObservedCell & cell,
		const RobotMapRotation rotation)
	{
		std::vector<WallChoice> choices;

		WallChoice front_choice;
		front_choice.state = cell.front;
		front_choice.wall = mapFrontWall(rotation);
		choices.push_back(front_choice);

		WallChoice right_choice;
		right_choice.state = cell.right;
		right_choice.wall = mapRightWall(rotation);
		choices.push_back(right_choice);

		WallChoice back_choice;
		back_choice.state = cell.back;
		back_choice.wall = mapBackWall(rotation);
		choices.push_back(back_choice);

		WallChoice left_choice;
		left_choice.state = cell.left;
		left_choice.wall = mapLeftWall(rotation);
		choices.push_back(left_choice);

		return choices;
	}

	void appendCasesForRotation(
		const ObservedCell & cell,
		const RobotMapRotation rotation,
		std::vector<GeneratedCellCase> & result)
	{
		const std::vector<WallChoice> choices =
			createWallChoicesForRotation(
				cell,
				rotation);

		GeneratedCellCase current_case;
		current_case.rotation = rotation;

		generateCasesRecursive(
			choices,
			0,
			current_case,
			result);
	}
}

std::vector<GeneratedCellCase> generateCellCases(
	const ObservedCell & cell)
{
	std::vector<GeneratedCellCase> result;

	appendCasesForRotation(
		cell,
		RobotMapRotation::u,
		result);

	appendCasesForRotation(
		cell,
		RobotMapRotation::r,
		result);

	appendCasesForRotation(
		cell,
		RobotMapRotation::d,
		result);

	appendCasesForRotation(
		cell,
		RobotMapRotation::l,
		result);

	return result;
	}

	std::string mapWallToString(
		const MapWall wall)
	{
		if (wall == MapWall::T) {
			return "T";
		}

		if (wall == MapWall::R) {
			return "R";
		}

		if (wall == MapWall::B) {
			return "B";
		}

		return "L";
	}

	std::string robotMapRotationToString(
		const RobotMapRotation rotation)
	{
		if (rotation == RobotMapRotation::u) {
			return "u";
		}

		if (rotation == RobotMapRotation::r) {
			return "r";
		}

		if (rotation == RobotMapRotation::d) {
			return "d";
		}

		return "l";
	}

	std::string generatedCellCaseToString(
		const GeneratedCellCase & cell_case)
	{
		std::string result = "[";

		for (std::size_t i = 0; i < cell_case.walls.size(); ++i) {
			result += mapWallToString(cell_case.walls[i]);
			result += ", ";
		}

		result += robotMapRotationToString(cell_case.rotation);
		result += "]";

		return result;
	}

	std::string generatedCellCasesToString(
		const std::vector<GeneratedCellCase> & cell_cases)
	{
		std::string result = "[";

		for (std::size_t i = 0; i < cell_cases.size(); ++i) {
			result += generatedCellCaseToString(cell_cases[i]);

			if (i + 1 < cell_cases.size()) {
				result += ", ";
			}
		}

		result += "]";

		return result;
	}
	
	
}
