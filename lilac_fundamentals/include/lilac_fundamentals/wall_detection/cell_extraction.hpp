#pragma once

#include "lilac_fundamentals/wall_detection/node_detection.hpp"
#include "lilac_fundamentals/wall_detection/aligning.hpp"

#include <string>
#include <vector>

namespace wall_detection
{
	enum class GridDirection
	{
		MainPositive,
		NormalPositive,
		MainNegative,
		NormalNegative
	};

	enum class WallState
	{
		Unknown,
		Free,
		Wall
	};

	enum class MapWall
	{
		T,
		R,
		B,
		L
	};

	enum class RobotMapRotation
	{
		u,
		r,
		d,
		l
	};

	struct CellExtractionConfig
	{
		double wall_distance_tolerance = 0.05;
		double wall_side_margin = 0.10;
		int min_points_per_wall = 5;

		double wall_projection_tolerance = 0.15;
		double min_wall_coverage = 0.25;

		bool back_is_free = false;
	};

	struct GeneratedCellCase
	{
		std::vector<MapWall> walls;
		RobotMapRotation rotation = RobotMapRotation::u;
	};

	struct ObservedCell
	{
		WallState front = WallState::Unknown;
		WallState right = WallState::Unknown;
		WallState back = WallState::Unknown;
		WallState left = WallState::Unknown;
	};

	struct CellExtractionResult
	{
		bool success = false;

		Point2D cell_center;

		ObservedCell cell;

		int front_points = 0;
		int right_points = 0;
		int back_points = 0;
		int left_points = 0;

		std::vector<Point2D> projection_original_points;
		std::vector<Point2D> projection_projected_points;
	};

	CellExtractionResult extractObservedCell(
		const std::vector<Point2D> & points,
		const Grid & grid,
		const Point2D & robot_position,
		GridDirection view_direction,
		const CellExtractionConfig & config);

	std::string wallStateToString(
		WallState state);

	std::string observedCellToString(
		const ObservedCell & cell);

	std::string gridDirectionToString(
		GridDirection direction);

	std::vector<GeneratedCellCase> generateCellCases(
		const ObservedCell & cell);

	std::string mapWallToString(
		MapWall wall);

	std::string robotMapRotationToString(
		RobotMapRotation rotation);

	std::string generatedCellCaseToString(
		const GeneratedCellCase & cell_case);

	std::string generatedCellCasesToString(
		const std::vector<GeneratedCellCase> & cell_cases);
}
