#include "rclcpp/rclcpp.hpp"

#include "lilac_fundamentals/msg/cell.hpp"
#include "lilac_fundamentals/msg/grid.hpp"
#include "lilac_fundamentals/msg/graph_edge.hpp"
#include "lilac_fundamentals/msg/graph_node.hpp"
#include "lilac_fundamentals/msg/graph_row.hpp"
#include "lilac_fundamentals/msg/map_graph.hpp"

#include <functional>
#include <vector>

using CellMsg = lilac_fundamentals::msg::Cell;
using GridMsg = lilac_fundamentals::msg::Grid;
using GraphEdgeMsg = lilac_fundamentals::msg::GraphEdge;
using GraphNodeMsg = lilac_fundamentals::msg::GraphNode;
using GraphRowMsg = lilac_fundamentals::msg::GraphRow;
using MapGraphMsg = lilac_fundamentals::msg::MapGraph;

class MapGraphBuilderNode : public rclcpp::Node
{
public:
	MapGraphBuilderNode()
	: Node("map_graph_builder")
	{
		map_sub_ =
			this->create_subscription<GridMsg>(
				"/map",
				10,
				std::bind(
					&MapGraphBuilderNode::mapCallback,
					this,
					std::placeholders::_1));

		graph_pub_ =
			this->create_publisher<MapGraphMsg>(
				"/map_graph",
				10);

		RCLCPP_INFO(
			this->get_logger(),
			"map_graph_builder ready");
	}

private:
	struct Edge
	{
		int to_row = 0;
		int to_col = 0;
		double cost = 0.0;
	};

	struct DirectionSpec
	{
		int direction = 0;
		int row_delta = 0;
		int col_delta = 0;
		int wall = 0;
		int opposite_wall = 0;
		const char * name = "";
	};

	using Graph =
		std::vector<std::vector<std::vector<Edge>>>;

	bool containsWall(
		const CellMsg & cell,
		const int wall) const
	{
		for (const int current_wall : cell.walls) {
			if (current_wall == wall) {
				return true;
			}
		}

		return false;
	}

	bool isInsideMap(
		const GridMsg & map,
		const int row,
		const int col) const
	{
		if (row < 0 ||
			row >= static_cast<int>(map.rows.size()))
		{
			return false;
		}

		if (col < 0 ||
			col >= static_cast<int>(map.rows[row].cells.size()))
		{
			return false;
		}

		return true;
	}

	std::vector<DirectionSpec> directions() const
	{
		return {
			{0, 0, 1, CellMsg::RIGHT, CellMsg::LEFT, "RIGHT"},
			{1, -1, 0, CellMsg::TOP, CellMsg::BOTTOM, "UP"},
			{2, 0, -1, CellMsg::LEFT, CellMsg::RIGHT, "LEFT"},
			{3, 1, 0, CellMsg::BOTTOM, CellMsg::TOP, "DOWN"},
		};
	}

	double costForDistance(
		const int distance) const
	{
		return 1.0 + 0.5 * static_cast<double>(distance - 1);
	}

	bool isTurn90(
		const int from_direction,
		const int to_direction) const
	{
		const int diff =
			(to_direction - from_direction + 4) % 4;

		return diff == 1 || diff == 3;
	}

	bool canMoveOneCell(
		const GridMsg & map,
		const int row,
		const int col,
		const DirectionSpec & direction,
		int & next_row,
		int & next_col) const
	{
		if (!isInsideMap(map, row, col)) {
			return false;
		}

		const CellMsg & current_cell =
			map.rows[row].cells[col];

		if (containsWall(
			current_cell,
			direction.wall))
		{
			return false;
		}

		next_row =
			row + direction.row_delta;

		next_col =
			col + direction.col_delta;

		if (!isInsideMap(map, next_row, next_col)) {
			return false;
		}

		const CellMsg & next_cell =
			map.rows[next_row].cells[next_col];

		return !containsWall(
			next_cell,
			direction.opposite_wall);
	}

	Graph buildGraph(
		const GridMsg & map) const
	{
		Graph graph;
		graph.resize(map.rows.size());

		for (std::size_t row = 0; row < map.rows.size(); ++row) {
			graph[row].resize(map.rows[row].cells.size());
		}

		for (int row = 0; row < static_cast<int>(map.rows.size()); ++row) {
			for (int col = 0; col < static_cast<int>(map.rows[row].cells.size()); ++col) {
				const std::vector<DirectionSpec> all_directions =
					directions();

				for (const DirectionSpec & direction : all_directions) {
					int current_row =
						row;

					int current_col =
						col;

					int distance =
						0;

					while (true) {
						int next_row =
							0;

						int next_col =
							0;

						if (!canMoveOneCell(
							map,
							current_row,
							current_col,
							direction,
							next_row,
							next_col))
						{
							break;
						}

						distance++;

						Edge edge;
						edge.to_row =
							next_row;
						edge.to_col =
							next_col;
						edge.cost =
							costForDistance(distance);

						graph[row][col].push_back(edge);

						current_row =
							next_row;
						current_col =
							next_col;
					}
				}

				for (const DirectionSpec & first_direction : all_directions) {
					int middle_row =
						0;

					int middle_col =
						0;

					if (!canMoveOneCell(
						map,
						row,
						col,
						first_direction,
						middle_row,
						middle_col))
					{
						continue;
					}

					for (const DirectionSpec & second_direction : all_directions) {
						if (!isTurn90(
							first_direction.direction,
							second_direction.direction))
						{
							continue;
						}

						int target_row =
							0;

						int target_col =
							0;

						if (!canMoveOneCell(
							map,
							middle_row,
							middle_col,
							second_direction,
							target_row,
							target_col))
						{
							continue;
						}

						Edge edge;
						edge.to_row =
							target_row;
						edge.to_col =
							target_col;
						edge.cost =
							2.0;

						graph[row][col].push_back(edge);
					}
				}
			}
		}

		return graph;
	}

	std::size_t countEdges(
		const Graph & graph) const
	{
		std::size_t count =
			0;

		for (const auto & row : graph) {
			for (const auto & edges : row) {
				count += edges.size();
			}
		}

		return count;
	}

	MapGraphMsg graphToMessage(
		const Graph & graph) const
	{
		MapGraphMsg message;
		message.rows.reserve(graph.size());

		for (std::size_t row = 0; row < graph.size(); ++row) {
			GraphRowMsg row_msg;
			row_msg.nodes.reserve(graph[row].size());

			for (std::size_t col = 0; col < graph[row].size(); ++col) {
				GraphNodeMsg node_msg;
				node_msg.edges.reserve(graph[row][col].size());

				for (const Edge & edge : graph[row][col]) {
					GraphEdgeMsg edge_msg;
					edge_msg.to_row =
						edge.to_row;
					edge_msg.to_col =
						edge.to_col;
					edge_msg.cost =
						edge.cost;

					node_msg.edges.push_back(edge_msg);
				}

				row_msg.nodes.push_back(node_msg);
			}

			message.rows.push_back(row_msg);
		}

		return message;
	}

	void mapCallback(
		const GridMsg::SharedPtr msg)
	{
		const Graph graph =
			buildGraph(*msg);

		graph_pub_->publish(
			graphToMessage(graph));

		RCLCPP_INFO(
			this->get_logger(),
			"Graph built: rows=%zu edges=%zu",
			graph.size(),
			countEdges(graph));
	}

	rclcpp::Subscription<GridMsg>::SharedPtr map_sub_;
	rclcpp::Publisher<MapGraphMsg>::SharedPtr graph_pub_;
};

int main(
	int argc,
	char ** argv)
{
	rclcpp::init(argc, argv);

	auto node =
		std::make_shared<MapGraphBuilderNode>();

	rclcpp::spin(node);
	rclcpp::shutdown();

	return 0;
}

