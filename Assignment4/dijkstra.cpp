#include "rclcpp/rclcpp.hpp"
#include <iostream>
#include <vector>
#include <queue>
#include <climits>

#include "lilac_fundamentals/msg/map_graph.hpp"
#include "lilac_fundamentals/msg/pose.hpp"
#include "lilac_fundamentals/srv/move_to_position.hpp"


using Graph = lilac_fundamentals::msg::MapGraph;
using Pose = lilac_fundamentals::msg::Pose;
using Goal = lilac_fundamentals::srv::MoveToPosition;

class Dijkstra : public rclcpp::Node {
public:
    Dijkstra() : Node("dijkstra") {
        pose_sub_ = this->create_subscription<Pose>("pose", 10, std::bind(&Dijkstra::pose_callback, this, std::placeholders::_1));

        graph_sub_ = this->create_subscription<Graph>("map_graph", 10, std::bind(&Dijkstra::map_graph_callback, this, std::placeholders::_1));

        goal_srv_ = this->create_service<Goal>("plan_path", std::bind(&Dijkstra::moving_to_position_callback, this, std::placeholders::_1, std::placeholders::_2));
    }

private:
    rclcpp::Subscription<Pose>::SharedPtr  pose_sub_;
    rclcpp::Subscription<Graph>::SharedPtr graph_sub_;
    rclcpp::Service<Goal>::SharedPtr goal_srv_;

    Graph graph_;
    bool graph_received_ = false;

    Pose starting_position_;
    bool starting_position_received_ = false;

    Goal::Request goal_position_;
    bool goal_position_received_ = false;

    struct Coordinate {
        int row;
        int col;

        bool operator==(const Coordinate& other) const {
            return row == other.row && col == other.col;
        }
    };

    struct QueueNode
    {
        int cost;
        Coordinate position;

        bool operator>(const QueueNode& other) const
        {
            return cost > other.cost;
        }
    };

    void pose_callback(const Pose::SharedPtr msg) {
        if (starting_position_received_) {
            RCLCPP_INFO(this->get_logger(), "We already got our starting Position!");
            return;
        }
        starting_position_ = *msg;
        starting_position_received_ = true;
        try_plan();
    }

    void map_graph_callback(const Graph::SharedPtr msg) {
        if (graph_received_) {
            RCLCPP_INFO(this->get_logger(), "We already got our graph!");
            return;
        }
        graph_ = *msg;
        graph_received_ = true;
        try_plan();
    }

    void move_to_position_callback(
        const Goal::Request::SharedPtr request,
        Goal::Response::SharedPtr response)
    {
        goal_position_ = *request;
        goal_position_received_ = true;
        try_plan();
        response->success = true;
    }
    
    void try_plan() {
        if (graph_received_ && starting_position_received_ && goal_position_received_)
            findShortestPath();
    }

    void findShortestPath() {
        if (!graph_received_ || !starting_position_received_ || !goal_position_received_) {
            RCLCPP_WARN(this->get_logger(), "Missing graph/start/goal information.");
            return;
        }

        if (graph_.rows.empty() || graph_.rows[0].nodes.empty()) {
            RCLCPP_ERROR(this->get_logger(), "Graph is empty!");
            return;
        }

        // Needed base structure and variables
        Coordinate start{
            starting_position_.row,
            starting_position_.column
        };

        Coordinate goal{
            goal_position_.row,
            goal_position_.column
        };

        int rows = graph_.rows.size();
        int cols = graph_.rows[0].nodes.size();

        std::vector<std::vector<int>> dist(rows, std::vector<int>(cols, INT_MAX));

        std::vector<std::vector<Coordinate>> previous(rows, std::vector<Coordinate>(cols, Coordinate{-1,-1}));

        std::priority_queue<QueueNode, std::vector<QueueNode>, std::greater<QueueNode>> pq;

        // Initialize
        dist[start.row][start.col] = 0;

        pq.push({0, start});

        // Main structure
        while (!pq.empty()) {
            QueueNode current = pq.top();
            pq.pop();

            Coordinate current_pos = current.position;

            int current_cost = current.cost;

            if (current_cost > dist[current_pos.row][current_pos.col]) {
                continue;
            }

            if (current_pos == goal) {
                break;
            }

            const auto& node = graph_.rows[current_pos.row].nodes[current_pos.col];

            for (const auto& edge : node.edges) {
                Coordinate neighbor{
                    edge.row,
                    edge.col
                };

                int new_cost = current_cost + edge.cost;

                if (new_cost < dist[neighbor.row][neighbor.col]) {
                    dist[neighbor.row][neighbor.col] = new_cost;

                    previous[neighbor.row][neighbor.col] = current_pos;

                    pq.push({
                        new_cost,
                        neighbor
                    });
                }
            }
        }

        // No path found exception
        if (dist[goal.row][goal.col] == INT_MAX) {
            RCLCPP_WARN(this->get_logger(), "No path found!");
            return;
        }

        // Reconstruct Path
        std::vector<Coordinate> path;

        Coordinate current = goal;

        int step = 0;
        while (!(current == start)) {
            path.push_back(current);
            current = previous[current.row][current.col];

            if (++step > rows * cols) {
                RCLCPP_ERROR(this->get_logger(), "Path reconstruction failed — cycle detected!");
                return;
            }
        }

        // Print path
        RCLCPP_INFO(this->get_logger(), "Shortest path cost = %d", dist[goal.row][goal.col]);

        for (const auto& p : path) {
            RCLCPP_INFO(
                this->get_logger(),
                "(%d,%d)",
                p.row,
                p.col
            );
        }
    }
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);

    auto node = std::make_shared<Dijkstra>();
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();

    rclcpp::shutdown();

    return 0;
}