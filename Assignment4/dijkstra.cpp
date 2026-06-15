#include "rclcpp/rclcpp.hpp"
#include <iostream>
#include <vector>
#include <queue>
#include <limits>
#include <algorithm>
#include <cmath>
#include <future>

#include "lilac_fundamentals/msg/map_graph.hpp"
#include "lilac_fundamentals/msg/pose.hpp"
#include "lilac_fundamentals/srv/move_to_position.hpp"
#include "lilac_fundamentals/srv/execute_plan.hpp"

#include "create_fundamentals/srv/play_song.hpp"
#include "create_fundamentals/srv/store_song.hpp"

using Graph = lilac_fundamentals::msg::MapGraph;
using Pose = lilac_fundamentals::msg::Pose;
using Goal = lilac_fundamentals::srv::MoveToPosition;
using ExecutePlanSrv = lilac_fundamentals::srv::ExecutePlan;
using PlaySong    = create_fundamentals::srv::PlaySong;
using StoreSong   = create_fundamentals::srv::StoreSong;


class Dijkstra : public rclcpp::Node {
public:
    Dijkstra() : Node("dijkstra") {
        pose_sub_ = this->create_subscription<Pose>("pose", 10, std::bind(&Dijkstra::pose_callback, this, std::placeholders::_1));

        graph_sub_ = this->create_subscription<Graph>("map_graph", 10, std::bind(&Dijkstra::map_graph_callback, this, std::placeholders::_1));

        // Separate callback group so the blocking wait in move_to_position_callback()
        // doesn't prevent the execute_plan response from being processed.
        //
        // We call localization's public "execute_plan" (NOT smooth_trajectory_node's
        // "drive_segment" directly): execute_plan takes Map-Frame absolute headings
        // (matching unitDirection()'s RIGHT/UP/LEFT/DOWN convention) and converts them
        // to smooth_trajectory_node's internal frame via plan_exec_belief_. Calling
        // drive_segment directly would skip that conversion, so the robot turns
        // relative to the wrong reference frame whenever it didn't start out facing
        // map-UP.
        drive_client_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        drive_client_ = this->create_client<ExecutePlanSrv>("execute_plan", rmw_qos_profile_services_default, drive_client_group_);
        play_song_client_    = this->create_client<PlaySong>("play_song");
        store_song_client_   = this->create_client<StoreSong>("store_song");

        goal_srv_ = this->create_service<Goal>("plan_path", std::bind(&Dijkstra::move_to_position_callback, this, std::placeholders::_1, std::placeholders::_2));
    }

private:
    rclcpp::Subscription<Pose>::SharedPtr  pose_sub_;
    rclcpp::Subscription<Graph>::SharedPtr graph_sub_;
    rclcpp::Service<Goal>::SharedPtr goal_srv_;

    rclcpp::CallbackGroup::SharedPtr drive_client_group_;
    rclcpp::Client<ExecutePlanSrv>::SharedPtr drive_client_;
    rclcpp::Client<PlaySong>::SharedPtr    play_song_client_;
    rclcpp::Client<StoreSong>::SharedPtr   store_song_client_;

    static constexpr uint8_t SONG_GOLD = 7;

    Graph graph_;
    bool graph_received_ = false;
    bool graph_silenced_ = false;

    Pose starting_position_;
    bool starting_position_received_ = false;

    struct Coordinate {
        int row;
        int col;

        bool operator==(const Coordinate& other) const {
            return row == other.row && col == other.col;
        }
    };

    struct QueueNode
    {
        double cost;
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
    }

    void map_graph_callback(const Graph::SharedPtr msg) {
        if (graph_received_) {
            if (!graph_silenced_) {
                RCLCPP_INFO(this->get_logger(), "We already got our graph!");
                graph_silenced_ = true;
            }
            return;
        }
        graph_ = *msg;
        graph_received_ = true;
    }

    // Absolute heading for moving from a cell to one of its direct neighbors,
    // using ExecutePlan.srv's RIGHT=0/UP=1/LEFT=2/DOWN=3 convention.
    int32_t unitDirection(const Coordinate& from, const Coordinate& to) const {
        if (to.row == from.row - 1 && to.col == from.col) return ExecutePlanSrv::Request::UP;
        if (to.row == from.row + 1 && to.col == from.col) return ExecutePlanSrv::Request::DOWN;
        if (to.row == from.row && to.col == from.col + 1) return ExecutePlanSrv::Request::RIGHT;
        if (to.row == from.row && to.col == from.col - 1) return ExecutePlanSrv::Request::LEFT;

        RCLCPP_ERROR(this->get_logger(), "Invalid unit step (%d,%d) -> (%d,%d)", from.row, from.col, to.row, to.col);
        return ExecutePlanSrv::Request::UP;
    }

    // Whether graph_ has a direct single-cell (cost == 1.0) edge from -> to.
    bool hasUnitEdge(const Coordinate& from, const Coordinate& to) const {
        for (const auto& edge : graph_.rows[from.row].nodes[from.col].edges) {
            if (edge.to_row == to.row && edge.to_col == to.col && std::abs(edge.cost - 1.0) < 1e-6) {
                return true;
            }
        }
        return false;
    }

    // Splits one path edge (possibly a multi-cell straight run or an L-shaped
    // 90deg-turn shortcut from map_graph_builder) into single-cell steps.
    std::vector<Coordinate> decomposeSegment(const Coordinate& from, const Coordinate& to) const {
        std::vector<Coordinate> steps;

        int drow = to.row - from.row;
        int dcol = to.col - from.col;

        if (dcol == 0 && drow != 0) {
            int dir = (drow > 0) ? 1 : -1;
            for (int r = from.row + dir; ; r += dir) {
                steps.push_back({r, from.col});
                if (r == to.row) break;
            }
        } else if (drow == 0 && dcol != 0) {
            int dir = (dcol > 0) ? 1 : -1;
            for (int c = from.col + dir; ; c += dir) {
                steps.push_back({from.row, c});
                if (c == to.col) break;
            }
        } else {
            // L-shaped edge: one row-step + one col-step, order not encoded in
            // the graph. Pick whichever intermediate cell is actually connected
            // by real single-cell edges.
            Coordinate via_row_first{to.row, from.col};

            if (hasUnitEdge(from, via_row_first) && hasUnitEdge(via_row_first, to)) {
                steps.push_back(via_row_first);
            } else {
                steps.push_back({from.row, to.col});
            }
            steps.push_back(to);
        }

        return steps;
    }

    // Translates a node path (start -> ... -> goal) into single-cell
    // absolute-heading (Map-Frame) moves for execute_plan's ExecutePlan.srv.
    std::vector<int32_t> pathToPlan(const std::vector<Coordinate>& path) const {
        std::vector<Coordinate> unit_path;
        unit_path.push_back(path.front());

        for (std::size_t i = 0; i + 1 < path.size(); ++i) {
            for (const Coordinate& step_pos : decomposeSegment(path[i], path[i + 1])) {
                unit_path.push_back(step_pos);
            }
        }

        std::vector<int32_t> plan;
        if (unit_path.size() > 1) {
            plan.reserve(unit_path.size() - 1);
        }

        for (std::size_t i = 0; i + 1 < unit_path.size(); ++i) {
            plan.push_back(unitDirection(unit_path[i], unit_path[i + 1]));
        }

        return plan;
    }

    void move_to_position_callback(const Goal::Request::SharedPtr request, Goal::Response::SharedPtr response) {
        if (!graph_received_ || !starting_position_received_) {
            RCLCPP_WARN(this->get_logger(), "Missing pose or map_graph — cannot plan yet.");
            response->success = false;
            return;
        }

        if (graph_.rows.empty() || graph_.rows[0].nodes.empty()) {
            RCLCPP_ERROR(this->get_logger(), "Graph is empty!");
            response->success = false;
            return;
        }

        Coordinate start{starting_position_.row, starting_position_.column};
        Coordinate goal{request->row, request->column};

        std::vector<Coordinate> path;
        if (!findShortestPath(start, goal, path)) {
            response->success = false;
            return;
        }

        std::vector<int32_t> plan = pathToPlan(path);
        RCLCPP_INFO(this->get_logger(), "Sending plan with %zu actions to execute_plan", plan.size());

        if (!drive_client_->wait_for_service(std::chrono::seconds(5))) {
            RCLCPP_ERROR(this->get_logger(), "execute_plan service not available!");
            response->success = false;
            return;
        }

        auto drive_request = std::make_shared<ExecutePlanSrv::Request>();
        drive_request->plan = plan;

        auto future = drive_client_->async_send_request(drive_request);
        while (future.wait_for(std::chrono::milliseconds(100)) != std::future_status::ready) {
            if (!rclcpp::ok()) {
                response->success = false;
                return;
            }
        }

        bool drive_success = future.get()->success;

        if (drive_success) {
            // Robot is now at the goal cell — keep our position belief in sync
            // for any subsequent /move_to_position calls.
            starting_position_.row = goal.row;
            starting_position_.column = goal.col;
        } else {
            RCLCPP_WARN(this->get_logger(), "execute_plan reported failure.");
        }

        response->success = drive_success;
        play_song(SONG_GOLD);
        drive_client_->wait_for_service(std::chrono::seconds(5));
    }

    bool findShortestPath(const Coordinate& start, const Coordinate& goal, std::vector<Coordinate>& path_out) {
        int rows = graph_.rows.size();
        int cols = graph_.rows[0].nodes.size();

        std::vector<std::vector<double>> dist(rows, std::vector<double>(cols, std::numeric_limits<double>::max()));

        std::vector<std::vector<Coordinate>> previous(rows, std::vector<Coordinate>(cols, Coordinate{-1,-1}));

        std::priority_queue<QueueNode, std::vector<QueueNode>, std::greater<QueueNode>> pq;

        // Initialize
        dist[start.row][start.col] = 0.0;

        pq.push({0.0, start});

        // Main structure
        while (!pq.empty()) {
            QueueNode current = pq.top();
            pq.pop();

            Coordinate current_pos = current.position;

            double current_cost = current.cost;

            if (current_cost > dist[current_pos.row][current_pos.col]) {
                continue;
            }

            if (current_pos == goal) {
                break;
            }

            const auto& node = graph_.rows[current_pos.row].nodes[current_pos.col];

            for (const auto& edge : node.edges) {
                Coordinate neighbor{
                    edge.to_row,
                    edge.to_col
                };

                double new_cost = current_cost + edge.cost;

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

        // No path found
        if (dist[goal.row][goal.col] == std::numeric_limits<double>::max()) {
            RCLCPP_WARN(this->get_logger(), "No path found!");
            return false;
        }

        // Reconstruct path as goal -> ... -> (start+1)
        std::vector<Coordinate> path;

        Coordinate current = goal;

        int step = 0;
        while (!(current == start)) {
            path.push_back(current);
            current = previous[current.row][current.col];

            if (++step > rows * cols) {
                RCLCPP_ERROR(this->get_logger(), "Path reconstruction failed — cycle detected!");
                return false;
            }
        }

        // Bring into execution order: start -> ... -> goal
        std::reverse(path.begin(), path.end());
        path.insert(path.begin(), start);

        RCLCPP_INFO(this->get_logger(), "Shortest path cost = %.2f", dist[goal.row][goal.col]);

        for (const auto& p : path) {
            RCLCPP_INFO(
                this->get_logger(),
                "(%d,%d)",
                p.row,
                p.col
            );
        }

        path_out = std::move(path);
        return true;
    }

        // ----Sounds----
    void store_sounds()
    {
        if (!store_song_client_->wait_for_service(std::chrono::seconds(2))) {
            RCLCPP_WARN(this->get_logger(), "store_song unavailable; sounds disabled");
            return;
        }

        // existing sounds
        ...

        // -----------------------------
        // Elevator meme / lobby jazz
        // ~5 seconds (simple loop)
        // -----------------------------
        auto elevator = std::make_shared<StoreSong::Request>();
        elevator->number = SONG_GOLD;
        elevator->song = {
            60, 10,   // C
            64, 10,   // E
            67, 10,   // G
            71, 10,   // B
            67, 10,   // G
            64, 10,   // E
            60, 20,   // C (hold)

            62, 10,   // D
            65, 10,   // F
            69, 10,   // A
            65, 10,   // F
            62, 10,   // D
            60, 20    // C end
        };

        store_song_client_->async_send_request(elevator);
    }

    void play_song(uint8_t number) {
        if (!play_song_client_->wait_for_service(std::chrono::milliseconds(200))) return;
        auto req = std::make_shared<PlaySong::Request>();
        req->number = number;
        play_song_client_->async_send_request(req);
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
