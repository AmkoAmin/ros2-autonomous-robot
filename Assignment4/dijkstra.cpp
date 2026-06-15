#include "rclcpp/rclcpp.hpp"
#include <iostream>
#include <vector>
#include <queue>
#include <limits>
#include <algorithm>
#include <cmath>
#include <future>
#include <thread>
#include <atomic>

#include "std_msgs/msg/int32_multi_array.hpp"
#include "lilac_fundamentals/msg/map_graph.hpp"
#include "lilac_fundamentals/msg/pose.hpp"
#include "lilac_fundamentals/srv/move_to_position.hpp"
#include "lilac_fundamentals/srv/execute_plan.hpp"


using Graph = lilac_fundamentals::msg::MapGraph;
using Pose = lilac_fundamentals::msg::Pose;
using Goal = lilac_fundamentals::srv::MoveToPosition;
using ExecutePlanSrv = lilac_fundamentals::srv::ExecutePlan;
using Int32MultiArray = std_msgs::msg::Int32MultiArray;

static constexpr double INF = std::numeric_limits<double>::max();

class Dijkstra : public rclcpp::Node {
public:
    Dijkstra() : Node("dijkstra") {
        // Whether the autonomous gold-collection run should start on its own
        // once pose + graph + gold + pickup have all arrived.
        run_challenge_ = this->declare_parameter<bool>("run_challenge", true);

        pose_sub_ = this->create_subscription<Pose>("pose", 10, std::bind(&Dijkstra::pose_callback, this, std::placeholders::_1));

        graph_sub_ = this->create_subscription<Graph>("map_graph", 10, std::bind(&Dijkstra::map_graph_callback, this, std::placeholders::_1));

        // Gold locations + pickup sites are published just like the map
        // (publish_map.py): a node keeps republishing them, we latch the first
        // message and ignore the rest. Flat [row,col,row,col,...] layout.
        gold_sub_ = this->create_subscription<Int32MultiArray>("gold", 10, std::bind(&Dijkstra::gold_callback, this, std::placeholders::_1));
        pickup_sub_ = this->create_subscription<Int32MultiArray>("pickup", 10, std::bind(&Dijkstra::pickup_callback, this, std::placeholders::_1));

        // Separate callback group so the blocking wait in executePath()
        // doesn't prevent the execute_plan response from being processed.
        //
        // We call localization_v2's public "execute_plan" (NOT smooth_trajectory_node's
        // "drive_segment" directly): execute_plan takes Map-Frame absolute headings
        // (matching unitDirection()'s RIGHT/UP/LEFT/DOWN convention) and converts them
        // to smooth_trajectory_node's internal frame via plan_exec_belief_. Calling
        // drive_segment directly would skip that conversion, so the robot turns
        // relative to the wrong reference frame whenever it didn't start out facing
        // map-UP.
        drive_client_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        drive_client_ = this->create_client<ExecutePlanSrv>("execute_plan", rmw_qos_profile_services_default, drive_client_group_);

        goal_srv_ = this->create_service<Goal>("plan_path", std::bind(&Dijkstra::move_to_position_callback, this, std::placeholders::_1, std::placeholders::_2));
    }

    ~Dijkstra() override {
        if (challenge_thread_.joinable()) {
            challenge_thread_.join();
        }
    }

private:
    rclcpp::Subscription<Pose>::SharedPtr  pose_sub_;
    rclcpp::Subscription<Graph>::SharedPtr graph_sub_;
    rclcpp::Subscription<Int32MultiArray>::SharedPtr gold_sub_;
    rclcpp::Subscription<Int32MultiArray>::SharedPtr pickup_sub_;
    rclcpp::Service<Goal>::SharedPtr goal_srv_;

    rclcpp::CallbackGroup::SharedPtr drive_client_group_;
    rclcpp::Client<ExecutePlanSrv>::SharedPtr drive_client_;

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

    // Challenge
    bool run_challenge_ = true;
    std::vector<Coordinate> gold_;
    std::vector<Coordinate> pickup_;
    bool gold_received_ = false;
    bool pickup_received_ = false;
    std::thread challenge_thread_;
    std::atomic<bool> challenge_started_{false};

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

        maybeStartChallenge();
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

        maybeStartChallenge();
    }

    // Flat [row,col,row,col,...] array -> coordinate list.
    std::vector<Coordinate> toCoordinates(const std::vector<int32_t>& data) const {
        std::vector<Coordinate> result;
        if (data.size() % 2 != 0) {
            RCLCPP_WARN(this->get_logger(), "Odd-length coordinate array — ignoring trailing value.");
        }
        for (std::size_t i = 0; i + 1 < data.size(); i += 2) {
            result.push_back({data[i], data[i + 1]});
        }
        return result;
    }

    void gold_callback(const Int32MultiArray::SharedPtr msg) {
        if (gold_received_) return;
        gold_ = toCoordinates(msg->data);
        gold_received_ = true;
        RCLCPP_INFO(this->get_logger(), "Received %zu gold locations.", gold_.size());

        maybeStartChallenge();
    }

    void pickup_callback(const Int32MultiArray::SharedPtr msg) {
        if (pickup_received_) return;
        pickup_ = toCoordinates(msg->data);
        pickup_received_ = true;
        RCLCPP_INFO(this->get_logger(), "Received %zu pickup sites.", pickup_.size());

        maybeStartChallenge();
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

    // ---- Task 1: single /move_to_position service ----------------------------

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

        Coordinate goal{request->row, request->column};
        response->success = driveTo(goal);
    }

    // ---- Dijkstra core -------------------------------------------------------

    // Single-source shortest paths from `start` over the whole graph.
    // Fills `dist` (cost to every cell, INF if unreachable) and `previous`
    // (predecessor cell on the shortest path, {-1,-1} if none).
    void dijkstraFrom(const Coordinate& start,
                      std::vector<std::vector<double>>& dist,
                      std::vector<std::vector<Coordinate>>& previous) const {
        int rows = graph_.rows.size();
        int cols = graph_.rows[0].nodes.size();

        dist.assign(rows, std::vector<double>(cols, INF));
        previous.assign(rows, std::vector<Coordinate>(cols, Coordinate{-1, -1}));

        std::priority_queue<QueueNode, std::vector<QueueNode>, std::greater<QueueNode>> pq;

        dist[start.row][start.col] = 0.0;
        pq.push({0.0, start});

        while (!pq.empty()) {
            QueueNode current = pq.top();
            pq.pop();

            Coordinate current_pos = current.position;
            double current_cost = current.cost;

            if (current_cost > dist[current_pos.row][current_pos.col]) {
                continue;
            }

            const auto& node = graph_.rows[current_pos.row].nodes[current_pos.col];

            for (const auto& edge : node.edges) {
                Coordinate neighbor{edge.to_row, edge.to_col};
                double new_cost = current_cost + edge.cost;

                if (new_cost < dist[neighbor.row][neighbor.col]) {
                    dist[neighbor.row][neighbor.col] = new_cost;
                    previous[neighbor.row][neighbor.col] = current_pos;
                    pq.push({new_cost, neighbor});
                }
            }
        }
    }

    // Rebuilds the path start -> ... -> goal from a `previous` table.
    // Returns false if goal is unreachable.
    bool reconstructPath(const Coordinate& start, const Coordinate& goal,
                         const std::vector<std::vector<Coordinate>>& previous,
                         const std::vector<std::vector<double>>& dist,
                         std::vector<Coordinate>& path_out) const {
        if (dist[goal.row][goal.col] == INF) {
            return false;
        }

        std::vector<Coordinate> path;
        Coordinate current = goal;

        int rows = graph_.rows.size();
        int cols = graph_.rows[0].nodes.size();
        int step = 0;

        while (!(current == start)) {
            path.push_back(current);
            current = previous[current.row][current.col];

            if (current.row < 0 || ++step > rows * cols) {
                RCLCPP_ERROR(this->get_logger(), "Path reconstruction failed!");
                return false;
            }
        }

        std::reverse(path.begin(), path.end());
        path.insert(path.begin(), start);

        path_out = std::move(path);
        return true;
    }

    // ---- Driving -------------------------------------------------------------

    // Plan + execute a path. Blocks until execute_plan answers. On success the
    // position belief is advanced to the path's last cell. Empty / single-cell
    // paths are a no-op success ("already there").
    bool executePath(const std::vector<Coordinate>& path) {
        std::vector<int32_t> plan = pathToPlan(path);
        if (plan.empty()) {
            return true;  // already at the target cell
        }

        RCLCPP_INFO(this->get_logger(), "Sending plan with %zu actions to execute_plan", plan.size());

        if (!drive_client_->wait_for_service(std::chrono::seconds(5))) {
            RCLCPP_ERROR(this->get_logger(), "execute_plan service not available!");
            return false;
        }

        auto drive_request = std::make_shared<ExecutePlanSrv::Request>();
        drive_request->plan = plan;

        auto future = drive_client_->async_send_request(drive_request);
        while (future.wait_for(std::chrono::milliseconds(100)) != std::future_status::ready) {
            if (!rclcpp::ok()) {
                return false;
            }
        }

        bool drive_success = future.get()->success;

        if (drive_success) {
            // Robot is now at the path's last cell — keep our belief in sync.
            const Coordinate& end = path.back();
            starting_position_.row = end.row;
            starting_position_.column = end.col;
        } else {
            RCLCPP_WARN(this->get_logger(), "execute_plan reported failure.");
        }

        return drive_success;
    }

    // Plan from the current belief to `goal` and drive there.
    bool driveTo(const Coordinate& goal) {
        Coordinate start{starting_position_.row, starting_position_.column};

        std::vector<std::vector<double>> dist;
        std::vector<std::vector<Coordinate>> previous;
        dijkstraFrom(start, dist, previous);

        std::vector<Coordinate> path;
        if (!reconstructPath(start, goal, previous, dist, path)) {
            RCLCPP_WARN(this->get_logger(), "No path to (%d,%d)!", goal.row, goal.col);
            return false;
        }

        logPath(path, dist[goal.row][goal.col]);
        return executePath(path);
    }

    void logPath(const std::vector<Coordinate>& path, double cost) const {
        RCLCPP_INFO(this->get_logger(), "Shortest path cost = %.2f", cost);
        for (const auto& p : path) {
            RCLCPP_INFO(this->get_logger(), "(%d,%d)", p.row, p.col);
        }
    }

    // ---- Task 2: challenge dry-run ------------------------------------------

    // Out of `targets`, picks the one with the smallest Dijkstra cost from the
    // current belief and drives there. Returns the index of the chosen target,
    // or -1 if none reachable / drive failed.
    int driveToNearest(const std::vector<Coordinate>& targets) {
        Coordinate start{starting_position_.row, starting_position_.column};

        std::vector<std::vector<double>> dist;
        std::vector<std::vector<Coordinate>> previous;
        dijkstraFrom(start, dist, previous);

        int best = -1;
        double best_cost = INF;
        for (std::size_t i = 0; i < targets.size(); ++i) {
            double c = dist[targets[i].row][targets[i].col];
            if (c < best_cost) {
                best_cost = c;
                best = static_cast<int>(i);
            }
        }

        if (best < 0) {
            RCLCPP_ERROR(this->get_logger(), "None of the %zu targets are reachable!", targets.size());
            return -1;
        }

        std::vector<Coordinate> path;
        if (!reconstructPath(start, targets[best], previous, dist, path)) {
            return -1;
        }

        RCLCPP_INFO(this->get_logger(), "Nearest target: (%d,%d) at cost %.2f",
                    targets[best].row, targets[best].col, best_cost);
        logPath(path, best_cost);

        if (!executePath(path)) {
            return -1;
        }
        return best;
    }

    void maybeStartChallenge() {
        if (!run_challenge_) return;
        if (!graph_received_ || !starting_position_received_ ||
            !gold_received_ || !pickup_received_) {
            return;  // not all inputs in yet
        }
        if (challenge_started_.exchange(true)) return;  // run only once

        // Blocking work (synchronous waits on execute_plan) must not run inside
        // a subscription callback, so hand it off to its own thread. The drive
        // client lives in a separate callback group, so the MultiThreadedExecutor
        // can still service its response while this thread blocks.
        challenge_thread_ = std::thread(&Dijkstra::runChallenge, this);
    }

    // Greedy nearest-neighbour collection: repeatedly drive to the closest
    // remaining gold (by shortest-path cost from the current cell) until all
    // gold is collected, then drive to the nearest pickup site.
    void runChallenge() {
        RCLCPP_INFO(this->get_logger(), "=== Challenge dry-run starting ===");

        std::vector<Coordinate> gold = gold_;
        const std::vector<Coordinate>& pickups = pickup_;

        RCLCPP_INFO(this->get_logger(), "%zu gold locations, %zu pickup sites.",
                    gold.size(), pickups.size());

        if (gold.empty()) {
            RCLCPP_WARN(this->get_logger(), "No gold locations — nothing to collect.");
        }

        int collected = 0;
        while (!gold.empty() && rclcpp::ok()) {
            int idx = driveToNearest(gold);
            if (idx < 0) {
                RCLCPP_ERROR(this->get_logger(), "Failed to reach a gold location — aborting challenge.");
                return;
            }
            RCLCPP_INFO(this->get_logger(), "Collected gold at (%d,%d). %zu remaining.",
                        gold[idx].row, gold[idx].col, gold.size() - 1);
            gold.erase(gold.begin() + idx);
            ++collected;
        }

        RCLCPP_INFO(this->get_logger(), "All %d gold pieces collected.", collected);

        if (pickups.empty()) {
            RCLCPP_WARN(this->get_logger(), "No pickup sites — challenge ends here.");
            return;
        }

        int pidx = driveToNearest(pickups);
        if (pidx < 0) {
            RCLCPP_ERROR(this->get_logger(), "Failed to reach a pickup site.");
            return;
        }

        RCLCPP_INFO(this->get_logger(), "Arrived at nearest pickup (%d,%d). Challenge complete.",
                    pickups[pidx].row, pickups[pidx].col);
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
