#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <set>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"

#include "lilac_fundamentals/msg/grid.hpp"
#include "lilac_fundamentals/msg/cell.hpp"
#include "lilac_fundamentals/msg/pose.hpp"
#include "lilac_fundamentals/srv/execute_plan.hpp"

#include "create_fundamentals/srv/diff_drive.hpp"
#include "create_fundamentals/srv/play_song.hpp"
#include "create_fundamentals/srv/store_song.hpp"

using Grid        = lilac_fundamentals::msg::Grid;
using Cell        = lilac_fundamentals::msg::Cell;
using Pose        = lilac_fundamentals::msg::Pose;
using ExecutePlan = lilac_fundamentals::srv::ExecutePlan;
using DiffDrive   = create_fundamentals::srv::DiffDrive;
using PlaySong    = create_fundamentals::srv::PlaySong;
using StoreSong   = create_fundamentals::srv::StoreSong;

class LocalizationNode : public rclcpp::Node {
    public:
        LocalizationNode() : Node("localization") {
            map_sub_  = this->create_subscription<Grid>(
                "map",  1, std::bind(&LocalizationNode::map_callback,  this, std::placeholders::_1));
            cell_sub_ = this->create_subscription<Cell>(
                "Cell", 1, std::bind(&LocalizationNode::cell_callback, this, std::placeholders::_1));

            pose_pub_         = this->create_publisher<Pose>("pose", 1);
            measure_req_pub_  = this->create_publisher<std_msgs::msg::Bool>("measure_cell_request", 1);

            execute_plan_client_ = this->create_client<ExecutePlan>("execute_plan");
            diff_drive_client_   = this->create_client<DiffDrive>("diff_drive");
            play_song_client_    = this->create_client<PlaySong>("play_song");
            store_song_client_   = this->create_client<StoreSong>("store_song");

            init_timer_ = this->create_wall_timer(std::chrono::seconds(1), [this]() {
                init_timer_->cancel();
                store_sounds();
                request_cell_measurement();
            });
        }

    private:
        enum class Mode { GLOBAL_LOCALIZATION, LOCALIZED };

        struct Candidate {
            int row;
            int col;
            int heading;    // map frame: RIGHT=0, UP=1, LEFT=2, DOWN=3
        };

        rclcpp::Subscription<Grid>::SharedPtr map_sub_;
        rclcpp::Subscription<Cell>::SharedPtr cell_sub_;
        rclcpp::Publisher<Pose>::SharedPtr pose_pub_;
        rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr measure_req_pub_;

        rclcpp::Client<ExecutePlan>::SharedPtr execute_plan_client_;
        rclcpp::Client<DiffDrive>::SharedPtr   diff_drive_client_;
        rclcpp::Client<PlaySong>::SharedPtr    play_song_client_;
        rclcpp::Client<StoreSong>::SharedPtr   store_song_client_;
        rclcpp::TimerBase::SharedPtr init_timer_;

        static constexpr uint8_t SONG_LOCALIZED = 0;
        static constexpr uint8_t SONG_LOST      = 1;

        Mode mode_ = Mode::GLOBAL_LOCALIZATION;

        Grid latest_map_;
        bool map_received_         = false;
        bool map_silenced_         = false;
        Cell current_cell_;
        bool cell_received_        = false;

        // plan_executor starts with current_direction_=1 (UP). We mirror it so we can
        // compute the absolute direction we need to send for a given relative turn.
        int plan_exec_belief_ = 1;

        // Relative turn (quarters CCW) applied during the most recent move.
        int last_relative_turn_ = 0;
        bool first_move_done_ = false;

        std::vector<int32_t> path_;
        std::vector<Candidate> candidates_;

        // ----Subscriptions----
        void map_callback(const Grid::SharedPtr msg) {
            if (map_received_) {
                if (!map_silenced_) {
                    RCLCPP_INFO(this->get_logger(), "Map already received; silencing further updates.");
                    map_silenced_ = true;
                }
                return;
            }
            latest_map_ = *msg;
            map_received_ = true;
            RCLCPP_INFO(this->get_logger(), "Map received (%zu rows).", latest_map_.rows.size());

            if (!first_move_done_ && mode_ == Mode::GLOBAL_LOCALIZATION) {
                RCLCPP_INFO(this->get_logger(), "Map arrived after first cell; re-triggering measurement.");
                request_cell_measurement();
            }
        }

        void cell_callback(const Cell::SharedPtr msg) {
            if (cell_received_) return;
            current_cell_ = *msg;
            cell_received_ = true;
            localization();
        }

        // ----Frame conversion----
        // Convert a robot-frame wall label (TOP/RIGHT/BOTTOM/LEFT) into the
        // corresponding map-frame label given a robot heading h.
        static int robot_to_map_label(int robot_lbl, int h) {
            return (h + robot_lbl - 1 + 4) % 4;
        }

        std::pair<int,int> direction_to_index(int32_t dir) {
            switch (dir) {
                case Cell::TOP:    return {-1,  0};
                case Cell::RIGHT:  return { 0, +1};
                case Cell::BOTTOM: return {+1,  0};
                case Cell::LEFT:   return { 0, -1};
                default:           return { 0,  0};
            }
        }

        // ----Cell matching----
        // observed walls are in robot frame; map walls are in map frame.
        // We accept the match if every observed wall corresponds to a map wall,
        // and any map wall not seen lies in the back direction (back=Unknown is OK).
        bool cell_matches(const std::vector<int32_t>& obs_walls, int h,
                          const std::vector<int32_t>& map_walls) {
            std::set<int> obs_in_map;
            for (int w : obs_walls) obs_in_map.insert(robot_to_map_label(w, h));
            std::set<int> mw(map_walls.begin(), map_walls.end());

            for (int w : obs_in_map) {
                if (!mw.count(w)) return false;
            }
            const int back_in_map = (h + 2) % 4;  // robot BOTTOM -> map (h+2)%4
            for (int w : mw) {
                if (!obs_in_map.count(w) && w != back_in_map) return false;
            }
            return true;
        }

        // ----Localization helpers----
        void firstCell() {
            candidates_.clear();
            int rows = static_cast<int>(latest_map_.rows.size());
            int cols = static_cast<int>(latest_map_.rows[0].cells.size());

            for (int r = 0; r < rows; r++) {
                for (int c = 0; c < cols; c++) {
                    auto& mw = latest_map_.rows[r].cells[c].walls;
                    for (int h = 0; h < 4; h++) {
                        if (cell_matches(current_cell_.walls, h, mw)) {
                            candidates_.push_back({r, c, h});
                        }
                    }
                }
            }
            RCLCPP_INFO(this->get_logger(), "First cell: %zu candidates", candidates_.size());
        }

        void update_candidates() {
            const int rt = last_relative_turn_;
            int rows = static_cast<int>(latest_map_.rows.size());
            int cols = static_cast<int>(latest_map_.rows[0].cells.size());

            std::vector<Candidate> surviving;
            for (auto& c : candidates_) {
                int new_h = (c.heading + rt) % 4;
                auto [di, dj] = direction_to_index(new_h);
                int new_r = c.row + di;
                int new_c = c.col + dj;
                if (new_r < 0 || new_r >= rows || new_c < 0 || new_c >= cols) continue;

                auto& pre_walls = latest_map_.rows[c.row].cells[c.col].walls;
                if (std::find(pre_walls.begin(), pre_walls.end(), new_h) != pre_walls.end()) {
                    continue;  // candidate's hypothesis says we'd have driven through a wall
                }

                auto& new_walls = latest_map_.rows[new_r].cells[new_c].walls;
                if (cell_matches(current_cell_.walls, new_h, new_walls)) {
                    surviving.push_back({new_r, new_c, new_h});
                }
            }
            candidates_ = surviving;
            RCLCPP_INFO(this->get_logger(), "After move: %zu candidate(s) remain", candidates_.size());
        }

        // Pick a relative turn (quarters CCW) corresponding to a robot-frame
        // direction that is free in the observation and lands inside the map for
        // the leading candidate. Returns -1 if no move is possible.
        int choose_relative_turn() {
            if (candidates_.empty()) return -1;
            std::set<int> obs(current_cell_.walls.begin(), current_cell_.walls.end());
            int rows = static_cast<int>(latest_map_.rows.size());
            int cols = static_cast<int>(latest_map_.rows[0].cells.size());

            // Preference order in robot frame: forward, right, left, back.
            for (int d_robot : {1, 0, 2, 3}) {
                if (obs.count(d_robot)) continue;  // wall directly in this direction
                int rt = (d_robot - 1 + 4) % 4;    // quarter turns CCW
                int new_h = (candidates_[0].heading + rt) % 4;
                auto [di, dj] = direction_to_index(new_h);
                int nr = candidates_[0].row + di;
                int nc = candidates_[0].col + dj;
                if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
                return rt;
            }
            return -1;
        }

        // ----Movement orchestration----
        void send_move(int relative_turn) {
            int d_map = (plan_exec_belief_ + relative_turn) % 4;
            last_relative_turn_ = relative_turn;
            plan_exec_belief_ = d_map;
            first_move_done_ = true;
            path_.push_back(d_map);

            if (!execute_plan_client_->wait_for_service(std::chrono::seconds(1))) {
                RCLCPP_WARN(this->get_logger(), "execute_plan service unavailable; skipping move");
                return;
            }

            auto req = std::make_shared<ExecutePlan::Request>();
            req->plan = {d_map};
            RCLCPP_INFO(this->get_logger(),
                "Requesting move: relative_turn=%d, d_map=%d (plan_exec_belief now %d)",
                relative_turn, d_map, plan_exec_belief_);

            execute_plan_client_->async_send_request(req,
                [this](rclcpp::Client<ExecutePlan>::SharedFuture future) {
                    auto res = future.get();
                    if (!res->success) {
                        RCLCPP_WARN(this->get_logger(), "execute_plan failed (path blocked) – treating as lost");
                        on_lost();
                        return;
                    }
                    RCLCPP_INFO(this->get_logger(), "Move complete – requesting next cell measurement");
                    request_cell_measurement();
                });
        }

        void request_cell_measurement() {
            std_msgs::msg::Bool msg;
            msg.data = false;
            measure_req_pub_->publish(msg);
        }

        void stop_motors() {
            if (!diff_drive_client_->wait_for_service(std::chrono::milliseconds(200))) return;
            auto req = std::make_shared<DiffDrive::Request>();
            req->left  = 0.0f;
            req->right = 0.0f;
            diff_drive_client_->async_send_request(req);
        }

        // ----Sounds----
        void store_sounds() {
            if (!store_song_client_->wait_for_service(std::chrono::seconds(2))) {
                RCLCPP_WARN(this->get_logger(), "store_song unavailable; sounds disabled");
                return;
            }
            auto localized = std::make_shared<StoreSong::Request>();
            localized->number = SONG_LOCALIZED;
            localized->song   = {60, 16, 64, 16, 67, 32};
            store_song_client_->async_send_request(localized);

            auto lost = std::make_shared<StoreSong::Request>();
            lost->number = SONG_LOST;
            lost->song   = {72, 16, 66, 16, 60, 32};
            store_song_client_->async_send_request(lost);
        }

        void play_song(uint8_t number) {
            if (!play_song_client_->wait_for_service(std::chrono::milliseconds(200))) return;
            auto req = std::make_shared<PlaySong::Request>();
            req->number = number;
            play_song_client_->async_send_request(req);
        }

        // ----Lost handling----
        void on_lost() {
            RCLCPP_WARN(this->get_logger(), "Lost – resetting localization state");
            stop_motors();
            play_song(SONG_LOST);
            path_.clear();
            candidates_.clear();
            first_move_done_ = false;
            last_relative_turn_ = 0;
            mode_ = Mode::GLOBAL_LOCALIZATION;
            request_cell_measurement();
        }

        // ----Main Localization----
        void localization() {
            if (!map_received_) {
                RCLCPP_INFO(this->get_logger(), "Without a map I can't do nothing :(");
                cell_received_ = false;
                return;
            }

            if (!first_move_done_) {
                RCLCPP_INFO(this->get_logger(), "First cell received!");
                firstCell();
            } else {
                update_candidates();
            }

            cell_received_ = false;

            if (candidates_.empty()) {
                on_lost();
                return;
            }

            if (candidates_.size() == 1) {
                RCLCPP_INFO(this->get_logger(),
                    "Localized! row=%d col=%d heading=%d",
                    candidates_[0].row, candidates_[0].col, candidates_[0].heading);
                stop_motors();
                publish_pose();
                play_song(SONG_LOCALIZED);
                mode_ = Mode::LOCALIZED;
                return;
            }

            int rt = choose_relative_turn();
            if (rt == -1) {
                RCLCPP_WARN(this->get_logger(), "Dead end – cannot move anywhere!");
                return;
            }
            send_move(rt);
        }

        void publish_pose() {
            if (candidates_.size() != 1) return;
            auto& c = candidates_[0];
            Pose pose;
            pose.row         = c.row;
            pose.column      = c.col;
            pose.orientation = c.heading;
            pose_pub_->publish(pose);
            RCLCPP_INFO(this->get_logger(),
                "Pose published: row=%d col=%d orientation=%d",
                pose.row, pose.column, pose.orientation);
        }
};

int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);

    auto node = std::make_shared<LocalizationNode>();
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();

    rclcpp::shutdown();
    return 0;
}
