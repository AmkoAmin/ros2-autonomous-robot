#include <cstdlib>
#include <chrono>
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

using Grid = lilac_fundamentals::msg::Grid;
using Cell = lilac_fundamentals::msg::Cell;
using Pose = lilac_fundamentals::msg::Pose;
using ExecutePlan = lilac_fundamentals::srv::ExecutePlan;
using DiffDrive   = create_fundamentals::srv::DiffDrive;
using PlaySong    = create_fundamentals::srv::PlaySong;
using StoreSong   = create_fundamentals::srv::StoreSong;

class LocalizationNode : public rclcpp::Node {
    public:
        LocalizationNode() : Node("localization") {
            map_sub_ = this->create_subscription<Grid>("map", 1, std::bind(&LocalizationNode::map_callback, this, std::placeholders::_1));
            cell_sub_ = this->create_subscription<Cell>("Cell", 1, std::bind(&LocalizationNode::cell_callback, this, std::placeholders::_1));
            pose_pub_ = this->create_publisher<Pose>("pose", 1);
            
            measure_req_pub_  = this->create_publisher<std_msgs::msg::Bool>("measure_cell_request", 1);

            execute_plan_client_ = this->create_client<ExecutePlan>("execute_plan");
            diff_drive_client_   = this->create_client<DiffDrive>("diff_drive");
            play_song_client_    = this->create_client<PlaySong>("play_song");
            store_song_client_   = this->create_client<StoreSong>("store_song");


            // Defer song registration + first measurement until the executor is spinning.
            init_timer_ = this->create_wall_timer(std::chrono::seconds(1), [this]() {
                init_timer_->cancel();
                store_sounds();
                request_cell_measurement();
            });
        };

    private:
        enum class Mode { GLOBAL_LOCALIZATION, LOCALIZED };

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
        bool map_received_ = false;
        Cell current_cell_;
        bool cell_received_ = false;

        int32_t last_move_direction_ = -1;
        std::vector<int32_t> path_;

        struct Candidate {
            int rotation;
            int row;
            int col;
        };
        std::vector<Candidate> candidates_;

        std::vector<std::vector<std::vector<std::vector<int32_t>>>> rotated_maze_;

        void map_callback(const Grid::SharedPtr msg) {
            if (map_received_) {
                return;
            }
            latest_map_ = *msg;
            map_received_ = true;
            rotate_maze();
            RCLCPP_INFO(this->get_logger(), "Map received, built 4 rotated copies.");
        }

        // TODO: Clear out the confusion about communication between localizer, movement and cell detector
        void cell_callback(const Cell::SharedPtr msg) {
            if (cell_received_) {
                RCLCPP_INFO(this->get_logger(), "Already working on current cell...");
                return;
            }
            if (mode_ == Mode::LOCALIZED) return;
            current_cell_ = *msg;
            cell_received_ = true;
            if (!path_.empty()) {
                translate_observed_cell();
            }
            RCLCPP_INFO(this->get_logger(),
                "RAW CELL WALLS:");
            for (auto w : msg->walls) {
                RCLCPP_INFO(this->get_logger(), "  w = %d", w);
            }
            localization();
        }

        // ----Maze rotation----
        void rotate_90(const int index) {
            int rows = rotated_maze_[index].size();
            int cols = rotated_maze_[index][0].size();

            std::vector<std::vector<std::vector<int32_t>>> rotated(cols, std::vector<std::vector<int32_t>>(rows));

            for (int i = 0; i < rows; i++) {
                for (int j = 0; j < cols; j++) {
                    std::vector<int32_t> rotated_walls;
                    for (int32_t w : rotated_maze_[index][i][j]) {
                        rotated_walls.push_back((w - 1 + 4) % 4);
                    }
                    rotated[j][rows - 1 - i] = rotated_walls;
                }
            }

            rotated_maze_.push_back(rotated);
        }

        void rotate_maze() {
            if (latest_map_.rows.empty()) {
                RCLCPP_WARN(this->get_logger(), "Map is empty!");
                return;
            }

            int rows = latest_map_.rows.size();
            int cols = latest_map_.rows[0].cells.size();

            std::vector<std::vector<std::vector<int32_t>>> original(rows, std::vector<std::vector<int32_t>>(cols));
            rotated_maze_.clear();
            for (int i = 0; i < rows; i++) {
                for (int j = 0; j < cols; j++) {
                    original[i][j] = latest_map_.rows[i].cells[j].walls;
                }
            }
            rotated_maze_.push_back(original);

            for (int i = 0; i < 3; i++) {
                rotate_90(i);
            }

            print_rotated_maze();
        }

        void print_rotated_maze() const {
            RCLCPP_INFO(this->get_logger(), "========== ROTATED MAZE ==========");

            for (size_t r = 0; r < rotated_maze_.size(); r++) {
                RCLCPP_INFO(this->get_logger(), "----- Rotation %zu -----", r);

                for (size_t i = 0; i < rotated_maze_[r].size(); i++) {
                    std::string line;

                    for (size_t j = 0; j < rotated_maze_[r][i].size(); j++) {
                        const auto& cell = rotated_maze_[r][i][j];

                        line += "[";
                        for (size_t k = 0; k < cell.size(); k++) {
                            line += std::to_string(cell[k]);
                            if (k + 1 < cell.size()) line += ",";
                        }
                        line += "] ";
                    }

                    RCLCPP_INFO(this->get_logger(), "%s", line.c_str());
                }
            }

            RCLCPP_INFO(this->get_logger(), "==================================");
        }

        std::pair<int, int> index_to_original(int row, int col, int k) {
            int orig_rows = latest_map_.rows.size();
            int orig_cols = latest_map_.rows[0].cells.size();

            switch(k) {
                case 0: return {row, col};
                case 1: return {orig_rows - 1 - col, row};
                case 2: return {orig_rows - 1 - row, orig_cols - 1 - col};
                case 3: return {col, orig_cols - 1 - row};
                default: return {row, col};
            }
        }

        // ----Localization helpers----
        void translate_observed_cell() {
            std::vector<int32_t> translated;


            RCLCPP_INFO(this->get_logger(),
                "last_move_direction_ = %d",
                last_move_direction_);

            std::string walls_str = "Translated walls: ";

            for (auto w : current_cell_.walls) {
                walls_str += std::to_string(w) + " ";
            }

            RCLCPP_INFO(this->get_logger(), "%s", walls_str.c_str());

            for (auto w : current_cell_.walls) {
                translated.push_back((4 + w - 1 + last_move_direction_) % 4);
            }

            current_cell_.walls = translated;

            RCLCPP_INFO(this->get_logger(),
                "last_move_direction_ = %d",
                last_move_direction_);

            std::string walls_str2 = "Translated walls: ";

            for (auto w : current_cell_.walls) {
                walls_str2 += std::to_string(w) + " ";
            }

            RCLCPP_INFO(this->get_logger(), "%s", walls_str2.c_str());
        }

        std::pair<int,int> direction_to_index(int32_t dir) {
            switch (dir) {
                case Cell::TOP:    return {-1,  0};
                case Cell::RIGHT:  return { 0, +1};
                case Cell::BOTTOM: return {+1,  0};
                case Cell::LEFT:   return { 0, -1};
                default:     return { 0,  0};
            }
        }

        void first_cell() {
            std::set<int32_t> observed(current_cell_.walls.begin(), current_cell_.walls.end());
            candidates_.clear();

            for (int k = 0; k < rotated_maze_.size(); k++) {
                int rows = rotated_maze_[k].size();
                int cols = rotated_maze_[k][0].size();

                for (int i = 0; i < rows; i++) {
                    for (int j = 0; j < cols; j++) {
                        auto& rw = rotated_maze_[k][i][j];
                        std::set<int32_t> map_walls(rw.begin(), rw.end());
                        if (map_walls == observed) {
                            candidates_.push_back({k, i, j});
                        } else if (std::count(map_walls.begin(), map_walls.end(), 3) > 0) {
                            std::set<int32_t> without_bottom = map_walls;
                            without_bottom.erase(3);
                            if (without_bottom == observed) {
                                candidates_.push_back({k, i, j});
                            }
                        }
                    }
                }
            }
            RCLCPP_INFO(this->get_logger(), "First cell: %zu candidates", candidates_.size());
        }

        void print_candidates(const std::string& tag) const {
            RCLCPP_INFO(this->get_logger(), "---- %s: %zu candidates ----", tag.c_str(), candidates_.size());

            for (const auto& c : candidates_) {
                RCLCPP_INFO(this->get_logger(),
                    "candidate -> row=%d col=%d rotation=%d",
                    c.row, c.col, c.rotation);
            }
        }

        void print_wall_set(const std::string& name, const std::set<int32_t>& ws) const {
            std::string out = name + ": ";
            for (auto w : ws) {
                out += std::to_string(w) + " ";
            }
            RCLCPP_INFO(this->get_logger(), "%s", out.c_str());
        }

        void update_candidates() {
            std::set<int32_t> observed(current_cell_.walls.begin(), current_cell_.walls.end());
            auto [di, dj] = direction_to_index(last_move_direction_);

            std::vector<Candidate> surviving;
            for (auto& c : candidates_) {
                int ni = c.row + di;
                int nj = c.col + dj;

                if (ni < 0 || ni >= rotated_maze_[c.rotation].size() || nj < 0 || nj >= rotated_maze_[c.rotation][0].size())
                    continue;

                auto& rw = rotated_maze_[c.rotation][ni][nj];
                std::set<int32_t> map_walls(rw.begin(), rw.end());

                RCLCPP_INFO(this->get_logger(),
                    "Candidate (r=%d,c=%d,rot=%d)",
                    c.row, c.col, c.rotation);

                print_wall_set("MAP_WALLS", map_walls);
                print_wall_set("OBSERVED_WALLS", observed);

                if (map_walls == observed) {
                    surviving.push_back({c.rotation, ni, nj});
                    RCLCPP_INFO(this->get_logger(), "=> MATCH");
                } else {
                    RCLCPP_INFO(this->get_logger(), "=> NO MATCH");
                }
            }
            
            candidates_ = surviving;
            print_candidates("After update");
            RCLCPP_INFO(this->get_logger(), "After move: %zu candidate(s) remain", candidates_.size());
        }

        int32_t choose_move_direction() {
            std::set<int32_t> walls(current_cell_.walls.begin(), current_cell_.walls.end());
            int32_t check = -1;
            if (path_.empty()) {
                for (int32_t dir : {Cell::TOP, Cell::RIGHT, Cell::LEFT}) {
                    if (walls.find(dir) == walls.end()) {
                        return dir;
                        break;
                    }
                }
                return 3;
            }

            for (int32_t dir : {Cell::TOP, Cell::RIGHT, Cell::BOTTOM, Cell::LEFT}) {
                if (((Cell::BOTTOM -1 + last_move_direction_)%4) == dir) {
                    check = dir;
                    continue;
                }
                if (walls.find(dir) == walls.end()) {
                    check = dir;
                    break;
                }
            }
            RCLCPP_INFO(this->get_logger(), "Going this direction %d", check);
            return check;
        }

        void send_move(int32_t direction) {
            last_move_direction_ = direction;
            path_.push_back(direction);

            if (!execute_plan_client_->wait_for_service(std::chrono::seconds(1))) {
                RCLCPP_WARN(this->get_logger(), "execute_plan service unavailable; skipping move");
                return;
            }

            auto req = std::make_shared<ExecutePlan::Request>();
            req->plan = {direction};
            RCLCPP_INFO(this->get_logger(), "Requesting move in direction %d", direction);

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
            last_move_direction_ = -1;
            candidates_.clear();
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

            if (path_.empty()) {
                RCLCPP_INFO(this->get_logger(), "First cell received!");
                first_cell();
                print_candidates("After first cell");
            } else {
                update_candidates();
            }

            cell_received_ = false;

            if (candidates_.empty()) {
                RCLCPP_INFO(this->get_logger(), "Lost! Zero candidates.");
                on_lost();
                return;
            }

            if (candidates_.size() == 1) {
                RCLCPP_INFO(this->get_logger(), "Localized! Rotated-copy position: row=%d col=%d rotation=%d", candidates_[0].row, candidates_[0].col, candidates_[0].rotation);
                stop_motors();
                publish_pose();
                play_song(SONG_LOCALIZED);
                mode_ = Mode::LOCALIZED;
                return;

            }
            
            int32_t dir = choose_move_direction();
            if (dir == -1) {
                RCLCPP_WARN(this->get_logger(), "Dead end - cannot move anywhere!");
                return;
            }
            send_move(dir);
        }

        void publish_pose() {
            if (candidates_.size() != 1) return;

            auto& c = candidates_[0];
            auto [orig_row, orig_col] = index_to_original(c.row, c.col, c.rotation);

            Pose pose;
            pose.row = orig_row;
            pose.column = orig_col;
            pose.orientation = last_move_direction_;
            pose_pub_->publish(pose);

            RCLCPP_INFO(this->get_logger(), "Pose published: row=%d col=%d orientation=%d", pose.row, pose.column, pose.orientation);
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