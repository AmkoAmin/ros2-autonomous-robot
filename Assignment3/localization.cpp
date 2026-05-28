#include <cstdlib>
#include <set>
#include "rclcpp/rclcpp.hpp"
#include "lilac_fundamentals/msg/grid.hpp"
#include "lilac_fundamentals/msg/cell.hpp"
#include "lilac_fundamentals/msg/pose.hpp"

using Grid = lilac_fundamentals::msg::Grid;
using Cell = lilac_fundamentals::msg::Cell;
using Pose = lilac_fundamentals::msg::Pose;

class LocalizationNode : public rclcpp::Node {
    public:
        LocalizationNode() : Node("localization_node") {
            map_sub_ = this->create_subscription<Grid>("map", 1, std::bind(&LocalizationNode::map_callback, this, std::placeholders::_1));
            cell_sub_ = this->create_subscription<Cell>("Cell", 1, std::bind(&LocalizationNode::cell_callback, this, std::placeholders::_1));
            pose_pub_ = this->create_publisher<Pose>("pose", 1);
        };

    private:
    rclcpp::Subscription<Grid>::SharedPtr map_sub_;
    rclcpp::Subscription<Cell>::SharedPtr cell_sub_;
    rclcpp::Publisher<Pose>::SharedPtr pose_pub_;

    Grid latest_map_;
    bool map_received_ = false;
    Cell current_cell_;
    bool cell_received_ = false;

    int32_t last_move_direction_ = -1;
    std::vector<int32_t> path_;

    struct Candidate {
        int row;
        int col;
        int rotation;
    };
    std::vector<Candidate> candidates_;

    std::vector<std::vector<std::vector<std::vector<int32_t>>>> rotated_maze_;

    void map_callback(const Grid::SharedPtr msg) {
        if (map_received_) {
            RCLCPP_INFO(this->get_logger(), "Already received our map...");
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
        current_cell_ = *msg;
        cell_received_ = true;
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
                    rotated_walls.push_back((w + 1) % 4);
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
    }

    std::pair<int, int> index_to_original(int row, int col, int k) {
        int orig_rows = latest_map_.rows.size();
        int orig_cols = latest_map_.rows[0].size();

        switch(k) {
            case 0: return {row, col};
            case 1: return {orig_rows - 1 - col, row};
            case 2: return {orig_rows - 1 - row, orig_cols - 1 - col};
            case 3: return {col, orig_cols - 1 - row};
            default: return {row, col};
        }
    }

    int32_t rotation_to_orientation(int k) {
        return (k + 1) % 4;
    }

    // ----Localization helpers----
    std::pair<int,int> direction_to_index(int32_t dir) {
        switch (dir) {
            case TOP:    return {-1,  0};
            case RIGHT:  return { 0, +1};
            case BOTTOM: return {+1,  0};
            case LEFT:   return { 0, -1};
            default:     return { 0,  0};
        }
    }

    void firstCell() {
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
                    }
                }
            }
        }
        RCLCPP_INFO(this->get_logger(), "First cell: %zu candidates", candidates_.size());
    }

    void update_candidates() {
        std::set<int32_t> observed(current_cell_.walls.begin(), current_cell_.walls.end());
        auto [di, dj] = direction_to_delta(last_move_direction_);

        std::vector<Candidate> surviving;
        for (auto& c : candidates_) {
            int ni = c.row + di;
            int nj = c.col + dj;

            if (ni < 0 || ni >= rotated_maze_[c.rotation].size() || nj < 0 || nj > rotated_maze_[c.rotation][0].size())
                continue;

            auto& rw = rotated_maze_[c.rotation][ni][nj];
            std::set<int32_t> map_walls(rw.begin(), rw.end());
            if (map_walls == observed) {
                surviving.push_back({ni, nj, c.rotation});
            }
        }
        
        candidates_ = surviving;
        RCLCPP_INFO(this->get_logger(), "After move: %zu candidate(s) remain", candidates_.size();
    }

    int32_t choose_move_direction() {
        std::set<int32_t> walls(current_cell_.walls.begin(), current_cell_.walls.end());
        for (int32_t dir : {TOP, RIGHT, BOTTOM, LEFT}) {
            if (walls.find(dir) == walls.end())
                return dir;
        }
        return -1;
    }

    void send_move(int32_t direction) {
        last_move_direction_ = direction;
        // TODO: send move to wherever it is executed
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
            firstCell();
        } else {
            update_candidates();
        }

        // if (cell_received_) {
        //     if (visited_cells_.size() == 0) {

        //     } else {
        //         // TODO: Find way to combine the info received from two cells
        //         path
        //         RCLCPP_INFO(this->get_logger(), "We got more cells!");
        //     }
        //     visited_cells_.push_back(current_cell_);
        // } else {
        //     RCLCPP_INFO(this->get_logger(), "We have not yet recognized any new cells...");
        // }

        cell_received_ = false;
        if (candidates_.empty()) {
            RCLCPP_INFO(this->get_logger(), "Lost! Zero candidates.");
            return;
        }

        if (candidates_.size() == 1) {
            RCLCPP_INFO(this->get_logger(), "Localized! Rotated-copy position: row=%d col=%d rotation=%d", candidates_[0].row, candidates_[0].col, candidates_[0].rotation);
            publish_pose();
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
        auto [orig_row, orig_col] = rotated_to_original(c.row, c.col c.rotation);

        Pose pose;
        pose.row = orig_row;
        pose.column = orig_col;
        pose.orientation = rotation_to_orientation(c.rotation);
        pose_pub_->publish(pose);

        RCLCPP_INFO(this->get_logger(), "Pose published: row=%d col=%d orientation=%d", pose.row, pose.column, pose.orientation);
    }
};

int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);

    rclcpp::spin(std::make_shared<LocalizationNode>());

    rclcpp::shutdown();

    return 0;
}