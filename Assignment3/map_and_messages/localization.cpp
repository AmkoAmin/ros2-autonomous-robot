#include <cstdlib>
#include "rclcpp/rclcpp.hpp"
#include "lilac_fundamentals/msg/grid.hpp"
#include "lilac_fundamentals/msg/cell.hpp"

using Grid = lilac_fundamentals::msg::Grid;
using Cell = lilac_fundamentals::msg::Cell;

class LocalizationNode : public rclcpp::Node {
    public:
        LocalizationNode() {
            map_sub_ = this->create_subscription<Grid>("map", 1, std::bind(&LocalizationNode::map_callback, this, std::placeholders::_1));
            cell_sub_ = this->create_subscription<Cell>("Cell", 1, std::bind(&LocalizationNode::cell_callback, this, std::placeholders::_1));
        };
    private:
    rclcpp::Subscription<Grid>::SharedPtr map_sub_;
    rclcpp::Subscription<Cell>::SharedPtr cell_sub_;

    Grid latest_map_;
    bool map_received_ = false;
    Cell current_cell_;
    bool cell_received_ = false;

    bool parallel_ = false;
    std::vector<Cell> visited_cells_;
    std::vector<int[2]> possible_indices_;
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
        }
        latest_map_ = *msg;
        map_received_ = true;
        rotate_walls();
    }

    // Is this needed? How do I get the new cell after moving etc.?
    void cell_callback(const Cell::SharedPtr msg) {
        if (cell_received_) {
            RCLCPP_INFO(this->get_logger(), "Already working on current cell...");
        }
        current_cell_ = *msg;
        cell_received_ = true;
        localization();
    }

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

    void rotate_mazes() {
        if (latest_map_.rows.empty()) {
            RCLCPP_INFO(this->get_logger(), "Error: No map received");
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

    void twoWallCase(const Cell::SharedPtr cell) {
        int32_t wall1 = cell.walls[0];
        int32_t wall2 = cell.walls[1];
        if (((wall1 == 2 || wall1 == 0) && (wall2 == 2 || wall2 == 0)) || ((wall1 == 1 || wall1 == 3) && (wall2 == 1 || wall2 == 3))) {
            parallel_ = true;
        } else {
            parallel_ = false;
        }
    }

    void firstCell() {
        int rows = latest_map_.rows.size();
        int cols = latest_map_.rows[0].cells.size();

        std::set<int32_t> observed(current_cell_.walls.begin(), current_cell_.walls.end());

        candidates_.clear();

        // TODO: change it according to my new changes
        for (int k = 0; k < 4; k++) {
            for (int i = 0; i < rows; i++) {
                for (int j = 0; j < cols; j++) {
                    auto& rw = rotated_maze_[k][i][j];
                    std::set<int32_t> map_walls(rw.begin(), rw.end());
                    if (map_walls == observed) {
                        candidates_.push_back({i, j, k});
                    }
                }
            }
        }
        RCLCPP_INFO(this->get_logger(), "First cell: %zu candidates", candidates_.size());
    }

    void localization() {
        if (!map_received_) {
            RCLCPP_INFO(this->get_logger(), "Without a map I can't do nothing :(");
            return;
        }

        if (cell_received_) {
            if (visited_cells_.size() == 0) {
                RCLCPP_INFO(this->get_logger(), "We received our first Cell!");
                firstCell();
            } else {
                // TODO: Find way to combine the info received from two cells
                RCLCPP_INFO(this->get_logger(), "We got more cells!");
            }
            visited_cells_.push_back(current_cell_);
        } else {
            RCLCPP_INFO(this->get_logger(), "We have not yet recognized any new cells...");
        }

        if (candidates_.size() == 0) {
            RCLCPP_INFO(this->get_logger(), "Alert! We are lost!");
        }

        if (candidates_.size() == 1) {
            RCLCPP_INFO(this->get_logger(), "We know where we are!");
        }
    }
}

int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);

    rclcpp:spin(std::make_shared<LocalizationNode>());

    rclcpp::shutdown();

    return 0;
}