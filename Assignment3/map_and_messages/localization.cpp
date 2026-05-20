#include <cstdlib>
#include "rclcpp/rclcpp.hpp"
#include "lilac_fundamentals/msg/grid.hpp"
#include "lilac_fundamentals/msg/cell.hpp"

using Grid = lilac_fundamentals::msg::Grid;
using Cell = lilac_fundamentals::msg::Cell;

class LocalizationNode : public rclcpp::Node {
    public:
        LocalizationNode() {
            map_sub_ = this->create_subscription<Grid>("map", 1, std::bind(&YourNode::map_callback, this, std::placeholders::_1));
        };
    private:
    Grid latest_map_;
    bool map_received_ = false;
    Cell current_cell_;
    bool cell_received_ = false;

    bool parallel_ = false;
    std::vector<Cell> visited_cells_;
    std::vector<int[2]> possible_indices_;

    void map_callback(const Grid::SharedPtr msg) {
        if (map_received_) {
            RCLCPP_INFO(this->get_logger(), "Already received our map...");
        }
        latest_map_ = *msg;std::tuple<int, int>;
        map_received_ = true;
    }

    void cell_callback(const Cell::SharedPtr msg) {
        if (cell_received_) {
            RCLCPP_INFO(this->get_logger(), "Already working on current cell...");
        }
        current_cell_ = *msg;
        cell_received_ = true;
    }

    void twoWallCase(const Cell::SharedPtr cell) {
        char wall1 = cell.walls[0];
        char wall2 = cell.walls[1];
        if (((wall1 == "L" || wall1 == "R") && (wall2 == "L" || wall2 == "R")) || ((wall1 == "T" || wall1 == "B") && (wall2 == "T" || wall2 == "B"))) {
            parallel_ = true;
        } else {
            parallel_ = false;
        }
    }

    void firstCell() {
        for (int i = 0; i < latest_map_.size(); j++) {
            for (int j = 0; j < latest_map_.size(); j++) {
                if (latest_map_.rows[i].cells[j] == current_cell_.size()) {
                    possible_indices_.push_back([i,j]);
                }
            }
        }
    }

    void localization() {
        if (!map_received_) {
            RCLCPP_INFO(this->get_logger(), "Without a map I can't do nothing :(");
            return;
        }
        if (cell_received) {
            if (visited_cells_.size() == 0) {
                firstCell();
            } else {
                // TODO: Find way to combine the info received from two cells
            }
            visited_cells_.push_back(current_cell_);
        } else {
            RCLCPP_INFO(this->get_logger(), "We have not yet recognized any new cells...");
        }
    }
}