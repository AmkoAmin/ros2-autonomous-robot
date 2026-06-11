#include "rclcpp/rclcpp.hpp"
#include "lilac_fundamentals/msg/map_graph.hpp"
#include "lilac_fundamentals/msg/pose.hpp"
#include "lilac_fundamentals/srv/move_to_position.hpp"
#inclue "lilac_fundamentals/msg/graph_edge.hpp"


using Graph = lilac_fundamentals::msg::MapGraph;
using Pose = lilac_fundamentals::msg::Pose;
using Goal = lilac_fundamentals::srv::MoveToPosition;
using Edge = lilac_fundamentals::srv::GraphEdge;

class TestPublisher : public rclcpp::Node {
public:
    TestPublisher() : Node("test_publisher") {
        pose_pub_  = this->create_publisher<Pose>("pose", 10);
        graph_pub_ = this->create_publisher<Graph>("map_graph", 10);
        goal_client_ = this->create_client<Goal>("plan_path");

        // Small delay so Dijkstra node is ready to receive
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(500),
            std::bind(&TestPublisher::publish_once, this)
        );
    }

private:
    rclcpp::Publisher<Pose>::SharedPtr pose_pub_;
    rclcpp::Publisher<Graph>::SharedPtr graph_pub_;
    rclcpp::Client<Goal>::SharedPtr goal_client_;
    rclcpp::TimerBase::SharedPtr timer_;
    
    void publish_once() {
        timer_->cancel(); // only fire once

        // Start position
        Pose start;
        start.row = 0;
        start.column = 0;
        start.orientation = 0;
        pose_pub_->publish(start);

        // Build a small 3x3 graph manually
        Graph graph;
        graph.rows.resize(3);

        // Helper: add a bidirectional edge between two nodes
        auto add_edge = [&](int r1, int c1, int r2, int c2, int cost) {
            auto& n1 = graph.rows[r1].nodes[c1];
            auto& n2 = graph.rows[r2].nodes[c2];

            Edge e1, e2;
            e1.to_row = r2; e1.to_col = c2; e1.cost = cost;
            e2.to_row = r1; e2.to_col = c1; e2.cost = cost;

            n1.edges.push_back(e1);
            n2.edges.push_back(e2);
        };

        for (auto& row : graph.rows)
            row.nodes.resize(3);

        // Row 0 horizontal
        add_edge(0,0, 0,1, 1);
        add_edge(0,1, 0,2, 1);

        // Row 1 horizontal — (1,2) is a wall, so only (1,0)↔(1,1)
        add_edge(1,0, 1,1, 1);

        // Row 2 horizontal
        add_edge(2,0, 2,1, 1);
        add_edge(2,1, 2,2, 1);

        // Col 0 vertical
        add_edge(0,0, 1,0, 1);
        add_edge(1,0, 2,0, 1);

        // Col 1 vertical
        add_edge(0,1, 1,1, 1);
        add_edge(1,1, 2,1, 1);

        // Col 2 vertical — (1,2) is a wall, skip both connections
        // add_edge(0,2, 1,2, 1);  // omitted
        // add_edge(1,2, 2,2, 1);  // omitted
        graph_pub_->publish(graph);

        // Goal position
        auto request = std::make_shared<Goal::Request>();
        request->row = 2;
        request->column = 2;
        
        if (!goal_client_->wait_for_service(std::chrono::seconds(2))) {
            RCLCPP_ERROR(this->get_logger(), "Service not available!");
            return;
        }
        goal_client_->async_send_request(request);
    }
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<TestPublisher>());
    rclcpp::shutdown();
    return 0;
}