#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "rclcpp/rclcpp.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "wall_detection_interfaces/srv/detect_walls.hpp"

#include "wall_detection/clusterings.hpp"
#include "wall_detection/point_hough_table.hpp"
#include "wall_detection/types.hpp"
#include "wall_detection/wall_extraction.hpp"

class WallDetectionNode : public rclcpp::Node
{
	public:
    		WallDetectionNode()
    		: Node("wall_detection_node")
    	{
    		//creates the service the placehilders are for later use of request and response
        	service_ = this->create_service<wall_detection_interfaces::srv::DetectWalls>(
			"detect_walls",
            		std::bind(
                	&WallDetectionNode::handleDetectWalls,
                	this,
                	std::placeholders::_1,
                	std::placeholders::_2));

		// ------------------------------------------------------------
		// RViz / debug visualization publisher.
		// A lot of this code in this node is for the visualization with Rviz and not for the logic of the node we have two differen marker arrays for 
		// Rviz marker pub which is for the points detected and the lines we construct from this points and field marker pub which is for the field we construct
		// with the 4 endpoints the walls in between and the middle point
		// Remove this block if visualization is no longer needed.
		// ------------------------------------------------------------
		marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
		    "wall_detection_markers",
		    10);
		    
		field_marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
	    	"field_markers",
	    	10);
	}

	private:
		// Convert ROS message points into the internal Point2D types which we use by the algorithm. later we could remove that if we have a global representation for points
	    	std::vector<wall_detection::Point2D> convertPoints(
			const std::vector<wall_detection_interfaces::msg::Point2D> & ros_points)
	    	{
			std::vector<wall_detection::Point2D> points;
			points.reserve(ros_points.size());

			std::size_t i;
			for (i = 0; i < ros_points.size(); ++i) {
				    wall_detection::Point2D point;
				    point.x = ros_points[i].x;
				    point.y = ros_points[i].y;
				    points.push_back(point);
			}

			return points;
	    	}

	    // ------------------------------------------------------------
	    // This really long block is for all the markers we use in Rviz for field markers and wall detection amrkers
	    // Remove this whole block if visualization is no longer needed.
	    // ------------------------------------------------------------

	    void addOriginMarker(
			visualization_msgs::msg::MarkerArray & marker_array)
	    {
			visualization_msgs::msg::Marker marker;

			marker.header.frame_id = "map";
			marker.header.stamp = this->get_clock()->now();
			marker.ns = "wall_detection";
			marker.id = 0;
			marker.type = visualization_msgs::msg::Marker::SPHERE;
			marker.action = visualization_msgs::msg::Marker::ADD;

			marker.pose.position.x = 0.0;
			marker.pose.position.y = 0.0;
			marker.pose.position.z = 0.0;
			marker.pose.orientation.x = 0.0;
			marker.pose.orientation.y = 0.0;
			marker.pose.orientation.z = 0.0;
			marker.pose.orientation.w = 1.0;

			marker.scale.x = 0.15;
			marker.scale.y = 0.15;
			marker.scale.z = 0.15;

			marker.color.r = 0.0f;
			marker.color.g = 1.0f;
			marker.color.b = 0.0f;
			marker.color.a = 1.0f;

			marker_array.markers.push_back(marker);
	    }

	    void addPointMarker(
			const std::vector<wall_detection::Point2D> & points,
			visualization_msgs::msg::MarkerArray & marker_array)
	    {
			visualization_msgs::msg::Marker marker;

			marker.header.frame_id = "map";
			marker.header.stamp = this->get_clock()->now();
			marker.ns = "wall_detection";
			marker.id = 1;
			marker.type = visualization_msgs::msg::Marker::POINTS;
			marker.action = visualization_msgs::msg::Marker::ADD;

			marker.pose.orientation.x = 0.0;
			marker.pose.orientation.y = 0.0;
			marker.pose.orientation.z = 0.0;
			marker.pose.orientation.w = 1.0;

			marker.scale.x = 0.05;
			marker.scale.y = 0.05;

			marker.color.r = 0.0f;
			marker.color.g = 0.0f;
			marker.color.b = 1.0f;
			marker.color.a = 1.0f;

			std::size_t i;
			for (i = 0; i < points.size(); ++i) {
				    geometry_msgs::msg::Point p;
				    p.x = points[i].x;
				    p.y = points[i].y;
				    p.z = 0.0;
				    marker.points.push_back(p);
			}

			marker_array.markers.push_back(marker);
	    }
    
    
	    void addFieldMarkers(
		    const wall_detection::Field & field,
		    visualization_msgs::msg::MarkerArray & marker_array)
	    {
		    visualization_msgs::msg::Marker corner_marker;
		    corner_marker.header.frame_id = "map";
		    corner_marker.header.stamp = this->get_clock()->now();
		    corner_marker.ns = "field";
		    corner_marker.id = 200;
		    corner_marker.type = visualization_msgs::msg::Marker::POINTS;
		    corner_marker.action = visualization_msgs::msg::Marker::ADD;
		    corner_marker.pose.orientation.w = 1.0;
		    corner_marker.scale.x = 0.08;
		    corner_marker.scale.y = 0.08;
		    corner_marker.color.r = 1.0f;
		    corner_marker.color.g = 1.0f;
		    corner_marker.color.b = 0.0f;
		    corner_marker.color.a = 1.0f;

		    for (std::size_t i = 0; i < field.corners.size(); ++i) {
				geometry_msgs::msg::Point p;
				p.x = field.corners[i].x;
				p.y = field.corners[i].y;
				p.z = 0.0;
				corner_marker.points.push_back(p);
		    }

		    marker_array.markers.push_back(corner_marker);

				visualization_msgs::msg::Marker present_wall_marker;
				present_wall_marker.header.frame_id = "map";
				present_wall_marker.header.stamp = this->get_clock()->now();
				present_wall_marker.ns = "field";
				present_wall_marker.id = 201;
				present_wall_marker.type = visualization_msgs::msg::Marker::LINE_LIST;
				present_wall_marker.action = visualization_msgs::msg::Marker::ADD;
				present_wall_marker.pose.orientation.w = 1.0;
				present_wall_marker.scale.x = 0.04;
				present_wall_marker.color.r = 1.0f;
				present_wall_marker.color.g = 1.0f;
				present_wall_marker.color.b = 0.0f;
				present_wall_marker.color.a = 1.0f;

				visualization_msgs::msg::Marker missing_wall_marker;
				missing_wall_marker.header.frame_id = "map";
				missing_wall_marker.header.stamp = this->get_clock()->now();
				missing_wall_marker.ns = "field";
				missing_wall_marker.id = 202;
				missing_wall_marker.type = visualization_msgs::msg::Marker::LINE_LIST;
				missing_wall_marker.action = visualization_msgs::msg::Marker::ADD;
				missing_wall_marker.pose.orientation.w = 1.0;
				missing_wall_marker.scale.x = 0.04;
				missing_wall_marker.color.r = 0.0f;
				missing_wall_marker.color.g = 1.0f;
				missing_wall_marker.color.b = 0.0f;
				missing_wall_marker.color.a = 1.0f;

				for (std::size_t i = 0; i < field.walls.size(); ++i) {
					    const std::size_t next = (i + 1) % field.corners.size();

					    geometry_msgs::msg::Point start;
					    start.x = field.corners[i].x;
					    start.y = field.corners[i].y;
					    start.z = 0.0;

					    geometry_msgs::msg::Point end;
					    end.x = field.corners[next].x;
					    end.y = field.corners[next].y;
					    end.z = 0.0;

					    if (field.walls[i]) {
							present_wall_marker.points.push_back(start);
							present_wall_marker.points.push_back(end);
					    } else {
							missing_wall_marker.points.push_back(start);
							missing_wall_marker.points.push_back(end);
					    }
				}

				marker_array.markers.push_back(present_wall_marker);
				marker_array.markers.push_back(missing_wall_marker);

			    visualization_msgs::msg::Marker center_marker;
			    center_marker.header.frame_id = "map";
			    center_marker.header.stamp = this->get_clock()->now();
			    center_marker.ns = "field";
			    center_marker.id = 203;
			    center_marker.type = visualization_msgs::msg::Marker::SPHERE;
			    center_marker.action = visualization_msgs::msg::Marker::ADD;
			    center_marker.pose.position.x = field.center.x;
			    center_marker.pose.position.y = field.center.y;
			    center_marker.pose.position.z = 0.0;
			    center_marker.pose.orientation.w = 1.0;
			    center_marker.scale.x = 0.12;
			    center_marker.scale.y = 0.12;
			    center_marker.scale.z = 0.12;
			    center_marker.color.r = 1.0f;
			    center_marker.color.g = 0.5f;
			    center_marker.color.b = 0.0f;
			    center_marker.color.a = 1.0f;

			    marker_array.markers.push_back(center_marker);
		}

	    void addWallMarkers(
			const std::vector<wall_detection::Cluster> & clusters,
			visualization_msgs::msg::MarkerArray & marker_array)
	    {
			std::size_t i;
			for (i = 0; i < clusters.size(); ++i) {
				    const double theta_deg = clusters[i].theta_deg;
				    const double theta_rad = theta_deg * 3.14159265358979323846 / 180.0;
				    const double rho = clusters[i].rho;

				    const double x0 = rho * std::cos(theta_rad);
				    const double y0 = rho * std::sin(theta_rad);

				    const double dx = -std::sin(theta_rad);
				    const double dy = std::cos(theta_rad);
				    const double line_half_length = 3.0;

				    geometry_msgs::msg::Point p1;
				    geometry_msgs::msg::Point p2;

				    p1.x = x0 - line_half_length * dx;
				    p1.y = y0 - line_half_length * dy;
				    p1.z = 0.0;

				    p2.x = x0 + line_half_length * dx;
				    p2.y = y0 + line_half_length * dy;
				    p2.z = 0.0;

				    visualization_msgs::msg::Marker marker;

				    marker.header.frame_id = "map";
				    marker.header.stamp = this->get_clock()->now();
				    marker.ns = "wall_detection";
				    marker.id = static_cast<int>(100 + i);
				    marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
				    marker.action = visualization_msgs::msg::Marker::ADD;

				    marker.pose.orientation.x = 0.0;
				    marker.pose.orientation.y = 0.0;
				    marker.pose.orientation.z = 0.0;
				    marker.pose.orientation.w = 1.0;

				    marker.scale.x = 0.03;

				    marker.color.r = 1.0f;
				    marker.color.g = 0.0f;
				    marker.color.b = 0.0f;
				    marker.color.a = 1.0f;

				    marker.points.push_back(p1);
				    marker.points.push_back(p2);

				    marker_array.markers.push_back(marker);
			}
	    }
	    // Clear old debug markers, add the current origin, input points,
	    // and detected wall lines, then publish them for RViz.
	    void publishVisualization(
		    const std::vector<wall_detection::Point2D> & points,
		    const std::vector<wall_detection::Cluster> & clusters)
	    {
		    visualization_msgs::msg::MarkerArray marker_array;

		    visualization_msgs::msg::Marker clear_marker;
		    clear_marker.header.frame_id = "map";
		    clear_marker.header.stamp = this->get_clock()->now();
		    clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
		    marker_array.markers.push_back(clear_marker);

		    addOriginMarker(marker_array);
		    addPointMarker(points, marker_array);
		    addWallMarkers(clusters, marker_array);

		    marker_pub_->publish(marker_array);
	    }
	    // the same but for the field visualization  
	    void publishFieldVisualization(
	    const wall_detection::Field & field)
	    {
		    visualization_msgs::msg::MarkerArray marker_array;

		    visualization_msgs::msg::Marker clear_marker;
		    clear_marker.header.frame_id = "map";
		    clear_marker.header.stamp = this->get_clock()->now();
		    clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
		    marker_array.markers.push_back(clear_marker);

		    addFieldMarkers(field, marker_array);

		    field_marker_pub_->publish(marker_array);
	}

    // ------------------------------------------------------------
    // Here we have the algorithm for our wall detection: we have the pipeline: points -> hough table -> best clusters for every theta -> global best clusters -> construct our field with that lines.
    // Keep this block for the actual assignment solution.
    // ------------------------------------------------------------

	    void handleDetectWalls(
			const std::shared_ptr<wall_detection_interfaces::srv::DetectWalls::Request> request,
			std::shared_ptr<wall_detection_interfaces::srv::DetectWalls::Response> response)
	    {
	    		// Convert incoming ROS points to the internal point format.
          		const std::vector<wall_detection::Point2D> points = convertPoints(request->points);

			if (points.empty()) {
				    response->success = false;
				    response->message = "No points received";
				    return;
			}

			// This parameters decide how many lines we construct for each point from which degree to which degree and the step size
			// TODO test parameters
			wall_detection::HoughConfig config;
			config.theta_min_deg = -90.0;
			config.theta_max_deg = 90.0;
			config.theta_step_deg = 1;
			const wall_detection::PointHoughTable table =
			    wall_detection::buildPointHoughTable(points, config);

			// TODO test parameters
			// points in range of rho threshold that are close enough for the same theta are considered one cluster i tested just with raw example points this parameter is important to test.
			const double rho_threshold = 0.04;
			
			//min score decides how many same rho values we need to construct an cluster this needs to be much hihgher if we do this with more points probably like 20-30 i suggest
			const int min_score = 4;
			
			// Collect all valid clusters over all tested theta values.
			const std::vector<wall_detection::Cluster> best_clusters =
			    wall_detection::findBestClusters(table, rho_threshold, min_score);
           

			// for the selected clusters we need more parameters for our example enviroment with rectangle field with walls we can use this information for our parameters
			//how many walls we maximum have rectangle 4 walls for other tasks it could be more ??
			const int max_results = 4;
			
			//min score same as best clusters min score
			const int selection_min_score = 4;
			
			//two clusters with really close theta are probably because of the same walls so we need a difference between then thta degree of our walls or the rho distance of our wall to get different walls
			const double min_theta_deg_distance = 20.0;
			const double min_rho_distance = 0.5;
			

			const std::vector<wall_detection::Cluster> selected_clusters =
				    wall_detection::selectTopClusters(
						best_clusters,
						max_results,
						selection_min_score,
						min_theta_deg_distance,
				    		min_rho_distance);
			
			// for the constructionj of the field wen have different cases how we construct the field one case are two parrallel walls so we need a paramter what walls are parrallel and max distance is for testing we need this maybe not when we have a maximum of sensor distance of one meter	
		    	const double min_wall_length = 1.0;
			const double parallel_angle_threshold_deg = 10.0;

			const wall_detection::Field field =
				    wall_detection::extractField(
						selected_clusters,
						min_wall_length,
						parallel_angle_threshold_deg);	
	    		
    	

			// ------------------------------------------------------------
			// RViz visualization calls now with our filed and walls the construction of the markers and so on
			// Remove this line if visualization is no longer needed.
			// ------------------------------------------------------------
			
			
			


			publishVisualization(points, selected_clusters);
			publishFieldVisualization(field);

			response->success = true;
			response->message =
			    "Detected " + std::to_string(selected_clusters.size()) + " clusters";
			    
			
		   }

		    rclcpp::Service<wall_detection_interfaces::srv::DetectWalls>::SharedPtr service_;

		    // ------------------------------------------------------------
		    // RViz / debug visualization member.
		    // Remove this member if visualization is no longer needed.
		    // ------------------------------------------------------------
		    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
		    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr field_marker_pub_;
	};

	int main(int argc, char ** argv)
	{
	    rclcpp::init(argc, argv);
	    rclcpp::spin(std::make_shared<WallDetectionNode>());
	    rclcpp::shutdown();
	    return 0;
	}
