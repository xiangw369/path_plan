#include <iostream>
#include <fstream>
#include <memory>
#include <math.h>

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include "Astar_searcher.h"
#include "JPS_searcher.h"
#include "backward.hpp"

using namespace std;
using namespace Eigen;

namespace backward {
backward::SignalHandling sh;
}

// ============================================================================
// ROS 2 port notes
// ----------------------------------------------------------------------------
// * ros::NodeHandle("~") private params  ->  node->declare_parameter<>()
// * ros::Subscriber/Publisher            ->  rclcpp::Subscription/Publisher
// * message callbacks receive const shared_ptr instead of const reference
// * ros::spinOnce + ros::Rate loop       ->  rclcpp::spin(node)
// * ros::Timer replaces the manual loop where a periodic job is needed
// * node name / topic names are unchanged, so the launch file and the rviz
//   config keep working with the same relative topic layout
// ============================================================================

class DemoNode : public rclcpp::Node
{
public:
    DemoNode() : rclcpp::Node("demo_node")
    {
        // ---------------- parameters (were private params under ROS 1) -------
        _cloud_margin = this->declare_parameter<double>("map/cloud_margin", 0.0);
        _resolution   = this->declare_parameter<double>("map/resolution",   0.2);

        _x_size = this->declare_parameter<double>("map/x_size", 50.0);
        _y_size = this->declare_parameter<double>("map/y_size", 50.0);
        _z_size = this->declare_parameter<double>("map/z_size",  5.0);

        _start_pt(0) = this->declare_parameter<double>("planning/start_x", 0.0);
        _start_pt(1) = this->declare_parameter<double>("planning/start_y", 0.0);
        _start_pt(2) = this->declare_parameter<double>("planning/start_z", 0.0);

        _map_lower << -_x_size / 2.0, -_y_size / 2.0, 0.0;
        _map_upper << +_x_size / 2.0, +_y_size / 2.0, _z_size;

        _inv_resolution = 1.0 / _resolution;

        _max_x_id = (int)(_x_size * _inv_resolution);
        _max_y_id = (int)(_y_size * _inv_resolution);
        _max_z_id = (int)(_z_size * _inv_resolution);

        _astar_path_finder = std::make_shared<AstarPathFinder>();
        _astar_path_finder->initGridMap(_resolution, _map_lower, _map_upper,
                                        _max_x_id, _max_y_id, _max_z_id);

        _jps_path_finder = std::make_shared<JPSPathFinder>();
        _jps_path_finder->initGridMap(_resolution, _map_lower, _map_upper,
                                      _max_x_id, _max_y_id, _max_z_id);

        // ---------------- publishers ----------------------------------------
        _grid_map_vis_pub      = this->create_publisher<sensor_msgs::msg::PointCloud2>("~/grid_map_vis", 1);
        _grid_path_vis_pub     = this->create_publisher<visualization_msgs::msg::Marker>("~/grid_path_vis", 1);
        _visited_nodes_vis_pub = this->create_publisher<visualization_msgs::msg::Marker>("~/visited_nodes_vis", 1);

        // ---------------- subscribers ----------------------------------------
        // ROS 1 <remap from="~map" .../>  ->  launch file remaps "~/map"
        // The map is republished periodically by random_complex (sensing/rate),
        // so a plain volatile QoS is enough and matches the ROS 1 behaviour.
        _map_sub = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "~/map", 1,
            std::bind(&DemoNode::rcvPointCloudCallBack, this, std::placeholders::_1));

        _pts_sub = this->create_subscription<nav_msgs::msg::Path>(
            "~/waypoints", 1,
            std::bind(&DemoNode::rcvWaypointsCallback, this, std::placeholders::_1));

        RCLCPP_INFO(this->get_logger(), "demo_node ready: resolution %.3f m, map %.1f x %.1f x %.1f m",
                    _resolution, _x_size, _y_size, _z_size);
    }

private:
    // ------------------------------------------------------------------ data
    double _resolution, _inv_resolution, _cloud_margin;
    double _x_size, _y_size, _z_size;

    bool _has_map = false;

    Vector3d _start_pt;
    Vector3d _map_lower, _map_upper;
    int _max_x_id, _max_y_id, _max_z_id;

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr _map_sub;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr _pts_sub;

    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr _grid_map_vis_pub;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr _grid_path_vis_pub;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr _visited_nodes_vis_pub;

    std::shared_ptr<AstarPathFinder> _astar_path_finder;
    std::shared_ptr<JPSPathFinder>   _jps_path_finder;

    // ------------------------------------------------------------- callbacks
    void rcvWaypointsCallback(const nav_msgs::msg::Path::ConstSharedPtr wp)
    {
        if (wp->poses.empty()) {
            RCLCPP_WARN(this->get_logger(), "[node] received an empty waypoint list, ignored");
            return;
        }

        if (wp->poses[0].pose.position.z < 0.0 || _has_map == false)
            return;

        Vector3d target_pt;
        target_pt << wp->poses[0].pose.position.x,
                     wp->poses[0].pose.position.y,
                     wp->poses[0].pose.position.z;

        RCLCPP_INFO(this->get_logger(), "[node] receive the planning target");
        pathFinding(_start_pt, target_pt);
    }

    void rcvPointCloudCallBack(const sensor_msgs::msg::PointCloud2::ConstSharedPtr pointcloud_map)
    {
        if (_has_map) return;

        pcl::PointCloud<pcl::PointXYZ> cloud;
        pcl::PointCloud<pcl::PointXYZ> cloud_vis;
        sensor_msgs::msg::PointCloud2 map_vis;

        pcl::fromROSMsg(*pointcloud_map, cloud);

        if ((int)cloud.points.size() == 0) return;

        pcl::PointXYZ pt;
        for (int idx = 0; idx < (int)cloud.points.size(); idx++)
        {
            pt = cloud.points[idx];

            // set obstalces into grid map for path planning
            _astar_path_finder->setObs(pt.x, pt.y, pt.z);
            _jps_path_finder->setObs(pt.x, pt.y, pt.z);

            // for visualize only
            Vector3d cor_round = _astar_path_finder->coordRounding(Vector3d(pt.x, pt.y, pt.z));
            pt.x = cor_round(0);
            pt.y = cor_round(1);
            pt.z = cor_round(2);
            cloud_vis.points.push_back(pt);
        }

        cloud_vis.width    = cloud_vis.points.size();
        cloud_vis.height   = 1;
        cloud_vis.is_dense = true;

        pcl::toROSMsg(cloud_vis, map_vis);

        map_vis.header.frame_id = "world";
        map_vis.header.stamp    = this->now();
        _grid_map_vis_pub->publish(map_vis);

        _has_map = true;
    }

    void pathFinding(const Vector3d start_pt, const Vector3d target_pt)
    {
        //Call A* to search for a path
        _astar_path_finder->AstarGraphSearch(start_pt, target_pt);

        //Retrieve the path
        auto grid_path     = _astar_path_finder->getPath();
        auto visited_nodes = _astar_path_finder->getVisitedNodes();

        //Visualize the result
        visGridPath (grid_path, false);
        visVisitedNode(visited_nodes);

        //Reset map for next call
        _astar_path_finder->resetUsedGrids();

        //_use_jps = 0 -> Do not use JPS
        //_use_jps = 1 -> Use JPS
        //you just need to change the #define value of _use_jps
#define _use_jps 0
#if _use_jps
        {
            //Call JPS to search for a path
            _jps_path_finder->JPSGraphSearch(start_pt, target_pt);

            //Retrieve the path
            auto jps_grid_path     = _jps_path_finder->getPath();
            auto jps_visited_nodes = _jps_path_finder->getVisitedNodes();

            //Visualize the result
            visGridPath   (jps_grid_path, _use_jps);
            visVisitedNode(jps_visited_nodes);

            //Reset map for next call
            _jps_path_finder->resetUsedGrids();
        }
#endif
    }

    // -------------------------------------------------------------- helpers
    void visGridPath(vector<Vector3d> nodes, bool is_use_jps)
    {
        visualization_msgs::msg::Marker node_vis;
        node_vis.header.frame_id = "world";
        node_vis.header.stamp    = this->now();

        if (is_use_jps)
            node_vis.ns = "demo_node/jps_path";
        else
            node_vis.ns = "demo_node/astar_path";

        node_vis.type   = visualization_msgs::msg::Marker::CUBE_LIST;
        node_vis.action = visualization_msgs::msg::Marker::ADD;
        node_vis.id     = 0;

        node_vis.pose.orientation.x = 0.0;
        node_vis.pose.orientation.y = 0.0;
        node_vis.pose.orientation.z = 0.0;
        node_vis.pose.orientation.w = 1.0;

        if (is_use_jps) {
            node_vis.color.a = 1.0;
            node_vis.color.r = 1.0;
            node_vis.color.g = 0.0;
            node_vis.color.b = 0.0;
        } else {
            node_vis.color.a = 1.0;
            node_vis.color.r = 0.0;
            node_vis.color.g = 1.0;
            node_vis.color.b = 0.0;
        }

        node_vis.scale.x = _resolution;
        node_vis.scale.y = _resolution;
        node_vis.scale.z = _resolution;

        geometry_msgs::msg::Point pt;
        for (int i = 0; i < int(nodes.size()); i++)
        {
            Vector3d coord = nodes[i];
            pt.x = coord(0);
            pt.y = coord(1);
            pt.z = coord(2);

            node_vis.points.push_back(pt);
        }

        _grid_path_vis_pub->publish(node_vis);
    }

    void visVisitedNode(vector<Vector3d> nodes)
    {
        visualization_msgs::msg::Marker node_vis;
        node_vis.header.frame_id = "world";
        node_vis.header.stamp    = this->now();
        node_vis.ns     = "demo_node/expanded_nodes";
        node_vis.type   = visualization_msgs::msg::Marker::CUBE_LIST;
        node_vis.action = visualization_msgs::msg::Marker::ADD;
        node_vis.id     = 0;

        node_vis.pose.orientation.x = 0.0;
        node_vis.pose.orientation.y = 0.0;
        node_vis.pose.orientation.z = 0.0;
        node_vis.pose.orientation.w = 1.0;
        node_vis.color.a = 0.5;
        node_vis.color.r = 0.0;
        node_vis.color.g = 0.0;
        node_vis.color.b = 1.0;

        node_vis.scale.x = _resolution;
        node_vis.scale.y = _resolution;
        node_vis.scale.z = _resolution;

        geometry_msgs::msg::Point pt;
        for (int i = 0; i < int(nodes.size()); i++)
        {
            Vector3d coord = nodes[i];
            pt.x = coord(0);
            pt.y = coord(1);
            pt.z = coord(2);

            node_vis.points.push_back(pt);
        }

        _visited_nodes_vis_pub->publish(node_vis);
    }
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    // ROS 1 used ros::Rate(100) + spinOnce(); the single-threaded executor does
    // exactly the same job here.
    auto node = std::make_shared<DemoNode>();
    rclcpp::spin(node);

    rclcpp::shutdown();
    return 0;
}
