#include <iostream>
#include <vector>
#include <deque>
#include <memory>
#include <sstream>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <nav_msgs/msg/path.hpp>
#include <tf2/utils.h>
#include <tf2/convert.h>
#include <tf2/LinearMath/Quaternion.h>
#include <Eigen/Dense>

#include "sample_waypoints.h"

using namespace std;

// ============================================================================
// ROS 1 -> ROS 2 port notes
// ----------------------------------------------------------------------------
// * ros::init + ros::NodeHandle("~")   -> rclcpp::Node("waypoint_generator")
// * nh.param / nh.getParam             -> declare_parameter + get_parameter
// * ros::Publisher/Subscriber          -> create_publisher/create_subscription
// * tf::getYaw / createQuaternionMsgFromYaw -> tf2::getYaw / tf2::toMsg or
//   geometry_msgs::msg::Quaternion built from tf2::Quaternion
// * ROS_ASSERT / ROS_INFO             -> RCLCPP_* macros
// * boost::format                    -> std::ostringstream (kept readable)
// ============================================================================

class WaypointGenerator : public rclcpp::Node
{
public:
    WaypointGenerator() : rclcpp::Node("waypoint_generator")
    {
        waypoint_type = this->declare_parameter<std::string>("waypoint_type", "manual");

        pub1 = this->create_publisher<nav_msgs::msg::Path>("~/waypoints", 50);
        pub2 = this->create_publisher<geometry_msgs::msg::PoseArray>("~/waypoints_vis", 10);

        sub1 = this->create_subscription<nav_msgs::msg::Odometry>(
            "~/odom", 10, std::bind(&WaypointGenerator::odom_callback, this, std::placeholders::_1));
        sub2 = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "~/goal", 10, std::bind(&WaypointGenerator::goal_callback, this, std::placeholders::_1));
        sub3 = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "~/traj_start_trigger", 10,
            std::bind(&WaypointGenerator::traj_start_trigger_callback, this, std::placeholders::_1));

        trigged_time = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());

        RCLCPP_INFO(this->get_logger(), "waypoint_generator started with waypoint_type = %s",
                    waypoint_type.c_str());
    }

private:
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub1;
    rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr pub2;

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub1;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub2;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub3;

    std::string waypoint_type = std::string("manual");
    bool is_odom_ready = false;
    nav_msgs::msg::Odometry odom;
    nav_msgs::msg::Path waypoints;

    // series waypoint needed
    std::deque<nav_msgs::msg::Path> waypointSegments;
    rclcpp::Time trigged_time;

    // ---------------------------------------------------------------- loading
    // ROS 1's nh.getParam() simply returned false for a missing parameter.
    // rclcpp throws unless the parameter was declared first, so every lookup
    // goes through this small helper which declares on demand and reports a
    // missing/uninitialised value as `false` instead of throwing.
    template<typename T>
    bool get_param_or_default(const std::string& name, T& value)
    {
        if (!this->has_parameter(name)) {
            try {
                this->declare_parameter<T>(name);
            } catch (const std::exception&) {
                return false;
            }
        }
        try {
            return this->get_parameter(name, value);
        } catch (const std::exception&) {
            return false;
        }
    }

    void load_seg(int segid, const rclcpp::Time& time_base)
    {
        std::string seg_str = "seg" + std::to_string(segid) + "/";
        double yaw = 0.0;
        double time_from_start = 0.0;

        RCLCPP_INFO(this->get_logger(), "Getting segment %d", segid);

        if (!get_param_or_default(seg_str + "yaw", yaw)) {
            RCLCPP_ERROR(this->get_logger(), "Parameter %syaw is required", seg_str.c_str());
            return;
        }
        if (!get_param_or_default(seg_str + "time_from_start", time_from_start)) {
            RCLCPP_ERROR(this->get_logger(), "Parameter %stime_from_start is required", seg_str.c_str());
            return;
        }

        std::vector<double> ptx;
        std::vector<double> pty;
        std::vector<double> ptz;

        if (!get_param_or_default(seg_str + "x", ptx) ||
            !get_param_or_default(seg_str + "y", pty) ||
            !get_param_or_default(seg_str + "z", ptz)) {
            RCLCPP_ERROR(this->get_logger(), "Parameters %s{x,y,z} are required", seg_str.c_str());
            return;
        }

        if (ptx.size() != pty.size() || ptx.size() != ptz.size() || ptx.empty()) {
            RCLCPP_ERROR(this->get_logger(), "Segment %d has inconsistent x/y/z lengths", segid);
            return;
        }

        nav_msgs::msg::Path path_msg;
        path_msg.header.stamp = time_base + rclcpp::Duration::from_seconds(time_from_start);

        double baseyaw = tf2::getYaw(odom.pose.pose.orientation);

        for (size_t k = 0; k < ptx.size(); ++k) {
            geometry_msgs::msg::PoseStamped pt;
            pt.pose.orientation = quaternionFromYaw(baseyaw + yaw);

            Eigen::Vector2d dp(ptx.at(k), pty.at(k));
            Eigen::Vector2d rdp;
            rdp.x() = std::cos(-baseyaw - yaw) * dp.x() + std::sin(-baseyaw - yaw) * dp.y();
            rdp.y() = -std::sin(-baseyaw - yaw) * dp.x() + std::cos(-baseyaw - yaw) * dp.y();
            pt.pose.position.x = rdp.x() + odom.pose.pose.position.x;
            pt.pose.position.y = rdp.y() + odom.pose.pose.position.y;
            pt.pose.position.z = ptz.at(k) + odom.pose.pose.position.z;
            path_msg.poses.push_back(pt);
        }

        waypointSegments.push_back(path_msg);
    }

    void load_waypoints(const rclcpp::Time& time_base)
    {
        int64_t seg_cnt = 0;
        waypointSegments.clear();

        if (!get_param_or_default("segment_cnt", seg_cnt)) {
            RCLCPP_ERROR(this->get_logger(), "Parameter segment_cnt is required for 'series' mode");
            return;
        }

        for (int i = 0; i < (int)seg_cnt; ++i) {
            load_seg(i, time_base);
            if (i > 0 && waypointSegments.size() > (size_t)i) {
                // builtin_interfaces::msg::Time has no comparison operators, so
                // the stamps are wrapped in rclcpp::Time before comparing.
                if (rclcpp::Time(waypointSegments[i - 1].header.stamp) >=
                    rclcpp::Time(waypointSegments[i].header.stamp))
                {
                    RCLCPP_ERROR(this->get_logger(), "Segment %d is not ordered in time", i);
                }
            }
        }
        RCLCPP_INFO(this->get_logger(), "Overall load %zu segments", waypointSegments.size());
    }

    // ------------------------------------------------------------- publishing
    void publish_waypoints()
    {
        waypoints.header.frame_id = std::string("world");
        waypoints.header.stamp = this->now();
        pub1->publish(waypoints);

        geometry_msgs::msg::PoseStamped init_pose;
        init_pose.header = odom.header;
        init_pose.pose = odom.pose.pose;
        waypoints.poses.insert(waypoints.poses.begin(), init_pose);

        waypoints.poses.clear();
    }

    void publish_waypoints_vis()
    {
        nav_msgs::msg::Path wp_vis = waypoints;
        geometry_msgs::msg::PoseArray poseArray;
        poseArray.header.frame_id = std::string("world");
        poseArray.header.stamp = this->now();

        {
            geometry_msgs::msg::Pose init_pose;
            init_pose = odom.pose.pose;
            poseArray.poses.push_back(init_pose);
        }

        for (auto it = waypoints.poses.begin(); it != waypoints.poses.end(); ++it) {
            geometry_msgs::msg::Pose p;
            p = it->pose;
            poseArray.poses.push_back(p);
        }
        pub2->publish(poseArray);
    }

    // -------------------------------------------------------------- callbacks
    void odom_callback(const nav_msgs::msg::Odometry::ConstSharedPtr msg)
    {
        is_odom_ready = true;
        odom = *msg;

        if (waypointSegments.size()) {
            rclcpp::Time expected_time = waypointSegments.front().header.stamp;
            if (rclcpp::Time(odom.header.stamp) >= expected_time) {
                waypoints = waypointSegments.front();

                std::ostringstream ss;
                ss << "Series send " << trigged_time.seconds() << " from start:\n";
                for (auto& pose_stamped : waypoints.poses) {
                    ss << "P[" << pose_stamped.pose.position.x << ", "
                       << pose_stamped.pose.position.y << ", "
                       << pose_stamped.pose.position.z << "] q("
                       << pose_stamped.pose.orientation.w << ","
                       << pose_stamped.pose.orientation.x << ","
                       << pose_stamped.pose.orientation.y << ","
                       << pose_stamped.pose.orientation.z << ")" << std::endl;
                }
                RCLCPP_INFO_STREAM(this->get_logger(), ss.str());

                publish_waypoints_vis();
                publish_waypoints();

                waypointSegments.pop_front();
            }
        }
    }

    void goal_callback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg)
    {
        trigged_time = this->now();

        // waypoint_type is declared in the constructor, but it is re-read here
        // so that a runtime `ros2 param set` takes effect immediately (this is
        // what the ROS 1 code did by re-creating a private NodeHandle).
        this->get_parameter("waypoint_type", waypoint_type);

        if (waypoint_type == std::string("circle")) {
            waypoints = circle();
            publish_waypoints_vis();
            publish_waypoints();
        } else if (waypoint_type == std::string("eight")) {
            waypoints = eight();
            publish_waypoints_vis();
            publish_waypoints();
        } else if (waypoint_type == std::string("point")) {
            waypoints = point();
            publish_waypoints_vis();
            publish_waypoints();
        } else if (waypoint_type == std::string("series")) {
            load_waypoints(trigged_time);
        } else if (waypoint_type == std::string("manual-lonely-waypoint")) {
            if (msg->pose.position.z >= 0) {
                // if height >= 0, it's a valid goal;
                geometry_msgs::msg::PoseStamped pt = *msg;
                waypoints.poses.clear();
                waypoints.poses.push_back(pt);
                publish_waypoints_vis();
                publish_waypoints();
            } else {
                RCLCPP_WARN(this->get_logger(),
                            "[waypoint_generator] invalid goal in manual-lonely-waypoint mode.");
            }
        } else {
            if (msg->pose.position.z > 0) {
                // if height > 0, it's a normal goal;
                geometry_msgs::msg::PoseStamped pt = *msg;
                if (waypoint_type == std::string("noyaw")) {
                    double yaw = tf2::getYaw(odom.pose.pose.orientation);
                    pt.pose.orientation = quaternionFromYaw(yaw);
                }
                waypoints.poses.push_back(pt);
                publish_waypoints_vis();
            } else if (msg->pose.position.z > -1.0) {
                // if 0 > height > -1.0, remove last goal;
                if (waypoints.poses.size() >= 1) {
                    waypoints.poses.erase(std::prev(waypoints.poses.end()));
                }
                publish_waypoints_vis();
            } else {
                // if -1.0 > height, end of input
                if (waypoints.poses.size() >= 1) {
                    publish_waypoints_vis();
                    publish_waypoints();
                }
            }
        }
    }

    void traj_start_trigger_callback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg)
    {
        (void)msg;

        if (!is_odom_ready) {
            RCLCPP_ERROR(this->get_logger(), "[waypoint_generator] No odom!");
            return;
        }

        RCLCPP_WARN(this->get_logger(), "[waypoint_generator] Trigger!");
        trigged_time = odom.header.stamp;

        this->get_parameter("waypoint_type", waypoint_type);

        RCLCPP_ERROR_STREAM(this->get_logger(), "Pattern " << waypoint_type << " generated!");
        if (waypoint_type == std::string("free")) {
            waypoints = point();
            publish_waypoints_vis();
            publish_waypoints();
        } else if (waypoint_type == std::string("circle")) {
            waypoints = circle();
            publish_waypoints_vis();
            publish_waypoints();
        } else if (waypoint_type == std::string("eight")) {
            waypoints = eight();
            publish_waypoints_vis();
            publish_waypoints();
        } else if (waypoint_type == std::string("point")) {
            waypoints = point();
            publish_waypoints_vis();
            publish_waypoints();
        } else if (waypoint_type == std::string("series")) {
            load_waypoints(trigged_time);
        }
    }

    static geometry_msgs::msg::Quaternion quaternionFromYaw(double yaw)
    {
        tf2::Quaternion q;
        q.setRPY(0.0, 0.0, yaw);
        return tf2::toMsg(q);
    }
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<WaypointGenerator>();
    rclcpp::spin(node);

    rclcpp::shutdown();
    return 0;
}
