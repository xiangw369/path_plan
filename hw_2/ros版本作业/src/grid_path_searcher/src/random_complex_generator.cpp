#include <iostream>
#include <memory>
#include <random>
#include <math.h>

#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/search/kdtree.h>
#include <pcl/search/impl/kdtree.hpp>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <Eigen/Eigen>

using namespace std;
using namespace Eigen;

class RandomComplexScene : public rclcpp::Node
{
public:
    RandomComplexScene() : rclcpp::Node("random_complex_scene")
    {
        _init_x = this->declare_parameter<double>("init_state_x", 0.0);
        _init_y = this->declare_parameter<double>("init_state_y", 0.0);

        _x_size = this->declare_parameter<double>("map/x_size", 50.0);
        _y_size = this->declare_parameter<double>("map/y_size", 50.0);
        _z_size = this->declare_parameter<double>("map/z_size",  5.0);

        _obs_num    = this->declare_parameter<int>("map/obs_num",    30);
        _cir_num    = this->declare_parameter<int>("map/circle_num", 30);
        _resolution = this->declare_parameter<double>("map/resolution", 0.2);

        _w_l = this->declare_parameter<double>("ObstacleShape/lower_rad", 0.3);
        _w_h = this->declare_parameter<double>("ObstacleShape/upper_rad", 0.8);
        _h_l = this->declare_parameter<double>("ObstacleShape/lower_hei", 3.0);
        _h_h = this->declare_parameter<double>("ObstacleShape/upper_hei", 7.0);

        _w_c_l = this->declare_parameter<double>("CircleShape/lower_circle_rad", 0.3);
        _w_c_h = this->declare_parameter<double>("CircleShape/upper_circle_rad", 0.8);

        _sense_rate = this->declare_parameter<double>("sensing/rate", 1.0);

        _x_l = -_x_size / 2.0;
        _x_h = +_x_size / 2.0;

        _y_l = -_y_size / 2.0;
        _y_h = +_y_size / 2.0;

        _all_map_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>("~/global_map", 1);

        RandomMapGenerate();

        if (_sense_rate <= 0.0) {
            RCLCPP_WARN(this->get_logger(), "sensing/rate must be > 0, falling back to 1.0 Hz");
            _sense_rate = 1.0;
        }

        _timer = this->create_wall_timer(
            std::chrono::duration<double>(1.0 / _sense_rate),
            std::bind(&RandomComplexScene::pubSensedPoints, this));

        RCLCPP_INFO(this->get_logger(), "global map generated with %zu points",
                    cloudMap.points.size());
    }

private:
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr _all_map_pub;
    rclcpp::TimerBase::SharedPtr _timer;

    int _obs_num, _cir_num;
    double _x_size, _y_size, _z_size, _init_x, _init_y, _resolution, _sense_rate;
    double _x_l, _x_h, _y_l, _y_h, _w_l, _w_h, _h_l, _h_h, _w_c_l, _w_c_h;

    bool _has_map = false;

    sensor_msgs::msg::PointCloud2 globalMap_pcd;
    pcl::PointCloud<pcl::PointXYZ> cloudMap;

    pcl::search::KdTree<pcl::PointXYZ> kdtreeMap;
    vector<int>   pointIdxSearch;
    vector<float> pointSquaredDistance;

    void RandomMapGenerate()
    {
        random_device rd;
        default_random_engine eng(rd());

        uniform_real_distribution<double> rand_x = uniform_real_distribution<double>(_x_l, _x_h);
        uniform_real_distribution<double> rand_y = uniform_real_distribution<double>(_y_l, _y_h);
        uniform_real_distribution<double> rand_w = uniform_real_distribution<double>(_w_l, _w_h);
        uniform_real_distribution<double> rand_h = uniform_real_distribution<double>(_h_l, _h_h);

        uniform_real_distribution<double> rand_x_circle = uniform_real_distribution<double>(_x_l + 1.0, _x_h - 1.0);
        uniform_real_distribution<double> rand_y_circle = uniform_real_distribution<double>(_y_l + 1.0, _y_h - 1.0);
        uniform_real_distribution<double> rand_r_circle = uniform_real_distribution<double>(_w_c_l, _w_c_h);

        uniform_real_distribution<double> rand_roll      = uniform_real_distribution<double>(-M_PI,     +M_PI);
        uniform_real_distribution<double> rand_pitch     = uniform_real_distribution<double>(+M_PI / 4.0, +M_PI / 2.0);
        uniform_real_distribution<double> rand_yaw       = uniform_real_distribution<double>(+M_PI / 4.0, +M_PI / 2.0);
        uniform_real_distribution<double> rand_ellipse_c = uniform_real_distribution<double>(0.5, 2.0);
        uniform_real_distribution<double> rand_num       = uniform_real_distribution<double>(0.0, 1.0);

        pcl::PointXYZ pt_random;

        // firstly, we put some circles
        for (int i = 0; i < _cir_num; i++)
        {
            double x0, y0, z0, R;
            std::vector<Vector3d> circle_set;

            x0 = rand_x_circle(eng);
            y0 = rand_y_circle(eng);
            z0 = rand_h(eng) / 2.0;
            R  = rand_r_circle(eng);

            if (sqrt(pow(x0 - _init_x, 2) + pow(y0 - _init_y, 2)) < 2.0)
                continue;

            double a, b;
            a = rand_ellipse_c(eng);
            b = rand_ellipse_c(eng);

            double x, y, z;
            Vector3d pt3, pt3_rot;
            for (double theta = -M_PI; theta < M_PI; theta += 0.025)
            {
                x = a * cos(theta) * R;
                y = b * sin(theta) * R;
                z = 0;
                pt3 << x, y, z;
                circle_set.push_back(pt3);
            }
            // Define a random 3d rotation matrix
            Matrix3d Rot;
            double roll, pitch, yaw;
            double alpha, beta, gama;
            roll  = rand_roll(eng);   // alpha
            pitch = rand_pitch(eng);  // beta
            yaw   = rand_yaw(eng);    // gama

            alpha = roll;
            beta  = pitch;
            gama  = yaw;

            double p = rand_num(eng);
            if (p < 0.5)
            {
                beta = M_PI / 2.0;
                gama = M_PI / 2.0;
            }

            Rot << cos(alpha) * cos(gama) - cos(beta) * sin(alpha) * sin(gama), -cos(beta) * cos(gama) * sin(alpha) - cos(alpha) * sin(gama),  sin(alpha) * sin(beta),
                   cos(gama) * sin(alpha) + cos(alpha) * cos(beta) * sin(gama),   cos(alpha) * cos(beta) * cos(gama) - sin(alpha) * sin(gama), -cos(alpha) * sin(beta),
                   sin(beta) * sin(gama),                                        cos(gama) * sin(beta),                                        cos(beta);

            for (auto pt : circle_set)
            {
                pt3_rot = Rot * pt;
                pt_random.x = pt3_rot(0) + x0 + 0.001;
                pt_random.y = pt3_rot(1) + y0 + 0.001;
                pt_random.z = pt3_rot(2) + z0 + 0.001;

                if (pt_random.z >= 0.0)
                    cloudMap.points.push_back(pt_random);
            }
        }

        bool is_kdtree_empty = false;
        if (cloudMap.points.size() > 0)
            kdtreeMap.setInputCloud(cloudMap.makeShared());
        else
            is_kdtree_empty = true;

        // then, we put some pilar
        for (int i = 0; i < _obs_num; i++)
        {
            double x, y, w, h;
            x = rand_x(eng);
            y = rand_y(eng);
            w = rand_w(eng);

            if (sqrt(pow(x - _init_x, 2) + pow(y - _init_y, 2)) < 0.8)
                continue;

            pcl::PointXYZ searchPoint(x, y, (_h_l + _h_h) / 2.0);
            pointIdxSearch.clear();
            pointSquaredDistance.clear();

            if (is_kdtree_empty == false)
            {
                if (kdtreeMap.nearestKSearch(searchPoint, 1, pointIdxSearch, pointSquaredDistance) > 0)
                {
                    if (sqrt(pointSquaredDistance[0]) < 1.0)
                        continue;
                }
            }

            x = floor(x / _resolution) * _resolution + _resolution / 2.0;
            y = floor(y / _resolution) * _resolution + _resolution / 2.0;

            int widNum = ceil(w / _resolution);
            for (int r = -widNum / 2.0; r < widNum / 2.0; r++)
            {
                for (int s = -widNum / 2.0; s < widNum / 2.0; s++)
                {
                    h = rand_h(eng);
                    int heiNum = 2.0 * ceil(h / _resolution);
                    for (int t = 0; t < heiNum; t++) {
                        pt_random.x = x + (r + 0.0) * _resolution + 0.001;
                        pt_random.y = y + (s + 0.0) * _resolution + 0.001;
                        pt_random.z = (t + 0.0) * _resolution * 0.5 + 0.001;
                        cloudMap.points.push_back(pt_random);
                    }
                }
            }
        }

        cloudMap.width    = cloudMap.points.size();
        cloudMap.height   = 1;
        cloudMap.is_dense = true;

        _has_map = true;

        pcl::toROSMsg(cloudMap, globalMap_pcd);
        globalMap_pcd.header.frame_id = "world";
        globalMap_pcd.header.stamp    = this->now();
    }

    void pubSensedPoints()
    {
        if (!_has_map) return;

        globalMap_pcd.header.stamp = this->now();
        _all_map_pub->publish(globalMap_pcd);
    }
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<RandomComplexScene>();
    rclcpp::spin(node);

    rclcpp::shutdown();
    return 0;
}
