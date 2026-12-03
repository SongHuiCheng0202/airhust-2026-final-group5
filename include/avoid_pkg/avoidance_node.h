#ifndef AVOIDANCE_NODE_H
#define AVOIDANCE_NODE_H

#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/Vector3.h>
#include <geometry_msgs/PoseStamped.h>
#include <pointcloud_hu/cloudpoint_msg_set.h>
#include <std_msgs/String.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <Eigen/Dense>

class AvoidanceNode {
public:
    AvoidanceNode();
    void run();

private:
    void cloudCallback(const sensor_msgs::PointCloud2::ConstPtr& msg);
    void odomCallback(const nav_msgs::Odometry::ConstPtr& msg);
    void phaseCallback(const std_msgs::String::ConstPtr& msg);
   // 之前可能是 void ringCallback(const geometry_msgs::PoseStamped::ConstPtr& msg);
void ringCallback(const pointcloud_hu::cloudpoint_msg_set::ConstPtr& msg); // 接收队友发来的环心

    geometry_msgs::Vector3 calculateAPF(const Eigen::Vector3d& current_pos);
    geometry_msgs::PoseStamped smoothRingCenter(const geometry_msgs::PoseStamped& new_ring);

    ros::NodeHandle nh_;
    ros::Subscriber cloud_sub_, odom_sub_, phase_sub_, ring_sub_;
    ros::Publisher avoid_pub_, target_pub_;

    // 数据缓存
    pcl::PointCloud<pcl::PointXYZ>::Ptr latest_cloud_;
    Eigen::Vector3d current_position_;
    std::string current_phase_;
    ros::Time last_cloud_time_;
    
    // 环心数据缓存
    geometry_msgs::PoseStamped latest_ring_target_;
    bool has_valid_ring_;

    // 参数
    double safe_distance_, k_att_, k_rep_, k_tan_, max_force_, filter_alpha_, goal_threshold_;
    double goal_x_, goal_y_;
    double ring_smooth_alpha_, ring_max_step_;

    // 避障滤波缓存
    Eigen::Vector3d last_offset_;
};

#endif
