#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <nav_msgs/Odometry.h>
#include <std_msgs/String.h>
#include <geometry_msgs/Vector3.h>

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>
#include <utility>
#include <iostream>

#include "avoidance.h"

//输入点云和输出位移使用 takeoff/ENU；raw odom 反馈先通过 to_takeoff 转换。
// ---------------- 全局 ----------------
float bin_range[BIN_NUM];

float distance_c = NO_OBSTACLE;
float angle_c    = 0.0f;
bool  flag_collision_avoidance = false;

float yaw = 0.0f;

float R_outside  = 1.20f;
float max_offset = 0.50f;

float vfh_d_safe   = 1.00f;
int   vfh_delta    = 10;
float vfh_w_target = 1.0f;
float vfh_w_prev   = 0.5f;
float vfh_w_clear  = 0.3f;

int   vfh_last_dir = 0;
bool  vfh_inited   = false;

float z_band             = 0.30f;
float min_obstacle_range = 0.25f;
float max_obstacle_range = 8.00f;

float world_offset_x = 0.0f;
float world_offset_y = 0.0f;

std::string phase = "TAKEOFF";

nav_msgs::Odometry local_pos;
ros::Time last_cloud_time;

//这里我们加上一个odom -> takeoff的转换，现在我们点云发的是takeoff坐标。
float init_position_x_take_off = 0.0f;
float init_position_y_take_off = 0.0f;
float init_position_z_take_off = 0.0f;
bool flag_init_position = false;

//odom -> takeoff，L = O - O0。
void to_takeoff(float *x, float *y, float *z)
{
    *x -= init_position_x_take_off;
    *y -= init_position_y_take_off;
    *z -= init_position_z_take_off;
}

// ---------------- 回调 ----------------
void phase_cb(const std_msgs::String::ConstPtr& msg)
{
    if (phase != msg->data)
    {
        ROS_INFO("[avoid] phase: %s -> %s", phase.c_str(), msg->data.c_str());
        phase = msg->data;
    }
}

void local_pos_cb(const nav_msgs::Odometry::ConstPtr& msg)
{
    local_pos = *msg;

    // 【新增】第一帧原始 odom 锁存为 O0。
    if (!flag_init_position)
    {
        init_position_x_take_off = msg->pose.pose.position.x;
        init_position_y_take_off = msg->pose.pose.position.y;
        init_position_z_take_off = msg->pose.pose.position.z;
        flag_init_position = true;
    }

    float qx = msg->pose.pose.orientation.x;
    float qy = msg->pose.pose.orientation.y;
    float qz = msg->pose.pose.orientation.z;
    float qw = msg->pose.pose.orientation.w;

    float siny = 2.0f * (qw * qz + qx * qy);
    float cosy = 1.0f - 2.0f * (qy * qy + qz * qz);
    yaw = atan2(siny, cosy);
}

void cal_min_distance()
{
    distance_c = NO_OBSTACLE;
    angle_c    = 0.0f;

    for (int i = 0; i < BIN_NUM; i++)
    {
        if (bin_range[i] < distance_c)
        {
            distance_c = bin_range[i];
            angle_c    = static_cast<float>(i);
        }
    }
}

void vfh_clear_bins()
{
    for (int i = 0; i < BIN_NUM; i++)
        bin_range[i] = NO_OBSTACLE;
}

void cloud_cb(const sensor_msgs::PointCloud2::ConstPtr& msg)
{
    vfh_clear_bins();

    pcl::PointCloud<pcl::PointXYZ> cloud;
    pcl::fromROSMsg(*msg, cloud);

    if (cloud.points.empty())
    {
        cal_min_distance();
        last_cloud_time = ros::Time::now();
        return;
    }


    // 【修改后】正常 odom 订阅负责锁存 O0；尚未锁存时不用该帧做避障。
    if (!flag_init_position)
    {
        cal_min_distance();
        ROS_WARN_THROTTLE(2.0, "[avoid] waiting for first odom to initialize O0");
        return;
    }

    float px = local_pos.pose.pose.position.x;
    float py = local_pos.pose.pose.position.y;
    float pz = local_pos.pose.pose.position.z;

    if (!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(pz))
    {
        cal_min_distance();
        last_cloud_time = ros::Time::now();
        return;
    }

    // 当前位置由 raw odom 转为 takeoff，后续距离、高度和方位计算全部使用同一坐标系。
    to_takeoff(&px, &py, &pz);

    for (const auto& p : cloud.points)
    {
        float x = p.x + world_offset_x;
        float y = p.y + world_offset_y;
        float z = p.z;

        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
            continue;

        if (fabs(z - pz) > z_band)
            continue;

        float dx = x - px;
        float dy = y - py;
        float r  = sqrt(dx * dx + dy * dy);

        if (r < min_obstacle_range || r > max_obstacle_range)
            continue;

        float bearing = atan2(dy, dx) * 180.0f / M_PI
                      - yaw * 180.0f / M_PI;

        while (bearing < 0.0f)    bearing += 360.0f;
        while (bearing >= 360.0f) bearing -= 360.0f;

        int bin = static_cast<int>(bearing);
        if (bin < 0) bin = 0;
        if (bin >= BIN_NUM) bin = BIN_NUM - 1;

        if (r < bin_range[bin])
            bin_range[bin] = r;
    }

    cal_min_distance();
    last_cloud_time = ros::Time::now();
}

// ---------------- VFH ----------------
bool vfh_choose_dir(int &best_dir)
{
    const int N = BIN_NUM;

    bool blocked[N];
    for (int i = 0; i < N; i++)
        blocked[i] = (bin_range[i] < vfh_d_safe);

    bool blocked2[N];
    for (int i = 0; i < N; i++)
    {
        blocked2[i] = false;
        for (int k = -vfh_delta; k <= vfh_delta; k++)
        {
            int j = (i + k + N) % N;
            if (blocked[j])
            {
                blocked2[i] = true;
                break;
            }
        }
    }

    std::vector<std::pair<int,int>> valleys;
    int start = -1;

    for (int i = 0; i < N; i++)
    {
        if (!blocked2[i] && start < 0)
            start = i;

        if (blocked2[i] && start >= 0)
        {
            valleys.push_back({start, i - 1});
            start = -1;
        }
    }

    if (start >= 0)
    {
        if (!valleys.empty() && valleys[0].first == 0)
            valleys[0].first = start - N;
        else
            valleys.push_back({start, N - 1});
    }

    if (valleys.empty())
        return false;

    // 目标方向固定为机头 0°
    const float target_body_deg = 0.0f;

    if (!vfh_inited)
    {
        vfh_last_dir = 0;
        vfh_inited   = true;
    }

    float best_cost = 1e9f;
    int   best      = 0;

    for (auto& v : valleys)
    {
        int cand[3] = {v.first, (v.first + v.second) / 2, v.second};

        for (int c : cand)
        {
            float d1 = fabs((float)c - target_body_deg);
            if (d1 > 180.0f) d1 = 360.0f - d1;

            float d2 = fabs((float)c - (float)vfh_last_dir);
            if (d2 > 180.0f) d2 = 360.0f - d2;

            float cost = vfh_w_target * d1 + vfh_w_prev * d2;

            if (vfh_w_clear > 0.0f)
            {
                int idx = (c % N + N) % N;
                float d = bin_range[idx];
                if (d < 0.01f) d = 0.01f;
                cost += vfh_w_clear * (1.0f / d);
            }

            if (cost < best_cost)
            {
                best_cost = cost;
                best      = c;
            }
        }
    }

    vfh_last_dir = best;
    best_dir     = best;
    return true;
}

void vfh_offset(float &offset_x, float &offset_y)
{
    offset_x = 0.0f;
    offset_y = 0.0f;

    if (distance_c >= R_outside)
    {
        flag_collision_avoidance = false;
        return;
    }

    flag_collision_avoidance = true;

    int best_dir = 0;
    if (!vfh_choose_dir(best_dir))
        return;

    float rad = best_dir * M_PI / 180.0f;

    // 与机头方向的差：0° -> 0，向左/右 -> 有分量
    float bx = cos(rad) - 1.0f;
    float by = sin(rad);

    float mag = sqrt(bx * bx + by * by);
    if (mag < 1e-6f)
        return;

    bx /= mag;
    by /= mag;

    // 越近，偏移越大
    float scale = (R_outside - distance_c) / R_outside;
    if (scale < 0.0f) scale = 0.0f;
    if (scale > 1.0f) scale = 1.0f;

    float off = max_offset * scale;

    // 机体系 -> 本地 ENU
    offset_x = (cos(yaw) * bx - sin(yaw) * by) * off;
    offset_y = (sin(yaw) * bx + cos(yaw) * by) * off;
}

// ---------------- main ----------------
int main(int argc, char** argv)
{
    ros::init(argc, argv, "avoidance_node");
    ros::NodeHandle nh;

    std::string cloud_topic  = "/pipeline_denoised";
    std::string phase_topic  = "/mission/phase";
    std::string offset_topic = "/avoid/offset";

    nh.param<std::string>("cloud_topic", cloud_topic, "/pipeline_denoised");
    nh.param<std::string>("phase_topic", phase_topic, "/mission/phase");
    nh.param<std::string>("offset_topic", offset_topic, "/avoid/offset");

    nh.param<float>("R_outside", R_outside, 1.20f);
    nh.param<float>("max_offset", max_offset, 0.50f);

    nh.param<float>("vfh_d_safe", vfh_d_safe, 1.00f);
    nh.param<int>  ("vfh_delta", vfh_delta, 10);
    nh.param<float>("vfh_w_target", vfh_w_target, 1.0f);
    nh.param<float>("vfh_w_prev", vfh_w_prev, 0.5f);
    nh.param<float>("vfh_w_clear", vfh_w_clear, 0.3f);

    nh.param<float>("z_band", z_band, 0.30f);
    nh.param<float>("min_obstacle_range", min_obstacle_range, 0.25f);
    nh.param<float>("max_obstacle_range", max_obstacle_range, 8.00f);

    nh.param<float>("world_offset_x", world_offset_x, 0.0f);
    nh.param<float>("world_offset_y", world_offset_y, 0.0f);

    ros::Subscriber phase_sub =
        nh.subscribe<std_msgs::String>(phase_topic, 10, phase_cb);
    ros::Subscriber odom_sub =
        nh.subscribe<nav_msgs::Odometry>("/mavros/local_position/odom", 10, local_pos_cb);
    ros::Subscriber cloud_sub =
        nh.subscribe<sensor_msgs::PointCloud2>(cloud_topic, 10, cloud_cb);

    ros::Publisher offset_pub =
        nh.advertise<geometry_msgs::Vector3>(offset_topic, 10);

    ros::Rate rate(10.0);

    std::cout << "avoidance_node (VFH) started" << std::endl;
    std::cout << "  cloud : " << cloud_topic << std::endl;
    std::cout << "  phase : " << phase_topic << std::endl;
    std::cout << "  offset: " << offset_topic << std::endl;
    std::cout << "  R_outside=" << R_outside
              << " d_safe=" << vfh_d_safe
              << " delta=" << vfh_delta
              << " max_offset=" << max_offset << std::endl;

    while (ros::ok())
    {
        float ox = 0.0f;
        float oy = 0.0f;

        bool cloud_ok = !last_cloud_time.isZero() &&
                        (ros::Time::now() - last_cloud_time).toSec() < 1.0;

        if (phase == "AVOID" && cloud_ok)
        {
            vfh_offset(ox, oy);
        }
        else
        {
            flag_collision_avoidance = false;
        }

        geometry_msgs::Vector3 msg;
        msg.x = ox;
        msg.y = oy;
        msg.z = 0.0f;
        offset_pub.publish(msg);

        int valid_bin = 0;
        for (int i = 0; i < BIN_NUM; i++)
            if (bin_range[i] < NO_OBSTACLE) valid_bin++;

        ROS_INFO_THROTTLE(0.5,
            "[avoid] phase=%-6s d=%.2f ang=%.0f dir=%d flag=%d "
            "off_takeoff_delta=(%.2f,%.2f) bins=%d pos_raw_odom=(%.2f,%.2f,%.2f) yaw=%.0f",
            phase.c_str(), distance_c, angle_c, vfh_last_dir,
            flag_collision_avoidance ? 1 : 0,
            ox, oy, valid_bin,
            local_pos.pose.pose.position.x,
            local_pos.pose.pose.position.y,
            local_pos.pose.pose.position.z,
            yaw * 180.0f / M_PI);

        ros::spinOnce();
        rate.sleep();
    }

    return 0;
}
