#pragma once

#include <cmath>
#include <map>
#include <string>

#include <ros/ros.h>
#include <std_msgs/String.h>
#include <std_msgs/Float32.h>
#include <geometry_msgs/Vector3.h>
#include <geometry_msgs/PoseStamped.h> // 【新增】接收你的环心
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/PositionTarget.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <nav_msgs/Odometry.h>
#include <tf/transform_datatypes.h>

// 【删除】原来这里有一行 #include <pointcloud_hu/cloudpoint_msg_set.h>，直接删掉！

// ==================== 相关参数 ====================
#define ALTITUDE         1.2f
#define VISION_ALTITUDE  1.4f
#define SCAN_NUM         3
#define SCAN_SAMPLES     8

// 点云/环心是 Gazebo 世界系；odom = world + (WORLD_TO_LOCAL_X, WORLD_TO_LOCAL_Y)
#define WORLD_TO_LOCAL_X  9.5f
#define WORLD_TO_LOCAL_Y  4.0f

// ... 以下到 “队友数据” 之前的部分保持原样 ...
mavros_msgs::PositionTarget setpoint_raw;
mavros_msgs::State current_state;
tf::Quaternion quat;
nav_msgs::Odometry local_pos;
double roll, pitch, yaw;
float init_position_x_take_off = 0;
float init_position_y_take_off = 0;
float init_position_z_take_off = 0;
float init_yaw_take_off = 0;
bool flag_init_position = false;
ros::ServiceClient set_mode_client;

void state_cb(const mavros_msgs::State::ConstPtr &msg) {
	current_state = *msg;
}
void local_pos_cb(const nav_msgs::Odometry::ConstPtr &msg) {
	local_pos = *msg;
	tf::quaternionMsgToTF(local_pos.pose.pose.orientation, quat);
	tf::Matrix3x3(quat).getRPY(roll, pitch, yaw);
	if (flag_init_position == false && (local_pos.pose.pose.position.z != 0)) {
		init_position_x_take_off = local_pos.pose.pose.position.x;
		init_position_y_take_off = local_pos.pose.pose.position.y;
		init_position_z_take_off = local_pos.pose.pose.position.z;
		init_yaw_take_off = yaw;
		flag_init_position = true;
	}
}
bool data_fresh(ros::Time t, double timeout) {
	return !t.isZero() && (ros::Time::now() - t).toSec() < timeout;
}

// ==================== 队友数据（订阅）====================
geometry_msgs::Vector3 avoid_offset;
ros::Time avoid_time;
void avoid_cb(const geometry_msgs::Vector3::ConstPtr &msg) {
	avoid_offset = *msg;
	avoid_time = ros::Time::now();
}

// 【核心修改】接收你的平滑坐标
geometry_msgs::PoseStamped gate_center_msg; 
ros::Time gate_time;                        

void gate_cb(const geometry_msgs::PoseStamped::ConstPtr &msg) {
	gate_center_msg = *msg;
	gate_time = ros::Time::now();
}

bool get_ring_center(float &x, float &y, float &z) {
    if (gate_center_msg.header.frame_id == "") return false;
	x = gate_center_msg.pose.position.x;
	y = gate_center_msg.pose.position.y;
	z = gate_center_msg.pose.position.z;
	return true;
}

// ... 中间视觉的代码保持原样 ...

// ==================== 位置巡航 ====================
bool mission_pos_cruise(float x, float y, float z, float target_yaw, float error_max) {
	setpoint_raw.type_mask = 8 + 16 + 32 + 64 + 128 + 256 + 512 + 2048;
	setpoint_raw.coordinate_frame = 1;
	setpoint_raw.position.x = x + init_position_x_take_off;
	setpoint_raw.position.y = y + init_position_y_take_off;
	setpoint_raw.position.z = z + init_position_z_take_off;
	setpoint_raw.yaw = target_yaw;

	if (fabs(local_pos.pose.pose.position.x - x - init_position_x_take_off) < error_max &&
		fabs(local_pos.pose.pose.position.y - y - init_position_y_take_off) < error_max &&
		fabs(local_pos.pose.pose.position.z - z - init_position_z_take_off) < error_max &&
		fabs(yaw - target_yaw) < 0.15) {
		return true;
	}
	return false;
}

// ... 悬停、计时器、降落代码保持原样 ...

// ==================== 避障巡航 ====================
bool mission_avoid_cruise(float x, float y, float z, float target_yaw, float error_max) {
	if (data_fresh(avoid_time, 0.5)) {
		x += avoid_offset.x;
		y += avoid_offset.y;
	}
	return mission_pos_cruise(x, y, z, target_yaw, error_max);
}

// ==================== 穿环 ====================
#define RING_ALT         1.2f      
#define RING_CROSS_DIST  1.6f      

float ring_cx = 0, ring_cy = 0, ring_cz = 0;
bool ring_ready = false;

bool mission_align_ring(float fallback_x, float fallback_y, float error_max) {
	if (ring_ready) return true;

	float gx = 0, gy = 0, gz = 0;
	// 只要拿到了你的平滑坐标，直接利用
	if (data_fresh(gate_time, 1.0) && get_ring_center(gx, gy, gz)) {
		ring_cx = gx + WORLD_TO_LOCAL_X;      // 假设你发来的是世界系，主控转 odom
		ring_cy = gy + WORLD_TO_LOCAL_Y;      
		ring_cz = gz;
		ring_ready = true;
		ROS_INFO("接收到平滑环心 world(%.2f, %.2f) -> odom(%.2f, %.2f)", gx, gy, ring_cx, ring_cy);
	} else {
		ring_cx = fallback_x;
		ring_cy = fallback_y;
		ring_cz = RING_ALT;
		ROS_WARN_THROTTLE(2.0, "无环心数据，按降级点 (%.1f, %.1f) 对准", fallback_x, fallback_y);
	}

	if (mission_pos_cruise(ring_cx - init_position_x_take_off,
						   ring_cy - init_position_y_take_off,
						   RING_ALT, 0, error_max)) {
		ROS_INFO("已对准环心，准备穿越");
		return true;
	}
	return false;
}

bool ring_crossed = false;
bool mission_cross_ring(float error_max) {
	if (ring_crossed) return true;

	float tx = ring_cx + RING_CROSS_DIST - init_position_x_take_off;
	float ty = ring_cy - init_position_y_take_off;

    // 【关键修复】穿环的时候，直接发位置指令硬穿！千万别加避障偏移！
	if (mission_pos_cruise(tx, ty, RING_ALT, 0, error_max)) {
		ROS_INFO("=== 穿环完成 ===");
		ring_crossed = true;
		return true;
	}
	return false;
}
// ... 后面二维码和扫描代码保持原样 ...
