#pragma once

#include <cmath>
#include <map>
#include <string>

#include <ros/ros.h>
#include <std_msgs/String.h>
#include <std_msgs/Float32.h>
#include <geometry_msgs/Vector3.h>
<<<<<<< HEAD
#include <geometry_msgs/PoseStamped.h>
=======
#include <geometry_msgs/PoseStamped.h> // 【新增】接收你的环心
>>>>>>> 85248d41bdbd44d8e3fe2f06e99ad3c45f923cec
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/PositionTarget.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <nav_msgs/Odometry.h>
#include <tf/transform_datatypes.h>

<<<<<<< HEAD
#include <pointcloud_hu/cloudpoint_msg_set.h>

// ==================== 相关参数 ====================
// 三套坐标：world / takeoff / raw odom。
// 任务常量全部显式使用 takeoff，只在控制实现内转换目标副本。
// 这里，我们环高实际上是world系1.2，换算到takeoff是1.1
#define ALTITUDE         1.1f
#define VISION_ALTITUDE  1.3f
#define SCAN_NUM         3
#define SCAN_SAMPLES     8
// 三次速度曲线参数
#define MISSION_V_MAX    0.6f
#define MISSION_A_MAX    0.3f

// ==================== 环区范围（takeoff 坐标）====================


#define RING_ALT         1.1f
#define RING_PRE_DIST    1.3f      // 环前点：环心前 1.3m
#define RING_POST_DIST   1.2f      // 环后点：环心后 1.2m
#define RING_WAIT_TIME   10.0      // 等环心最长时间
#define RING_STAGE_TIME  15.0      // 每段超时


// 环区范围（takeoff）
#define RING_ENTRY_X   7.8f
#define RING_ENTRY_Y  -0.5f
//随机环心 takeoff x∈[8.5,11.0]、y∈[-1.3,0.3]，降级取范围中点。
#define RING_FALLBACK_X 9.75f
#define RING_FALLBACK_Y -0.5f
#define RING_X_MIN     7.0f
#define RING_X_MAX    12.0f
#define RING_Y_MIN    -1.40f
#define RING_Y_MAX     0.40f

float ring_cx = 0, ring_cy = 0, ring_z = RING_ALT;
bool  ring_ready = false;

// ==================== 飞控状态 ====================
mavros_msgs::PositionTarget setpoint_raw;
mavros_msgs::State current_state;

tf::Quaternion quat;
nav_msgs::Odometry local_pos;
double roll, pitch, yaw;

=======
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
>>>>>>> 85248d41bdbd44d8e3fe2f06e99ad3c45f923cec
float init_position_x_take_off = 0;
float init_position_y_take_off = 0;
float init_position_z_take_off = 0;
float init_yaw_take_off = 0;
bool flag_init_position = false;
<<<<<<< HEAD

ros::ServiceClient set_mode_client;

void state_cb(const mavros_msgs::State::ConstPtr &msg)
{
	current_state = *msg;
}

void local_pos_cb(const nav_msgs::Odometry::ConstPtr &msg)
{
	local_pos = *msg;
	tf::quaternionMsgToTF(local_pos.pose.pose.orientation, quat);
	tf::Matrix3x3(quat).getRPY(roll, pitch, yaw);
	//这里我直接在第一次调用的时候锁。因为我们发布launch的时候已经准备起飞了，飞机不会动了，因此是准的。如果我们在起飞一瞬间锁，由于rosrate，我们的init会不严谨！
	if (!flag_init_position)
	{
=======
ros::ServiceClient set_mode_client;

void state_cb(const mavros_msgs::State::ConstPtr &msg) {
	current_state = *msg;
}
void local_pos_cb(const nav_msgs::Odometry::ConstPtr &msg) {
	local_pos = *msg;
	tf::quaternionMsgToTF(local_pos.pose.pose.orientation, quat);
	tf::Matrix3x3(quat).getRPY(roll, pitch, yaw);
	if (flag_init_position == false && (local_pos.pose.pose.position.z != 0)) {
>>>>>>> 85248d41bdbd44d8e3fe2f06e99ad3c45f923cec
		init_position_x_take_off = local_pos.pose.pose.position.x;
		init_position_y_take_off = local_pos.pose.pose.position.y;
		init_position_z_take_off = local_pos.pose.pose.position.z;
		init_yaw_take_off = yaw;
		flag_init_position = true;
	}
}
<<<<<<< HEAD

// ==================== 通用工具 ====================
bool data_fresh(ros::Time t, double timeout)
{
	return !t.isZero() && (ros::Time::now() - t).toSec() < timeout;
}


//坐标系转换（takeoff -> odom）
void to_odom(float &x, float &y, float &z)
{
	x += init_position_x_take_off;
	y += init_position_y_take_off;
	z += init_position_z_take_off;
}


// ==================== 队友数据（订阅）====================
geometry_msgs::Vector3 avoid_offset;
ros::Time avoid_time;
void avoid_cb(const geometry_msgs::Vector3::ConstPtr &msg)
{
=======
bool data_fresh(ros::Time t, double timeout) {
	return !t.isZero() && (ros::Time::now() - t).toSec() < timeout;
}

// ==================== 队友数据（订阅）====================
geometry_msgs::Vector3 avoid_offset;
ros::Time avoid_time;
void avoid_cb(const geometry_msgs::Vector3::ConstPtr &msg) {
>>>>>>> 85248d41bdbd44d8e3fe2f06e99ad3c45f923cec
	avoid_offset = *msg;
	avoid_time = ros::Time::now();
}

<<<<<<< HEAD
pointcloud_hu::cloudpoint_msg_set gate_msg;   // ← 缓存整条消息
ros::Time gate_time;                          // ← 收到时间

void gate_cb(const pointcloud_hu::cloudpoint_msg_set::ConstPtr &msg)
{
	gate_msg = *msg;
	gate_time = ros::Time::now();
}
bool get_ring_center(float &x, float &y, float &z)
{
	if (gate_msg.watpoints.empty())
		return false;

	for (size_t i = 0; i < gate_msg.watpoints.size(); i++)
	{
		const pointcloud_hu::PointWithNote &w = gate_msg.watpoints[i];
		if (i == 0 || w.note == "ring_center")
		{
			x = w.point.x;
			y = w.point.y;
			z = w.point.z;
		}
		if (w.note == "ring_center")
			break;
	}
	return true;
}
float gate_width = 0;
ros::Time gate_width_time;
void gate_width_cb(const std_msgs::Float32::ConstPtr &msg)
{
	gate_width = msg->data;
	gate_width_time = ros::Time::now();
}

// ==================== 视觉数据（订阅）====================
std::string vision_qr = "";
std::string vision_pad = "";
ros::Time vision_qr_time;
ros::Time vision_pad_time;

void vision_qr_cb(const std_msgs::String::ConstPtr &msg)
{
	vision_qr = msg->data;
	vision_qr_time = ros::Time::now();
}

void vision_pad_cb(const std_msgs::String::ConstPtr &msg)
{
	vision_pad = msg->data;
	vision_pad_time = ros::Time::now();
}

//这个函数我直接改了，因为老是飞过头，我改成了我第二关写的一个速度函数。
/*
bool mission_pos_cruise_flag = false;
bool mission_pos_cruise(float x, float y, float z, float target_yaw, float error_max)
{
	float odom_x = x, odom_y = y, odom_z = z;
	float odom_x_now = local_pos.pose.pose.position.x;
	float odom_y_now = local_pos.pose.pose.position.y;
	float odom_z_now = local_pos.pose.pose.position.z;
	to_odom(odom_x, odom_y, odom_z);
	setpoint_raw.type_mask = 8 + 16 + 32 + 64 + 128 + 256 + 512 + 2048;
	setpoint_raw.coordinate_frame = 1;
	setpoint_raw.position.x = odom_x;
	setpoint_raw.position.y = odom_y;
	setpoint_raw.position.z = odom_z;
	setpoint_raw.yaw = target_yaw;
	if (fabs(odom_x_now - odom_x) < error_max &&
		fabs(odom_y_now - odom_y) < error_max &&
		fabs(odom_z_now - odom_z) < error_max &&
		fabs(yaw - target_yaw) < 0.15)
	{
		return true;
	}
	return false;
}
*/

// 【新增】条件必须连续成立 1 秒；任一时刻不满足就重新计时。
class ContinuousCheck1s
{
public:
	ros::Time since;
	bool update(bool condition)
	{
		ros::Time now = ros::Time::now();
		if (!condition)
		{
			since = ros::Time(0);
			return false;
		}
		if (since.isZero() || now < since)
		{
			since = now;
			return false;
		}
		return (now - since).toSec() >= 1.0;
	}
	void reset()
	{
		since = ros::Time(0);
	}
};

ContinuousCheck1s mission_arrival_check;

// 【新增】三次速度律状态，来源为 pointcloud_hu.h 的 mission_velicity_cruise。
bool d_init_flag = false;
double d0 = 0.0;
double d_raw = 0.0;
double set_V_max = 0.0;

void mission_reset_navigation_state()
{
	d_init_flag = false;
	mission_arrival_check.reset();
}

// 【新增】识别固定目标切换；动态避障目标只重置到位计时，不重算整段速度曲线。
float nav_last_target_x = 0.0f;
float nav_last_target_y = 0.0f;
float nav_last_target_z = 0.0f;
bool nav_last_target_valid = false;

// 【修改后】底层只接收 raw odom；速度是 ENU 位移方向，不做 O0 平移。
bool mission_velicity_cruise(float x, float y, float z, float target_yaw,
							 float error_max, float V_max, float A_max,
							 bool dynamic_target = false)
{
	float target_change_x = x - nav_last_target_x;
	float target_change_y = y - nav_last_target_y;
	float target_change_z = z - nav_last_target_z;
	float target_change = sqrt(target_change_x * target_change_x +
							   target_change_y * target_change_y +
							   target_change_z * target_change_z);
	if (!nav_last_target_valid || (!dynamic_target && target_change > 1e-6f))
	{
		mission_reset_navigation_state();
	}
	else if (dynamic_target && target_change > 0.05f)
	{
		mission_arrival_check.reset();
	}
	nav_last_target_x = x;
	nav_last_target_y = y;
	nav_last_target_z = z;
	nav_last_target_valid = true;

	if (error_max < 0.01f) error_max = 0.01f;
	double now_distance_x = x - local_pos.pose.pose.position.x;
	double now_distance_y = y - local_pos.pose.pose.position.y;
	double now_distance_z = z - local_pos.pose.pose.position.z;
	double d = sqrt(now_distance_x * now_distance_x +
					now_distance_y * now_distance_y +
					now_distance_z * now_distance_z);

	bool in_position =
		fabs(now_distance_x) < error_max &&
		fabs(now_distance_y) < error_max &&
		fabs(now_distance_z) < error_max;
	double yaw_error = atan2(sin(target_yaw - yaw), cos(target_yaw - yaw));
	bool arrival_condition = in_position && fabs(yaw_error) < 0.15;
	// 【原始代码，已注释保留】
	// bool arrived = mission_arrival_check.update(in_position && fabs(yaw_error) < 0.15);
	// 【修改后】仅动态避障目标取消稳定 1 秒；其他位置控制仍须连续到位 1 秒。
	bool arrived = false;
	if (dynamic_target)
	{
		mission_arrival_check.reset();
		arrived = arrival_condition;
	}
	else
	{
		arrived = mission_arrival_check.update(arrival_condition);
	}

	// 忽略位置、加速度和 yaw_rate，使用 velocity + yaw。
	setpoint_raw.type_mask = 1 + 2 + 4 + 64 + 128 + 256 + 2048;
	setpoint_raw.coordinate_frame = 1;
	setpoint_raw.yaw = target_yaw;

	if (V_max < 0.05f) V_max = 0.05f;
	if (A_max < 0.05f) A_max = 0.05f;

	if (in_position)
	{
		// 到位确认期间持续发零速度，离开误差带后重新规划剩余距离。
		setpoint_raw.velocity.x = 0;
		setpoint_raw.velocity.y = 0;
		setpoint_raw.velocity.z = 0;
		d_init_flag = false;
	}
	else
	{
		if (!d_init_flag)
		{
			d0 = (0.990209 * V_max * V_max) / A_max;
			d_raw = d;
			if (d_raw < d0)
			{
				d0 = d_raw;
				set_V_max = sqrt((d0 * A_max) / 0.990209);
			}
			else
			{
				set_V_max = V_max;
			}
			d_init_flag = true;
		}

		double want_v = set_V_max;
		if (d < d0)
		{
			double ratio = d / d0;
			want_v = set_V_max * (3 * ratio * ratio - 2 * ratio * ratio * ratio);
		}

		// 【原始代码，已注释保留】
		// 原三次曲线在末端与 d² 成正比，冲过目标但仍在误差带外时，修正速度会趋近于零。
		// 【修改后】末端 0.8m 内加入比例趋近和最低修正速度；进入误差带后仍走上面的零速度分支。
		if (d < 0.8)
		{
			double terminal_v = 0.8 * d;
			if (terminal_v < 0.10) terminal_v = 0.10;
			if (terminal_v > 0.35) terminal_v = 0.35;
			if (terminal_v > set_V_max) terminal_v = set_V_max;
			if (want_v < terminal_v) want_v = terminal_v;
		}

		setpoint_raw.velocity.x = want_v * now_distance_x / d;
		setpoint_raw.velocity.y = want_v * now_distance_y / d;
		setpoint_raw.velocity.z = want_v * now_distance_z / d;
	}

	double cmd_speed = sqrt(setpoint_raw.velocity.x * setpoint_raw.velocity.x +
							setpoint_raw.velocity.y * setpoint_raw.velocity.y +
							setpoint_raw.velocity.z * setpoint_raw.velocity.z);
	
	
	ROS_INFO_THROTTLE(0.5,
		"set_V=(%.3f,%.3f,%.3f) |v|=%.3f "
		"now_takeoff=(%.2f,%.2f,%.2f) target_takeoff=(%.2f,%.2f,%.2f) ",
		setpoint_raw.velocity.x, setpoint_raw.velocity.y, setpoint_raw.velocity.z, cmd_speed,
		local_pos.pose.pose.position.x - init_position_x_take_off, local_pos.pose.pose.position.y - init_position_y_take_off,
		local_pos.pose.pose.position.z - init_position_z_take_off, x - init_position_x_take_off, y - init_position_y_take_off, z - init_position_z_take_off);
	return arrived;
}

// 【修改后】任务层显式传 takeoff，仅转换目标副本；普通航点与精细航点可分别给速度参数。
bool mission_pos_cruise(float x, float y, float z, float target_yaw, float error_max,
						float V_max = MISSION_V_MAX, float A_max = MISSION_A_MAX,
						bool dynamic_target = false)
{
	float odom_x = x, odom_y = y, odom_z = z;
	to_odom(odom_x, odom_y, odom_z);
	return mission_velicity_cruise(odom_x, odom_y, odom_z, target_yaw,
								   error_max, V_max, A_max, dynamic_target);
}

// ==================== 悬停 ====================
bool hover_started = false;
ros::Time hover_last_time;
float hover_x = 0, hover_y = 0, hover_z = 0, hover_yaw = 0;
bool hover(float time_duration)
{
	if (!hover_started)
	{
		hover_last_time = ros::Time::now();
		hover_started = true;
		//直接锁odom就好了
		hover_x = local_pos.pose.pose.position.x;
		hover_y = local_pos.pose.pose.position.y;
		hover_z = local_pos.pose.pose.position.z;
		hover_yaw = yaw;
	}
	ros::Duration elapsed = ros::Time::now() - hover_last_time;
	// 
	// setpoint_raw.type_mask = 8 + 16 + 32 + 64 + 128 + 256 + 512 + 2048;
	// setpoint_raw.coordinate_frame = 1;
	// setpoint_raw.position.x = hover_x;
	// setpoint_raw.position.y = hover_y;
	// setpoint_raw.position.z = hover_z;
	// setpoint_raw.yaw = hover_yaw;

	// 直接把所有定位的底层都改成了速度函数了
	mission_velicity_cruise(hover_x, hover_y, hover_z, hover_yaw, 0.10f, MISSION_V_MAX, MISSION_A_MAX);
	if (elapsed.toSec() >= time_duration)
	{
		hover_started = false;
=======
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
>>>>>>> 85248d41bdbd44d8e3fe2f06e99ad3c45f923cec
		return true;
	}
	return false;
}

<<<<<<< HEAD
// ==================== 非阻塞计时器 ====================
ros::Time last_time;
bool lib_time_init_flag = true;
bool lib_time_record_func(float duration, ros::Time current_time)
{
	if (lib_time_init_flag)
	{
		last_time = current_time;
		lib_time_init_flag = false;
	}
	if ((current_time - last_time).toSec() >= duration)
	{
		lib_time_init_flag = true;
		return true;
	}
	return false;
}

// ==================== 降落（AUTO.LAND）====================
bool land_requested = false;
ros::Time land_start_time;
bool mission_auto_land()
{
	if (!land_requested)
	{
		mavros_msgs::SetMode sm;
		sm.request.custom_mode = "AUTO.LAND";
		if (set_mode_client.call(sm))
			ROS_INFO("请求 AUTO.LAND");
		else
			ROS_WARN("AUTO.LAND 请求失败");
		land_requested = true;
		land_start_time = ros::Time::now();
	}


	static ContinuousCheck1s landed_check;
	bool landed = landed_check.update(
		local_pos.pose.pose.position.z - init_position_z_take_off < 0.05f);
	if (landed || (ros::Time::now() - land_start_time).toSec() > 20.0)
	{
		ROS_INFO("降落完成");
		return true;
	}
	return false;
}

// ==================== 避障巡航（调用队友的 offset）====================
bool mission_avoid_cruise(float x, float y, float z, float target_yaw, float error_max)
{
	if (data_fresh(avoid_time, 0.5))
	{
		x += avoid_offset.x;
		y += avoid_offset.y;
	}
	else
	{
		ROS_WARN_THROTTLE(2.0, "无避障偏移数据，按名义点飞");
	}

	// offset 是动态目标：保留本航段曲线，进入误差范围立即通过，不要求稳定 1 秒。
	return mission_pos_cruise(x, y, z, target_yaw, error_max, MISSION_V_MAX, MISSION_A_MAX, true);
}

// ==================== 穿环（三步：进环区 → 对准 → 穿越）====================

// 【原始代码，已注释保留】
/*
bool mission_ring_move_to(float x, float y, float z, float error_max)
{
	float odom_x = x, odom_y = y, odom_z = z;
	to_odom(odom_x, odom_y, odom_z);
	setpoint_raw.type_mask = 8 + 16 + 32 + 64 + 128 + 256 + 512 + 2048;
	setpoint_raw.coordinate_frame = 1;
	setpoint_raw.position.x = odom_x;
	setpoint_raw.position.y = odom_y;
	setpoint_raw.position.z = odom_z;
	setpoint_raw.yaw = 0.0f;
	return fabs(local_pos.pose.pose.position.x - odom_x) < error_max &&
		   fabs(local_pos.pose.pose.position.y - odom_y) < error_max &&
		   fabs(local_pos.pose.pose.position.z - odom_z) < error_max;
}
*/

// 穿环也使用三次速度曲线；takeoff 只在这里转换一次，精细速度防止冲过环后点。
bool mission_ring_move_to(float x, float y, float z, float error_max)
{
	return mission_pos_cruise(x, y, z, 0.0f, error_max, MISSION_V_MAX, MISSION_A_MAX);
}

// ---------- ① 取环心（等 + 校验 + 降级）----------
bool mission_ring_prepare(float error_max)
{
	static ros::Time wait_start(0);

	if (ring_ready)
		return true;

	float x = 0, y = 0, z = 0;

	if (data_fresh(gate_time, 1.0) && get_ring_center(x, y, z))
	{

		// 我已经在点云里面做过坐标转换了：这里改了
		if (x > RING_X_MIN && x < RING_X_MAX &&
			y > RING_Y_MIN && y < RING_Y_MAX)
		{
			ring_cx = x;
			ring_cy = y;
			ring_z  = (z > 0.6f && z < 1.8f) ? z : RING_ALT;
			ring_ready = true;

			ROS_INFO("环心 takeoff(%.2f,%.2f) 高度%.2f [合法]",
					 x, y, ring_z);
			// 【修改后】从环区入口切换到环前点时，清除上一段速度曲线和到位计时。
			mission_reset_navigation_state();
			return true;
		}

		ROS_WARN_THROTTLE(1.0, "环心 takeoff(%.2f,%.2f) 不在环区，判为误检", x, y);
	}

	// 没拿到：先飞到环区入口悬停等待
	if (wait_start.isZero())
		wait_start = ros::Time::now();

	mission_ring_move_to(RING_ENTRY_X, RING_ENTRY_Y, RING_ALT, error_max);

	if ((ros::Time::now() - wait_start).toSec() < RING_WAIT_TIME)
	{
		ROS_WARN_THROTTLE(1.0, "等待合法环心...");
		return false;
	}

	// 【原始代码，已注释保留】
	// ring_cx = RING_ENTRY_X;
	// ring_cy = RING_ENTRY_Y;
	// ring_z  = RING_ALT;
	// ring_ready = true;
	// ROS_WARN("等环心超时，用环区中线 (%.1f, %.1f) 降级", RING_ENTRY_X, RING_ENTRY_Y);
	// 【修改后】入口在真实环区之前，不能冒充环心；超时使用随机环心范围中点。
	ring_cx = RING_FALLBACK_X;
	ring_cy = RING_FALLBACK_Y;
	ring_z  = RING_ALT;
	ring_ready = true;
	ROS_WARN("等环心超时，用环心范围中点 (%.2f, %.2f) 降级", RING_FALLBACK_X, RING_FALLBACK_Y);
	// 【修改后】降级目标改变，不能复用入口航段的 d0/set_V_max。
	mission_reset_navigation_state();
	return true;
}

// ---------- ② 飞到环前点 ----------
bool mission_ring_approach(float error_max)
{
	static ros::Time t0(0);
	if (t0.isZero()) t0 = ros::Time::now();

	float px = ring_cx - RING_PRE_DIST;
	float py = ring_cy;

	if (mission_ring_move_to(px, py, ring_z, error_max))
	{
		ROS_INFO("=== 已到环前点 (%.2f, %.2f) ===", px, py);
		return true;
	}


	float log_current_x = local_pos.pose.pose.position.x - init_position_x_take_off;
	float log_current_y = local_pos.pose.pose.position.y - init_position_y_take_off;
	ROS_INFO_THROTTLE(1.0, "飞向环前点 takeoff(%.2f, %.2f)，当前 takeoff(%.2f, %.2f)",
					  px, py, log_current_x, log_current_y);

	if ((ros::Time::now() - t0).toSec() > RING_STAGE_TIME)
	{
		ROS_WARN("环前点超时，强制继续");
		// 【修改后】超时切换目标也必须重置速度曲线。
		mission_reset_navigation_state();
=======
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
>>>>>>> 85248d41bdbd44d8e3fe2f06e99ad3c45f923cec
		return true;
	}
	return false;
}

<<<<<<< HEAD
// ---------- ③ 飞到环后点（穿过）----------
bool mission_ring_through(float error_max)
{
	static ros::Time t0(0);
	if (t0.isZero()) t0 = ros::Time::now();

	float qx = ring_cx + RING_POST_DIST;
	float qy = ring_cy;

	bool arrived = mission_ring_move_to(qx, qy, ring_z, error_max);


	// 、环后目标点已内含持续 1 秒判定；越过环面路径也必须连续保持 1 秒。
	float rel_x = local_pos.pose.pose.position.x - init_position_x_take_off;
	static ContinuousCheck1s ring_cross_check;
	bool crossed = ring_cross_check.update(rel_x > ring_cx + 0.10f);
	if (arrived || crossed)
	{
		ROS_INFO("=== 穿环完成并稳定 1 秒 x=%.2f（环心 x=%.2f）===", rel_x, ring_cx);
		ring_cross_check.reset();
		mission_reset_navigation_state();
		return true;
	}

	ROS_INFO_THROTTLE(1.0, "穿越中 x=%.2f / 环心 %.2f / 目标 %.2f",
					  rel_x, ring_cx, qx);

	if ((ros::Time::now() - t0).toSec() > RING_STAGE_TIME)
	{
		ROS_WARN("穿环超时（x=%.2f），强制继续", rel_x);
		// 【修改后】穿环超时进入二维码航段前重置速度曲线。
		mission_reset_navigation_state();
=======
bool ring_crossed = false;
bool mission_cross_ring(float error_max) {
	if (ring_crossed) return true;

	float tx = ring_cx + RING_CROSS_DIST - init_position_x_take_off;
	float ty = ring_cy - init_position_y_take_off;

    // 【关键修复】穿环的时候，直接发位置指令硬穿！千万别加避障偏移！
	if (mission_pos_cruise(tx, ty, RING_ALT, 0, error_max)) {
		ROS_INFO("=== 穿环完成 ===");
		ring_crossed = true;
>>>>>>> 85248d41bdbd44d8e3fe2f06e99ad3c45f923cec
		return true;
	}
	return false;
}
<<<<<<< HEAD
// ==================== 二维码解码 =====================
std::string qr_name = "";
bool mission_qr_decode(float x, float y, float z, float error_max)
{
	if (!mission_pos_cruise(x, y, z, 0, error_max))
	{
		return false;
	}
	if (!data_fresh(vision_qr_time, 5.0) || vision_qr.empty())
	{
		ROS_INFO_THROTTLE(1.0, "悬停等待二维码...");
		return false;
	}
	qr_name = vision_qr;
	ROS_INFO("QR 解出：%s", qr_name.c_str());
	return true;
}

// ==================== 扫描一块板 =====================
int scan_idx = 0;
int scan_samples = 0;
std::map<std::string, int> scan_votes;
std::map<std::string, std::pair<float, float> > pad_map;

void mission_scan_reset()
{
	scan_votes.clear();
	scan_samples = 0;
	lib_time_init_flag = true;
}

void mission_scan_begin()
{
	scan_idx = 0;
	pad_map.clear();
	mission_scan_reset();
}

// 扫一个点：到位后每 0.5 秒采一票，采满 SCAN_SAMPLES 后结算
bool mission_scan_point(float x, float y, float z, float error_max)
{

	// 【原始代码，已注释保留】
	/*
	float odom_x = x, odom_y = y, odom_z = z;
	to_odom(odom_x, odom_y, odom_z);
	setpoint_raw.type_mask = 8 + 16 + 32 + 64 + 128 + 256 + 512 + 2048;
	setpoint_raw.coordinate_frame = 1;
	setpoint_raw.position.x = odom_x;
	setpoint_raw.position.y = odom_y;
	setpoint_raw.position.z = odom_z;
	setpoint_raw.yaw = 0;
	bool arrived =
		fabs(local_pos.pose.pose.position.x - odom_x) < error_max &&
		fabs(local_pos.pose.pose.position.y - odom_y) < error_max &&
		fabs(local_pos.pose.pose.position.z - odom_z) < error_max;
	if (!arrived)
	{
		return false;
	}
	*/

	// 【修改后】扫描点同样先转 raw odom 并连续到位 1 秒，确认期间保持零速度再开始采样。
	if (!mission_pos_cruise(x, y, z, 0.0f, error_max, MISSION_V_MAX, MISSION_A_MAX))
	{
		return false;
	}

	// 每 0.5 秒采一票
	if (lib_time_record_func(0.5, ros::Time::now()) &&
		data_fresh(vision_pad_time, 1.5) && !vision_pad.empty())
	{
		scan_votes[vision_pad]++;
		scan_samples++;
		ROS_INFO("    采样 %d: %s", scan_samples, vision_pad.c_str());
	}

	if (scan_samples < SCAN_SAMPLES)
	{
		return false;
	}

	// 结算：票数最高，且要领先第二名
	std::string best;
	int best_n = 0, second_n = 0;
	for (std::map<std::string, int>::iterator it = scan_votes.begin(); it != scan_votes.end(); ++it)
	{
		if (it->second > best_n)
		{
			second_n = best_n;
			best_n = it->second;
			best = it->first;
		}
		else if (it->second > second_n)
		{
			second_n = it->second;
		}
	}

	if (best_n >= 5 && best_n > second_n)
	{
		pad_map[best] = std::make_pair(x, y);
		ROS_INFO("  位置 (%.1f, %.1f) = %s（%d/%d 票）", x, y, best.c_str(), best_n, scan_samples);
	}
	else
	{
		ROS_WARN("  位置 (%.1f, %.1f) 区分度不足，记为未知", x, y);
	}

	mission_scan_reset();
	return true;
}

// ==================== 三处互斥推断 + 选点 =====================
const char *ALL_PADS[3] = {"doubao", "qianwen", "pangu"};

void mission_deduce_missing(float (*pts)[3])
{
	if (pad_map.size() != 2)
	{
		return;
	}
	std::string missing = "";
	int miss_cnt = 0;
	for (int i = 0; i < 3; i++)
	{
		if (pad_map.find(ALL_PADS[i]) == pad_map.end())
		{
			missing = ALL_PADS[i];
			miss_cnt++;
		}
	}
	if (miss_cnt != 1)
	{
		return;
	}
	for (int i = 0; i < SCAN_NUM; i++)
	{
		bool used = false;
		for (std::map<std::string, std::pair<float, float> >::iterator it = pad_map.begin();
			 it != pad_map.end(); ++it)
		{
			if (fabs(it->second.first - pts[i][0]) < 0.1 &&
				fabs(it->second.second - pts[i][1]) < 0.1)
			{
				used = true;
				break;
			}
		}
		if (!used)
		{
			pad_map[missing] = std::make_pair(pts[i][0], pts[i][1]);
			ROS_INFO("  [一致性推断] 三处互斥，%s 必在 (%.1f, %.1f)",
					 missing.c_str(), pts[i][0], pts[i][1]);
			return;
		}
	}
}

// 选点：返回 true 表示找到了目标坐标
bool mission_select_image(float *out_x, float *out_y)
{
	std::map<std::string, std::pair<float, float> >::iterator it = pad_map.find(qr_name);
	if (it == pad_map.end())
	{
		ROS_WARN("QR=%s 没有对应图片", qr_name.c_str());
		return false;
	}
	*out_x = it->second.first;
	*out_y = it->second.second;
	ROS_INFO("QR=%s -> 目标 (%.1f, %.1f)", qr_name.c_str(), *out_x, *out_y);
	return true;
}

=======
// ... 后面二维码和扫描代码保持原样 ...
>>>>>>> 85248d41bdbd44d8e3fe2f06e99ad3c45f923cec
