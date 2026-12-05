#pragma once

#include <cmath>
#include <map>
#include <string>

#include <ros/ros.h>
#include <std_msgs/String.h>
#include <std_msgs/Float32.h>
#include <geometry_msgs/Vector3.h>
#include <geometry_msgs/PoseStamped.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/PositionTarget.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <nav_msgs/Odometry.h>
#include <tf/transform_datatypes.h>

#include <pointcloud_hu/cloudpoint_msg_set.h>

// ==================== 相关参数 ====================
//我改了坐标系。我们现在有三套坐标系：gazebo,odom,takeoff。gazebo是世界系，takeoff是以起飞点为原点的坐标系。我们统一使用takeoff坐标系。因为起飞位置不一定在odom原点！
//下面这些关于坐标的，全部都是起飞系，然后在函数里面完成到odom系的转化
#define ALTITUDE         1.2f
#define VISION_ALTITUDE  1.4f
#define SCAN_NUM         3
#define SCAN_SAMPLES     8

// ==================== 环区范围（takeoff 坐标）====================

#define RING_ALT         1.1f
#define RING_PRE_DIST    1.3f      // 环前点：环心前 1.3m
#define RING_POST_DIST   1.2f      // 环后点：环心后 1.2m
#define RING_WAIT_TIME   10.0      // 等环心最长时间
#define RING_STAGE_TIME  15.0      // 每段超时


// 环区范围（takeoff）
#define RING_ENTRY_X   7.8f
#define RING_ENTRY_Y  -0.5f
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

float init_position_x_take_off = 0;
float init_position_y_take_off = 0;
float init_position_z_take_off = 0;
float init_yaw_take_off = 0;
bool flag_init_position = false;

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
		init_position_x_take_off = local_pos.pose.pose.position.x;
		init_position_y_take_off = local_pos.pose.pose.position.y;
		init_position_z_take_off = local_pos.pose.pose.position.z;
		init_yaw_take_off = yaw;
		flag_init_position = true;
	}
}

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
	avoid_offset = *msg;
	avoid_time = ros::Time::now();
}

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

// ==================== 位置巡航（起飞点为原点）====================
bool mission_pos_cruise_flag = false;
bool mission_pos_cruise(float x, float y, float z, float target_yaw, float error_max)
{

	float odom_x = x, odom_y = y, odom_z = z;
	float odom_x_now = local_pos.pose.pose.position.x;
	float odom_y_now = local_pos.pose.pose.position.y;
	float odom_z_now = local_pos.pose.pose.position.z;
	//直接在函数里面修改了。其实本来也是实现了takeoff -> odom的转换，我只是把它全面化了
	to_odom(odom_x, odom_y, odom_z);

	// 控制位置和偏航角
	setpoint_raw.type_mask = 8 + 16 + 32 + 64 + 128 + 256 + 512 + 2048;
	setpoint_raw.coordinate_frame = 1;
	setpoint_raw.position.x = odom_x;
	setpoint_raw.position.y = odom_y;
	setpoint_raw.position.z = odom_z;
	setpoint_raw.yaw = target_yaw;

	ROS_INFO("now takeoff(%.2f,%.2f,%.2f,%.2f) to takeoff(%.2f,%.2f,%.2f,%.2f)",
			 odom_x_now - init_position_x_take_off, odom_y_now - init_position_y_take_off, odom_z_now - init_position_z_take_off, yaw * 180.0 / M_PI,
			 x, y, z, target_yaw * 180.0 / M_PI);


	if (fabs(odom_x_now - odom_x) < error_max &&
		fabs(odom_y_now - odom_y) < error_max &&
		fabs(odom_z_now - odom_z) < error_max &&
		fabs(yaw - target_yaw) < 0.15)
	{
		return true;
	}
	return false;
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
	setpoint_raw.type_mask = 8 + 16 + 32 + 64 + 128 + 256 + 512 + 2048;
	setpoint_raw.coordinate_frame = 1;
	setpoint_raw.position.x = hover_x;
	setpoint_raw.position.y = hover_y;
	setpoint_raw.position.z = hover_z;
	setpoint_raw.yaw = hover_yaw;
	if (elapsed.toSec() >= time_duration)
	{
		hover_started = false;
		return true;
	}
	return false;
}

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

	// 【修改后】0.15 m 是起飞点相对高度，与原始 odom 比较前减去 O0_z。
	if (local_pos.pose.pose.position.z - init_position_z_take_off < 0.15 ||
		(ros::Time::now() - land_start_time).toSec() > 20.0)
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
	return mission_pos_cruise(x, y, z, target_yaw, error_max);
}

// ==================== 穿环（三步：进环区 → 对准 → 穿越）====================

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

	ring_cx = RING_ENTRY_X;
	ring_cy = RING_ENTRY_Y;
	ring_z  = RING_ALT;
	ring_ready = true;
	ROS_WARN("等环心超时，用环区中线 (%.1f, %.1f) 降级", RING_ENTRY_X, RING_ENTRY_Y);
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
		return true;
	}
	return false;
}

// ---------- ③ 飞到环后点（穿过）----------
bool mission_ring_through(float error_max)
{
	static ros::Time t0(0);
	if (t0.isZero()) t0 = ros::Time::now();

	float qx = ring_cx + RING_POST_DIST;
	float qy = ring_cy;

	bool arrived = mission_ring_move_to(qx, qy, ring_z, error_max);

	// 只要 x 越过环心平面，就算穿过去了（不必等到点）
	float rel_x = local_pos.pose.pose.position.x - init_position_x_take_off;
	if (arrived || rel_x > ring_cx + 0.10f)
	{
		ROS_INFO("=== 穿环完成 x=%.2f（环心 x=%.2f）===", rel_x, ring_cx);
		return true;
	}

	ROS_INFO_THROTTLE(1.0, "穿越中 x=%.2f / 环心 %.2f / 目标 %.2f",
					  rel_x, ring_cx, qx);

	if ((ros::Time::now() - t0).toSec() > RING_STAGE_TIME)
	{
		ROS_WARN("穿环超时（x=%.2f），强制继续", rel_x);
		return true;
	}
	return false;
}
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
