#pragma once

#include <algorithm>
#include <cmath>
#include <ros/ros.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/PositionTarget.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <nav_msgs/Odometry.h>
#include <tf/transform_datatypes.h>
#include <std_msgs/String.h>
#include <math.h>

#define ALTITUDE 0.8f
// 【原始代码，已注释保留】
// 【新增】takeoff z=0 位于地面；模型根出生高度为 world z=0.1。
// constexpr float kPointcloudTakeoffSpawnRootZ = 0.1f;
// 【修改后】takeoff z=0 回到模型根，odom↔takeoff 为纯平移；世界系偏移只在 cloudpoint.cpp 里出现。

mavros_msgs::PositionTarget setpoint_raw;

// 飞控状态。
mavros_msgs::State current_state;
void state_cb(const mavros_msgs::State::ConstPtr &msg)
{
	current_state = *msg;
}

// 里程计与起飞初始位置。
tf::Quaternion quat;
nav_msgs::Odometry local_pos;
double roll, pitch, yaw;
float init_position_x_take_off = 0;
float init_position_y_take_off = 0;
float init_position_z_take_off = 0;
float init_yaw_take_off = 0;
bool flag_init_position = false;



void local_pos_cb(const nav_msgs::Odometry::ConstPtr &msg)
{
	local_pos = *msg;
	tf::quaternionMsgToTF(local_pos.pose.pose.orientation, quat);
	tf::Matrix3x3(quat).getRPY(roll, pitch, yaw);
	// 【原始代码，已注释保留】
	// if (flag_init_position == false && (local_pos.pose.pose.position.z != 0))

	// 【修改后】第一帧真实里程计就是 O0，不能等 z 非零后才锁存。
	if (!flag_init_position)
	{
		init_position_x_take_off = local_pos.pose.pose.position.x;
		init_position_y_take_off = local_pos.pose.pose.position.y;
		init_position_z_take_off = local_pos.pose.pose.position.z;
		init_yaw_take_off = yaw;
		flag_init_position = true;
	}
}

// 【新增】统一坐标边界：takeoff -> 原始 odom，以及原始 odom -> takeoff。
// 【原始代码，已注释保留】
// O = L + O0；只在目标控制或反馈比较时转换一次。
// z += static_cast<T>(init_position_z_take_off);
// z -= static_cast<T>(init_position_z_take_off);
// 【修改后】takeoff z=0 在模型根，与 O0 锁存点重合，三轴均为纯平移；只在目标或反馈边界转换一次。
template <typename T>
void to_odom(T &x, T &y, T &z)
{
	x += static_cast<T>(init_position_x_take_off);
	y += static_cast<T>(init_position_y_take_off);
	z += static_cast<T>(init_position_z_take_off);
}

template <typename T>
void to_takeoff(T &x, T &y, T &z)
{
	x -= static_cast<T>(init_position_x_take_off);
	y -= static_cast<T>(init_position_y_take_off);
	z -= static_cast<T>(init_position_z_take_off);
}

// 起飞初始位置为平移原点的位置目标。
float mission_pos_cruise_last_position_x = 0;
float mission_pos_cruise_last_position_y = 0;
bool mission_pos_cruise_flag = false;
bool mission_pos_cruise(float x, float y, float z, float target_yaw, float error_max)
{
	if (mission_pos_cruise_flag == false)
	{
		mission_pos_cruise_last_position_x = local_pos.pose.pose.position.x;
		mission_pos_cruise_last_position_y = local_pos.pose.pose.position.y;
		mission_pos_cruise_flag = true;
	}
	// 【原始代码，已注释保留】
	// setpoint_raw.position.x = x + init_position_x_take_off;
	// setpoint_raw.position.y = y + init_position_y_take_off;
	// setpoint_raw.position.z = z + init_position_z_take_off;

	// 【修改后】输入为 takeoff，仅转换控制目标副本。
	float odom_x = x, odom_y = y, odom_z = z;
	to_odom(odom_x, odom_y, odom_z);

	setpoint_raw.type_mask = /*1 + 2 + 4 */ +8 + 16 + 32 + 64 + 128 + 256 + 512 /*+ 1024 */ + 2048;
	setpoint_raw.coordinate_frame = 1;
	setpoint_raw.position.x = odom_x;
	setpoint_raw.position.y = odom_y;
	setpoint_raw.position.z = odom_z;
	setpoint_raw.yaw = target_yaw;
	// 【原始代码，已注释保留】原日志把 raw odom 当前位置与 takeoff 目标并排打印。
	// ROS_INFO("now (%.2f,%.2f,%.2f,%.2f) to ( %.2f, %.2f, %.2f, %.2f), init_pose(%.2f, %.2f, %.2f, %.2f)",
	//     local_pos.pose.pose.position.x, local_pos.pose.pose.position.y, local_pos.pose.pose.position.z, yaw * 180.0 / M_PI,
	//     x, y, z, target_yaw * 180.0 / M_PI,
	//     init_position_x_take_off, init_position_y_take_off, init_position_z_take_off, init_yaw_take_off * 180.0 / M_PI);

	// 【修改后】当前位置、目标和 O0 都明确标注为 raw odom。
	ROS_INFO("now odom(%.2f,%.2f,%.2f,%.2f) to odom(%.2f,%.2f,%.2f,%.2f), O0 odom(%.2f,%.2f,%.2f), init_yaw(%.2f)",
        local_pos.pose.pose.position.x, local_pos.pose.pose.position.y, local_pos.pose.pose.position.z, yaw * 180.0 / M_PI,
        odom_x, odom_y, odom_z, target_yaw * 180.0 / M_PI,
        init_position_x_take_off, init_position_y_take_off, init_position_z_take_off, init_yaw_take_off * 180.0 / M_PI);
	// 【原始代码，已注释保留】
	// if (fabs(local_pos.pose.pose.position.x - x - init_position_x_take_off) < error_max && fabs(local_pos.pose.pose.position.y - y - init_position_y_take_off) < error_max && fabs(local_pos.pose.pose.position.z - z - init_position_z_take_off) < error_max && fabs(yaw - target_yaw) < 0.1)

	// 【修改后】local_pos 与目标副本均为原始 odom。
	if (fabs(local_pos.pose.pose.position.x - odom_x) < error_max && fabs(local_pos.pose.pose.position.y - odom_y) < error_max && fabs(local_pos.pose.pose.position.z - odom_z) < error_max && fabs(yaw - target_yaw) < 0.1)
	{
		ROS_INFO("到达目标点，巡航点任务完成");
		mission_pos_cruise_flag = false;
		return true;
	}
	return false;
}

// 【修改后】接口同样显式使用 takeoff；不再另建“首次调用位置”坐标原点。
float current_position_cruise_last_position_x = 0;
float current_position_cruise_last_position_y = 0;
bool current_position_cruise_flag = false;
bool current_position_cruise(float x, float y, float z, float target_yaw, float error_max)
{
	// 【原始代码，已注释保留】
	// if (current_position_cruise_flag == false)
	// {
	//     current_position_cruise_last_position_x = local_pos.pose.pose.position.x;
	//     current_position_cruise_last_position_y = local_pos.pose.pose.position.y;
	//     current_position_cruise_flag = true;
	// }

	// 【修改后】调用者直接给 takeoff，函数实现内部转换目标副本。
	float odom_x = x, odom_y = y, odom_z = z;
	to_odom(odom_x, odom_y, odom_z);

	// float p_xy = 0.8;
	setpoint_raw.type_mask = /*1 + 2 + 4 */+ 8 + 16  + 32 + 64 + 128 + 256 + 512 /*+ 1024 */+ 2048;
	setpoint_raw.coordinate_frame = 1;
	// 【原始代码，已注释保留】
	// setpoint_raw.position.x = x + current_position_cruise_last_position_x;
	// setpoint_raw.position.y = y + current_position_cruise_last_position_y;
	// setpoint_raw.position.z = z;

	// 【修改后】目标和反馈统一为原始 odom。
	setpoint_raw.position.x = odom_x;
	setpoint_raw.position.y = odom_y;
	setpoint_raw.position.z = odom_z;
	setpoint_raw.yaw = target_yaw;
	// 【原始代码，已注释保留】
	// ROS_INFO("now (%.2f,%.2f,%.2f,%.2f) to ( %.2f, %.2f, %.2f, %.2f)", local_pos.pose.pose.position.x ,local_pos.pose.pose.position.y, local_pos.pose.pose.position.z, yaw * 180.0 / M_PI, x + current_position_cruise_last_position_x, y + current_position_cruise_last_position_y, z, target_yaw * 180.0 / M_PI);

	// 【修改后】日志明确打印实际发送的 odom 目标。
    ROS_INFO("now (%.2f,%.2f,%.2f,%.2f) to odom( %.2f, %.2f, %.2f, %.2f)", local_pos.pose.pose.position.x ,local_pos.pose.pose.position.y, local_pos.pose.pose.position.z, yaw * 180.0 / M_PI, odom_x, odom_y, odom_z, target_yaw * 180.0 / M_PI);

	// 【原始代码，已注释保留】
	// if (fabs(local_pos.pose.pose.position.x - current_position_cruise_last_position_x - x) < error_max && fabs(local_pos.pose.pose.position.y - current_position_cruise_last_position_y - y) < error_max && fabs(local_pos.pose.pose.position.z - z) < error_max && fabs(yaw - target_yaw) < 0.1)

	// 【修改后】
	if (fabs(local_pos.pose.pose.position.x - odom_x) < error_max && fabs(local_pos.pose.pose.position.y - odom_y) < error_max && fabs(local_pos.pose.pose.position.z - odom_z) < error_max && fabs(yaw - target_yaw) < 0.1)
	{
		ROS_INFO("到达目标点，巡航点任务完成");
		// current_position_cruise_flag = false;
		setpoint_raw.yaw_rate = 0.0; // 重置yaw_rate
		setpoint_raw.type_mask = /*1 + 2 + 4 */ +8 + 16 + 32 + 64 + 128 + 256 + 512 + /*1024 + */2048;
		setpoint_raw.yaw = yaw; // 确保最终yaw角度正确
		return true;
	}
	return false;
}

// 降落。
float precision_land_init_position_x = 0;
float precision_land_init_position_y = 0;
bool precision_land_init_position_flag = false;
ros::Time precision_land_last_time;
bool precision_land()
{
	if (!precision_land_init_position_flag)
	{
		precision_land_init_position_x = local_pos.pose.pose.position.x;
		precision_land_init_position_y = local_pos.pose.pose.position.y;
        precision_land_last_time = ros::Time::now();
		precision_land_init_position_flag = true;
	}
	setpoint_raw.position.x = precision_land_init_position_x;
	setpoint_raw.position.y = precision_land_init_position_y;
	// 【原始代码，已注释保留】
	// setpoint_raw.position.z = -0.15;

	// 【原始代码，已注释保留】
	// setpoint_raw.position.z = -0.15 + init_position_z_take_off;
	// 【修改后】takeoff z=0 在模型根，纯平移到 raw odom。
	setpoint_raw.position.z = -0.15 + init_position_z_take_off;
	setpoint_raw.type_mask = /*1 + 2 + 4 + 8 + 16 + 32*/ +64 + 128 + 256 + 512 /*+ 1024 + 2048*/;
	setpoint_raw.coordinate_frame = 1;
    if(ros::Time::now() - precision_land_last_time > ros::Duration(5.0))
    {
        ROS_INFO("Precision landing complete.");
        precision_land_init_position_flag = false; // Reset for next landing
        return true;
    }
    return false;
}

// 任务计时器。
ros::Time last_time;
bool lib_time_init_flag = true;
bool lib_time_record_func(float duration, ros::Time current_time) {
      // 静态变量，记录上次触发时间
	if(lib_time_init_flag)
	{
		last_time = current_time;
		lib_time_init_flag = false; // 只在第一次调用时初始化
	}

    ros::Duration elapsed = current_time - last_time;

    // 如果已经过去超过 duration 秒，返回 true 并更新时间
    if (elapsed.toSec() >= duration) {
		lib_time_init_flag = true;
		return true;
    }
    return false;
}

// 保持当前位置悬停。
bool hover_started = false;
ros::Time hover_last_time;
float hover_x = 0;
float hover_y = 0;
float hover_z = 0;
float hover_yaw = 0;
bool hover(float time_duration)
{
    if(!hover_started)
    {
        hover_last_time = ros::Time::now();
        hover_started = true;
        hover_x = local_pos.pose.pose.position.x;
        hover_y = local_pos.pose.pose.position.y;
        hover_z = local_pos.pose.pose.position.z;
        hover_yaw = yaw;
    }
    ros::Duration elapsed = ros::Time::now() - hover_last_time;
    setpoint_raw.type_mask = /*1 + 2 + 4 */ +8 + 16 + 32 + 64 + 128 + 256 + 512 /*+ 1024 */ + 2048;
    setpoint_raw.coordinate_frame = 1;
    setpoint_raw.position.x = hover_x;
    setpoint_raw.position.y = hover_y;
    setpoint_raw.position.z = hover_z;
    setpoint_raw.yaw = hover_yaw;
    ROS_INFO("Hovering at (%.2f, %.2f, %.2f) for %.2f seconds", hover_x, hover_y, hover_z, elapsed.toSec());
     // 如果已经过去超过 time_duration 秒，返回 true 并重置状态 
    if (elapsed.toSec() >= time_duration) {
        hover_started = false; // Reset for next hover
        return true;
    }
    return false;
}


//速度函数

bool d_init_flag = false;
double d0;
double d_raw;
double set_V_max;
// 底层实现接口：x/y/z 为原始 odom；任务层应显式使用 takeoff 包装接口。
bool mission_velicity_cruise(float x, float y, float z, float target_yaw, float error_max,float V_max,float A_max)
{
    double now_distance_x, now_distance_y, now_distance_z;
    double d;
    double want_v;


    

    setpoint_raw.type_mask = 1 + 2 + 4 +/* 8 + 16 + 32 +*/ 64 + 128 + 256 + /*512 + 1024 */+ 2048;
    now_distance_x = x - local_pos.pose.pose.position.x;
    now_distance_y = y - local_pos.pose.pose.position.y;
    now_distance_z = z - local_pos.pose.pose.position.z;
    d = sqrt(now_distance_x  * now_distance_x + now_distance_y * now_distance_y + now_distance_z  * now_distance_z );
    setpoint_raw.coordinate_frame = 1;

    if ((d < error_max )&& fabs(yaw - target_yaw) < 0.1)
    {
        setpoint_raw.velocity.x = 0;
        setpoint_raw.velocity.y = 0;
        setpoint_raw.velocity.z = 0;
        setpoint_raw.yaw = target_yaw;
        ROS_INFO("到达目标点，巡航点任务完成");
        d_init_flag = false;
        return true;
    }

    if (!d_init_flag)
    {
        d0 = (0.990209 * V_max * V_max) / A_max;
        d_raw = sqrt(now_distance_x  * now_distance_x + now_distance_y * now_distance_y + now_distance_z  * now_distance_z );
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
    

    if (d < error_max)
    {
        setpoint_raw.velocity.x = 0;
        setpoint_raw.velocity.y = 0;
        setpoint_raw.velocity.z = 0;
    }
    else if (d >= d0)
    {
        setpoint_raw.velocity.x = set_V_max * now_distance_x / d;
        setpoint_raw.velocity.y = set_V_max * now_distance_y / d;
        setpoint_raw.velocity.z = set_V_max * now_distance_z / d;
    }
    else if(d < d0)
    {
        want_v = set_V_max *  (3 * (d / d0) * (d / d0) - 2 * (d / d0) * (d / d0)* (d / d0));
        setpoint_raw.velocity.x = want_v * now_distance_x / d;
        setpoint_raw.velocity.y = want_v * now_distance_y / d;
        setpoint_raw.velocity.z = want_v * now_distance_z / d;
    }
    setpoint_raw.yaw = target_yaw;
	ROS_INFO("now (%.2f,%.2f,%.2f,%.2f) to ( %.2f, %.2f, %.2f, %.2f), now_set_v:(%.2f,%.2f,%.2f)", local_pos.pose.pose.position.x ,local_pos.pose.pose.position.y, local_pos.pose.pose.position.z, yaw * 180.0 / M_PI, x, y, z, target_yaw * 180.0 / M_PI, setpoint_raw.velocity.x, setpoint_raw.velocity.y, setpoint_raw.velocity.z);


	return false;
}

//转圈函数
static constexpr double DT_NOMINAL = 0.02;
static constexpr double DT_MIN     = 0.001;
static constexpr double DT_MAX     = 0.2;
static constexpr double V_MAX      = 0.8;

static double K_TH  = 2.0;

static double k    = 0.6;

static double cir_theta  = 0.0;
static double cir_theta0 = 0.0;
static double final_x;
static double final_y;
static double final_theta;
static bool cir_final = false;
static bool   cir_done   = false;
static bool to_init_point = false;

static ros::Time cir_last_t;
static bool cir_has_last = false;
static bool dt_i_set = false;

inline double wrapPi(double a)
{
    while (a >  M_PI) a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
}

void circle_start()
{
    cir_theta     = 0.0;
    cir_theta0    = 0.0;
    cir_done      = false;
    cir_final     = false;
    to_init_point = false;
    cir_has_last  = false;
    cir_last_t    = ros::Time(0);
    dt_i_set      = false;
    final_x = 0.0;
    final_y = 0.0;
    final_theta = 0.0;
}

// 【修改后】圆心 cx/cy/cz 显式使用 takeoff；odom 转换只由控制函数内部完成。
bool mission_circle(double cx, double cy,double cz, double r, double cir_theta0,double V_MAX,double n, double w,double dt = -1.0)
{
    if (!to_init_point)
    {
        // 【原始代码，已注释保留】
        // if (mission_pos_cruise(cx + r*cos(cir_theta0) - init_position_x_take_off, cy + r*sin(cir_theta0) - init_position_y_take_off, cz - init_position_z_take_off, wrapPi(M_PI / 2 + cir_theta0), 0.1))

        // 【修改后】圆心和圆周点均为 takeoff，调用者不再手动减 O0。
        if (mission_pos_cruise(cx + r*cos(cir_theta0), cy + r*sin(cir_theta0), cz, wrapPi(M_PI / 2 + cir_theta0), 0.1))
        {
            to_init_point = true;

            cir_theta  = cir_theta0;
        }
        else{
            return false;
        }
    }

    if (dt > 0.0) {
        dt_i_set = true;
    }
    if (!dt_i_set) {
    const ros::Time now = ros::Time::now();
    dt = cir_has_last ? (now - cir_last_t).toSec() : DT_NOMINAL;
    cir_last_t   = now;
    cir_has_last = true;
    dt = std::max(DT_MIN, std::min(DT_MAX, dt));
    }

    if (cir_final) {
        setpoint_raw.velocity.x = 0;
        setpoint_raw.velocity.y = 0;
        setpoint_raw.velocity.z = 0;
        return true;
    }

    // 【原始代码，已注释保留】
    // const double x = local_pos.pose.pose.position.x;
    // const double y = local_pos.pose.pose.position.y;

    // 【修改后】圆心已是 takeoff，因此先把当前反馈转到 takeoff 再计算圆运动。
    double x = local_pos.pose.pose.position.x;
    double y = local_pos.pose.pose.position.y;
    double z = local_pos.pose.pose.position.z;
    to_takeoff(x, y, z);

    const double dx = x - cx;
    const double dy = y - cy;
    const double r_real = std::hypot(dx, dy);

    cir_theta += w * dt;

    const double dr = r_real - r;
    if (std::fabs(dr) < 0.3 * r) {
        double dth = wrapPi(std::atan2(dy, dx) - cir_theta);
        dth = std::max(-0.2, std::min(0.2, dth));
        cir_theta += K_TH * dth * dt;
    }

    ROS_INFO("circle: pos(%.2f, %.2f)  theta=%.0f deg  yaw=%.0f deg  lap=%.2f/%.0f",
             x, y, cir_theta * 180.0 / M_PI, yaw * 180.0 / M_PI,
             (cir_theta - cir_theta0) / (2.0 * M_PI), n);

    const double px = cx + r * std::cos(cir_theta);
    const double py = cy + r * std::sin(cir_theta);

    const double th_v = cir_theta;
    const double vxr  = -r * w * std::sin(th_v);
    const double vyr  =  r * w * std::cos(th_v);

    double vx = k * (px - x) + vxr;
    double vy = k * (py - y) + vyr;

    const double vh = std::hypot(vx, vy);
    if (vh > V_MAX && vh > 1e-6) {
        const double s = V_MAX / vh;
        vx *= s;
        vy *= s;
    }

    setpoint_raw.type_mask = 1 + 2 + 4 + 64 + 128 + 256 + 2048;
    setpoint_raw.coordinate_frame = 1;
    setpoint_raw.velocity.x = vx;
    setpoint_raw.velocity.y = vy;
    setpoint_raw.velocity.z = 0.0;

    if (std::fabs(w) > 1e-6) {
        setpoint_raw.yaw = std::atan2(vyr, vxr);
    }

    const double v_now = std::hypot(local_pos.twist.twist.linear.x, local_pos.twist.twist.linear.y);

    if (!cir_done && std::fabs(cir_theta - cir_theta0) >= 2.0 * M_PI * n)
    {
        final_x = x;
        final_y = y;
        final_theta = setpoint_raw.yaw;
        cir_done = true;
    }

    // 【原始代码，已注释保留】
    // if (cir_done && mission_pos_cruise(final_x - init_position_x_take_off, final_y - init_position_y_take_off, cz - init_position_z_take_off, final_theta, 0.1) && fabs(v_now) < 0.1) {

    // 【修改后】final_x/y 和 cz 都是 takeoff，由 mission_pos_cruise 内部转 odom。
    if (cir_done && mission_pos_cruise(final_x, final_y, cz, final_theta, 0.1) && fabs(v_now) < 0.1) {
        cir_final = true;
    }

    return cir_final;
}

