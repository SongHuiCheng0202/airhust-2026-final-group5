#include <pointcloud_hu.h>
#include <pointcloud_hu/cloudpoint_msg_set.h>

#include <clocale>
#include <cstdlib>
#include <cmath>
#include <iostream>

using std::cout;
using std::endl;

// 全局变量定义
int mission_num = 0;
float if_debug = 1;      // 1 = 自动 offboard，方便无人值守验证
float err_max = 0.10;

// 与 template.cpp 保持一致的三个量：原来写死，现在从 config/mission.yaml 读，
// 这里给默认值，yaml 里没写这个键就沿用默认值。
// altitude：起飞/巡航高度，默认仍取 mission.h 里的 ALTITUDE
float altitude = ALTITUDE;
// takeoff_hold_sec：爬到高度后再等多久进入任务段（原来写死 1.0 s）
float takeoff_hold_sec = 1.0f;

// ==================== 速度控制参数 ====================
float V_nav  = 0.55;     // 转场速度，通道里不要太快
float A_nav  = 0.80;     // 转场加速度
float V_fine = 0.30;     // 精调、穿环速度
float A_fine = 0.60;     // 精调加速度

// ==================== 世界坐标（Gazebo world 坐标系） ====================
// 起飞点世界坐标，必须和 mission.launch 里的 <arg name="x"/"y"/"z"> 一致
float start_world_x = -9.5f;
float start_world_y = -4.0f;
float start_world_z = 0.10f;

// 环心高度：spawn_random.py 里 RING_Z = 1.2
float ring_world_z = 1.20f;

// ---- 跳关通道几何 ----
// 墙内表面：x = -10 / 7，y = -8 / 0
// 柱区边界：x ∈ [-8.6, -3.4]，y ∈ [-5.6, -0.4]
// 门体占位：y ∈ [-3, 0]（z 0~2），所以 y < -3 全程无门
// 于是通道 y 的可行区间是 [-8, -5.6]，中线 y = -6.8，两侧各留 1.2 m
float lane_world_y = -6.8f;
// 通道入口的 x：不要贴着 x=-10 的墙，往内推到 -9.0，留 1.0 m 余量
float lane_start_x = -9.0f;

// 环前等待点：x 过柱区(x<=-3.4)之后再往里，y 取环的散布中心
float wait_world_x = -2.6f;
float wait_world_y = -4.6f;

// 穿环前后各留的距离
float ring_before = 1.20f;
float ring_after  = 1.20f;

// 机头固定朝 +x，环面垂直于 x 轴，沿 +x 穿过去
float target_yaw = 0.0f;

// 到达判定阈值
float lane_err = 0.10f;   // 通道里最严，防撞墙
float nav_err  = 0.15f;   // 普通转场
float fine_err = 0.06f;   // 精调、穿环

// 各阶段等待时间
float wait_hover_sec  = 1.20f;  // 环前悬停等点云
int   lock_need_hits  = 5;      // 取最近几帧求均值再判（原来叫"连续几帧一致"）
float lock_timeout    = 6.0f;   // 单次等待超时
int   max_retry       = 3;      // 最多重试几轮
float after_hover_sec = 1.00f;  // 穿环后稳定

// ==================== 到达判定用（新增） ====================
// mission_velicity_cruise 自带的到达条件是
//     d < error_max  &&  fabs(yaw - target_yaw) < 0.1
// 只要高度残差或航向差超一点点，它就永远返回 false；
// 而 d < error_max 时它又把速度清零 —— 结果就是飞机“停在目标点前不动”。
// 所以这里自己再判一次，xy 和 z 分开算，不再受航向差影响。
float z_err       = 0.12f;   // 高度容差（只判 z，不拖累 xy 判定）
float leg_timeout = 25.0f;   // 单段最长飞行时间，超时只打日志不退出
float yaw_warn    = 0.15f;   // 到点但航向偏太多时的告警阈值（rad）
float lock_tol    = 0.35f;   // 窗口内各帧相对均值的最大允许偏差

// ==================== 起飞点局部坐标原点 ====================
// /mavros/local_position/odom 的 z=0 平面不一定在地面，也可能在出生点。
// 这里在解锁前抓一次实际局部位姿，把 world 坐标换算成速度函数要的局部坐标。
float local0_x = 0.0f;
float local0_y = 0.0f;
float local0_z = 0.0f;

inline float lx(float world_x) { return world_x - start_world_x + local0_x; }
inline float ly(float world_y) { return world_y - start_world_y + local0_y; }
inline float lz(float world_z) { return world_z - start_world_z + local0_z; }

// 【原始代码，已注释保留】
// // ==================== 点云给的环心 ====================

// 【修改后】点云给的环心（takeoff 坐标）。
// cloudpoint 已在发布端完成 world -> takeoff，这里不再做第二次转换。
// 回调只负责“存最新值”，主循环里做一致性判断
bool  ring_new   = false;
float ring_raw_x = 0.0f;
float ring_raw_y = 0.0f;
float ring_raw_z = 1.20f;

// 锁定后的目标：飞行途中不再跟着点云抖动
bool  ring_locked = false;
float ring_lock_x = 0.0f;
float ring_lock_y = 0.0f;
float ring_lock_z = 1.20f;

// ==================== 环心稳健估计（替换掉"连续 N 帧一致"） ====================
// 单帧质心本来就会抖：簇被切成 2~3 段时质心能在 0.5 m 内来回跳，
// 地图一直在累积新点，质心也会慢慢平移。
// "连续 3 帧都落在 0.25 m 内"这种判据太脆 —— 只要有一帧跳一下，计数就归 1，永远锁不上，
// 表现出来就是：点云里明明有环，飞机却一直 hover。
// 改成滑动窗口：取最近 lock_need_hits 帧的均值，并检查这 N 帧的最大偏差是否 < lock_tol。
constexpr int kRingWin = 16;
float ring_buf_x[kRingWin];
float ring_buf_y[kRingWin];
int   ring_buf_n = 0;
int   ring_buf_i = 0;

void ring_push(float x, float y)
{
  ring_buf_x[ring_buf_i] = x;
  ring_buf_y[ring_buf_i] = y;
  ring_buf_i = (ring_buf_i + 1) % kRingWin;
  if (ring_buf_n < kRingWin) ++ring_buf_n;
}

// 取最近 lock_need_hits 帧，返回均值；最大偏差超限或帧数不够就返回 false
bool ring_fit(float &ox, float &oy, float &dev_out)
{
  if (ring_buf_n < lock_need_hits) return false;

  float sx = 0.0f;
  float sy = 0.0f;
  for (int k = 0; k < lock_need_hits; ++k)
  {
    const int i = (ring_buf_i - 1 - k + kRingWin * 2) % kRingWin;
    sx += ring_buf_x[i];
    sy += ring_buf_y[i];
  }
  const float mx = sx / static_cast<float>(lock_need_hits);
  const float my = sy / static_cast<float>(lock_need_hits);

  float dev = 0.0f;
  for (int k = 0; k < lock_need_hits; ++k)
  {
    const int i = (ring_buf_i - 1 - k + kRingWin * 2) % kRingWin;
    const float dx = ring_buf_x[i] - mx;
    const float dy = ring_buf_y[i] - my;
    const float d  = sqrtf(dx * dx + dy * dy);
    if (d > dev) dev = d;
  }

  dev_out = dev;
  if (dev > lock_tol) return false;

  ox = mx;
  oy = my;
  return true;
}

// 收到的消息总数，用来区分「根本没收到点」和「收到了但没锁上」
int ring_msg_cnt  = 0;
// 进入本段等待时 /point_topic 的计数快照
int watch_msg_cnt = 0;

// 等点云计时
ros::Time wait_start;
int retry_count = 0;

void ring_cb(const pointcloud_hu::cloudpoint_msg_set::ConstPtr &msg)
{
  if (msg->watpoints.empty())
  {
    return;
  }

  ring_msg_cnt++;

  // 当前 debug.cpp 只发穿环点，取第一个即可。
  // 以后若同一消息里混入别的 note，再按 p.note 过滤。
  const auto &p = msg->watpoints.front();
  ring_raw_x = p.point.x;
  ring_raw_y = p.point.y;
  ring_raw_z = p.point.z;

  // 【原始代码，已注释保留】
  // // z 只做合理性钳位，防止异常值
  // if (!(ring_raw_z > 0.3f && ring_raw_z < 2.0f))
  // {
  //   ring_raw_z = ring_world_z;
  // }

  // 【修改后】输入和默认值均为 takeoff（模型根原点）高度。
  if (!(ring_raw_z > 0.3f && ring_raw_z < 2.0f))
  {
    // 【原始代码，已注释保留】
    // ring_raw_z = ring_world_z - start_world_z;
    // 【修改后】takeoff z=0 在模型根，环心 world 1.2 m 对应 takeoff 1.1 m。
    ring_raw_z = ring_world_z - start_world_z;
  }

  ring_new = true;
}

// ==================== 到达判定辅助 ====================
inline float exy_to(float tx, float ty)
{
  const float dx = local_pos.pose.pose.position.x - tx;
  const float dy = local_pos.pose.pose.position.y - ty;
  return sqrtf(dx * dx + dy * dy);
}

inline float ez_to(float tz)
{
  return fabsf(local_pos.pose.pose.position.z - tz);
}

// 速度清零（保持速度控制掩码，别和位置控制掩码打架）
void cmd_stop()
{
  setpoint_raw.type_mask = 1 + 2 + 4 + /* 8 + 16 + 32 + */ 64 + 128 + 256 + /* 512 + 1024 + */ 2048;
  setpoint_raw.coordinate_frame = 1;
  setpoint_raw.velocity.x = 0;
  setpoint_raw.velocity.y = 0;
  setpoint_raw.velocity.z = 0;
  setpoint_raw.yaw = target_yaw;
  setpoint_raw.yaw_rate = 0;
}

// 【原始代码，已注释保留】
/*
// 位置保持：等价于 hover()，但目标点是固定坐标，
// 不会像 hover() 那样每 0.1 s 重新抓一次当前位置（那样会跟着漂移走）。
void hold_world(float wx, float wy, float wz)
{
  setpoint_raw.type_mask = 8 + 16 + 32 + 64 + 128 + 256 + 512 + 2048;
  setpoint_raw.coordinate_frame = 1;
  setpoint_raw.position.x = lx(wx);
  setpoint_raw.position.y = ly(wy);
  setpoint_raw.position.z = lz(wz);
  setpoint_raw.velocity.x = 0;
  setpoint_raw.velocity.y = 0;
  setpoint_raw.velocity.z = 0;
  setpoint_raw.yaw = target_yaw;
  setpoint_raw.yaw_rate = 0;
}
*/

// 【修改后】公共函数直接接收 odom 坐标，world/takeoff 分别显式转换。
void hold_local(float x, float y, float z)
{
  setpoint_raw.type_mask = 8 + 16 + 32 + 64 + 128 + 256 + 512 + 2048;
  setpoint_raw.coordinate_frame = 1;
  setpoint_raw.position.x = x;
  setpoint_raw.position.y = y;
  setpoint_raw.position.z = z;
  setpoint_raw.velocity.x = 0;
  setpoint_raw.velocity.y = 0;
  setpoint_raw.velocity.z = 0;
  setpoint_raw.yaw = target_yaw;
  setpoint_raw.yaw_rate = 0;
}

void hold_world(float wx, float wy, float wz)
{
  hold_local(lx(wx), ly(wy), lz(wz));
}

void hold_takeoff(float x, float y, float z)
{
  // 【原始代码，已注释保留】
  // hold_local(x + local0_x, y + local0_y, z + local0_z);

  // 【修改后】接口显式接收 takeoff，实现内部通过 to_odom 转换目标副本。
  float odom_x = x, odom_y = y, odom_z = z;
  to_odom(odom_x, odom_y, odom_z);
  hold_local(odom_x, odom_y, odom_z);
}

// 【原始代码，已注释保留】
/*
// 一段航点：内部仍然用你自己的三次曲线速度律，
// 但“到没到”由我们自己判，卡住了会把现场打出来。
bool cruise_world(float wx, float wy, float wz, float err_xy, float V, float A, int leg)
{
  static int       last_leg     = -1;
  static ros::Time leg_t0;
  static ros::Time diag_t0;
  static bool      timeout_once = false;

  const float tx = lx(wx);
  const float ty = ly(wy);
  const float tz = lz(wz);

  if (leg != last_leg)
  {
    last_leg     = leg;
    leg_t0       = ros::Time::now();
    diag_t0      = leg_t0;
    timeout_once = false;
    ROS_INFO("[leg %d] start -> world(%.2f, %.2f, %.2f) local(%.2f, %.2f, %.2f) err<%.2f",
             leg, wx, wy, wz, tx, ty, tz, err_xy);
  }

  const float exy = exy_to(tx, ty);
  const float ez  = ez_to(tz);

  if (exy < err_xy && ez < z_err)
  {
    cmd_stop();
    ROS_INFO("[leg %d] arrived  err_xy=%.3f err_z=%.3f", leg, exy, ez);
    if (fabs(yaw - target_yaw) > yaw_warn)
    {
      ROS_WARN("[leg %d] 到点但航向偏 %.1f deg（库函数要求 <5.7 deg 才算到点，这就是它停在原地不动的直接原因）",
               leg, (yaw - target_yaw) * 180.0 / M_PI);
    }
    // 主动复位库函数内部的距离扫描标志，
    // 否则它会拿上一段的 d0 / set_V_max 来算下一段
    d_init_flag = false;
    return true;
  }

  mission_velicity_cruise(tx, ty, tz, target_yaw, err_xy, V, A);

  // 每 1 s 打一次现场，卡住了能立刻看出差在哪
  if ((ros::Time::now() - diag_t0).toSec() > 1.0)
  {
    diag_t0 = ros::Time::now();
    ROS_WARN("[leg %d] going  now(%.2f,%.2f,%.2f) to (%.2f,%.2f,%.2f)  err_xy=%.3f err_z=%.3f yaw=%.1f deg",
             leg,
             local_pos.pose.pose.position.x, local_pos.pose.pose.position.y, local_pos.pose.pose.position.z,
             tx, ty, tz, exy, ez, yaw * 180.0 / M_PI);
  }

  if (!timeout_once && (ros::Time::now() - leg_t0).toSec() > leg_timeout)
  {
    timeout_once = true;
    ROS_ERROR("[leg %d] 超过 %.0f s 还没到，距目标 xy=%.3f z=%.3f", leg, leg_timeout, exy, ez);
  }
  return false;
}
*/

// 【修改后】底层实现接收 odom；任务层通过 cruise_takeoff 显式传 takeoff。
bool cruise_local(float tx, float ty, float tz, float err_xy, float V, float A, int leg)
{
  static int       last_leg     = -1;
  static ros::Time leg_t0;
  static ros::Time diag_t0;
  static bool      timeout_once = false;

  if (leg != last_leg)
  {
    last_leg     = leg;
    leg_t0       = ros::Time::now();
    diag_t0      = leg_t0;
    timeout_once = false;
    ROS_INFO("[leg %d] start -> odom(%.2f, %.2f, %.2f) err<%.2f",
             leg, tx, ty, tz, err_xy);
  }

  const float exy = exy_to(tx, ty);
  const float ez  = ez_to(tz);

  if (exy < err_xy && ez < z_err)
  {
    cmd_stop();
    ROS_INFO("[leg %d] arrived  err_xy=%.3f err_z=%.3f", leg, exy, ez);
    if (fabs(yaw - target_yaw) > yaw_warn)
    {
      ROS_WARN("[leg %d] 到点但航向偏 %.1f deg（库函数要求 <5.7 deg 才算到点，这就是它停在原地不动的直接原因）",
               leg, (yaw - target_yaw) * 180.0 / M_PI);
    }
    // 主动复位库函数内部的距离扫描标志，
    // 否则它会拿上一段的 d0 / set_V_max 来算下一段
    d_init_flag = false;
    return true;
  }

  mission_velicity_cruise(tx, ty, tz, target_yaw, err_xy, V, A);

  // 每 1 s 打一次现场，卡住了能立刻看出差在哪
  if ((ros::Time::now() - diag_t0).toSec() > 1.0)
  {
    diag_t0 = ros::Time::now();
    ROS_WARN("[leg %d] going  now(%.2f,%.2f,%.2f) to (%.2f,%.2f,%.2f)  err_xy=%.3f err_z=%.3f yaw=%.1f deg",
             leg,
             local_pos.pose.pose.position.x, local_pos.pose.pose.position.y, local_pos.pose.pose.position.z,
             tx, ty, tz, exy, ez, yaw * 180.0 / M_PI);
  }

  if (!timeout_once && (ros::Time::now() - leg_t0).toSec() > leg_timeout)
  {
    timeout_once = true;
    ROS_ERROR("[leg %d] 超过 %.0f s 还没到，距目标 xy=%.3f z=%.3f", leg, leg_timeout, exy, ez);
  }
  return false;
}

bool cruise_world(float wx, float wy, float wz, float err_xy, float V, float A, int leg)
{
  return cruise_local(lx(wx), ly(wy), lz(wz), err_xy, V, A, leg);
}

bool cruise_takeoff(float x, float y, float z, float err_xy, float V, float A, int leg)
{
  // 【原始代码，已注释保留】
  // return cruise_local(x + local0_x, y + local0_y, z + local0_z,
  //                     err_xy, V, A, leg);

  // 【修改后】接口显式接收 takeoff，实现内部通过 to_odom 转换目标副本。
  float odom_x = x, odom_y = y, odom_z = z;
  to_odom(odom_x, odom_y, odom_z);
  return cruise_local(odom_x, odom_y, odom_z, err_xy, V, A, leg);
}

void load_params(ros::NodeHandle &nh)
{
  // ---- 通用 ----
  nh.param<float>("err_max", err_max, 0.10f);
  nh.param<float>("if_debug", if_debug, 1.0f);
  nh.param<float>("altitude", altitude, ALTITUDE);
  nh.param<float>("takeoff_hold_sec", takeoff_hold_sec, 1.0f);

  // ---- 速度控制 ----
  nh.param<float>("V_nav", V_nav, 0.55f);
  nh.param<float>("A_nav", A_nav, 0.80f);
  nh.param<float>("V_fine", V_fine, 0.30f);
  nh.param<float>("A_fine", A_fine, 0.60f);

  // ---- 世界坐标 ----
  nh.param<float>("start_world_x", start_world_x, -9.5f);
  nh.param<float>("start_world_y", start_world_y, -4.0f);
  nh.param<float>("start_world_z", start_world_z, 0.10f);
  nh.param<float>("ring_world_z", ring_world_z, 1.20f);

  // ---- 通道与等待点 ----
  nh.param<float>("lane_world_y", lane_world_y, -6.8f);
  nh.param<float>("lane_start_x", lane_start_x, -9.0f);
  nh.param<float>("wait_world_x", wait_world_x, -2.6f);
  nh.param<float>("wait_world_y", wait_world_y, -4.6f);

  // ---- 穿环 ----
  nh.param<float>("ring_before", ring_before, 1.20f);
  nh.param<float>("ring_after", ring_after, 1.20f);
  nh.param<float>("target_yaw", target_yaw, 0.0f);

  // ---- 分段阈值 ----
  nh.param<float>("lane_err", lane_err, 0.10f);
  nh.param<float>("nav_err", nav_err, 0.15f);
  nh.param<float>("fine_err", fine_err, 0.06f);

  // ---- 到达判定与保护 ----
  nh.param<float>("z_err", z_err, 0.12f);
  nh.param<float>("leg_timeout", leg_timeout, 25.0f);
  nh.param<float>("yaw_warn", yaw_warn, 0.15f);
  nh.param<float>("lock_tol", lock_tol, 0.35f);

  // ---- 等待与重试 ----
  nh.param<float>("wait_hover_sec", wait_hover_sec, 1.20f);
  nh.param<int>("lock_need_hits", lock_need_hits, 5);
  nh.param<float>("lock_timeout", lock_timeout, 6.0f);
  nh.param<int>("max_retry", max_retry, 3);
  nh.param<float>("after_hover_sec", after_hover_sec, 1.00f);

  // 【原始代码，已注释保留】
  // // 环心默认高度跟随参数
  // ring_raw_z = ring_world_z;
  // ring_lock_z = ring_world_z;

  // 【原始代码，已注释保留】
  // ring_raw_z = ring_world_z - start_world_z;
  // ring_lock_z = ring_world_z - start_world_z;
  // 【修改后】takeoff z=0 在模型根，环心 world 1.2 m 对应 takeoff 1.1 m。
  ring_raw_z = ring_world_z - start_world_z;
  ring_lock_z = ring_world_z - start_world_z;

  // 窗口长度必须落在 [1, kRingWin]，防止 yaml 里填大了越界
  if (lock_need_hits > kRingWin) lock_need_hits = kRingWin;
  if (lock_need_hits < 1) lock_need_hits = 1;
}

void print_param()
{
  std::cout << "=== 穿环验证参数 ===" << std::endl;
  std::cout << "err_max: " << err_max << "   if_debug: " << if_debug << std::endl;
  std::cout << "ALTITUDE(宏): " << ALTITUDE << "   altitude: " << altitude
            << "   takeoff_hold_sec: " << takeoff_hold_sec << std::endl;
  std::cout << "V_nav / A_nav   : " << V_nav << " / " << A_nav << std::endl;
  std::cout << "V_fine / A_fine : " << V_fine << " / " << A_fine << std::endl;
  std::cout << "start world : (" << start_world_x << ", " << start_world_y << ", " << start_world_z << ")" << std::endl;
  std::cout << "lane        : x=" << lane_start_x << " y=" << lane_world_y
            << "   (墙 y=-8 / 柱区 y=-5.6, 距墙 " << (lane_world_y + 8.0f) << " m)" << std::endl;
  std::cout << "wait point  : (" << wait_world_x << ", " << wait_world_y << ", " << ring_world_z << ")" << std::endl;
  std::cout << "ring before/after : " << ring_before << " / " << ring_after << std::endl;
  std::cout << "err lane/nav/fine : " << lane_err << " / " << nav_err << " / " << fine_err << std::endl;
  std::cout << "z_err / leg_timeout / lock_tol : " << z_err << " / " << leg_timeout << " / " << lock_tol << std::endl;
  std::cout << "wait " << wait_hover_sec << "s, window " << lock_need_hits
            << ", timeout " << lock_timeout << "s, retry " << max_retry << std::endl;
  if (if_debug == 1) cout << "自动offboard" << std::endl;
  else cout << "遥控器offboard" << std::endl;
}

void print_waypoints()
{
  std::cout << "--- 局部坐标目标（速度函数用） ---" << std::endl;
  std::cout << "local0  : (" << local0_x << ", " << local0_y << ", " << local0_z << ")" << std::endl;
  std::cout << "lane in : (" << lx(lane_start_x) << ", " << ly(lane_world_y) << ", " << lz(ring_world_z) << ")" << std::endl;
  std::cout << "lane end: (" << lx(wait_world_x) << ", " << ly(lane_world_y) << ", " << lz(ring_world_z) << ")" << std::endl;
  std::cout << "wait    : (" << lx(wait_world_x) << ", " << ly(wait_world_y) << ", " << lz(ring_world_z) << ")" << std::endl;
  std::cout << "-----------------------------------" << std::endl;
}

int main(int argc, char **argv)
{
  // 防止中文输出乱码
  setlocale(LC_ALL, "");

  // 初始化ROS节点
  ros::init(argc, argv, "template_ring");
  ros::NodeHandle nh;

  // 订阅mavros相关话题
  ros::Subscriber state_sub = nh.subscribe<mavros_msgs::State>("mavros/state", 10, state_cb);
  ros::Subscriber local_pos_sub = nh.subscribe<nav_msgs::Odometry>("/mavros/local_position/odom", 10, local_pos_cb);

  // 订阅点云给出的环心
  ros::Subscriber ring_sub = nh.subscribe<pointcloud_hu::cloudpoint_msg_set>("/point_topic", 10, ring_cb);

  // 发布无人机多维控制话题
  ros::Publisher mavros_setpoint_pos_pub = nh.advertise<mavros_msgs::PositionTarget>("/mavros/setpoint_raw/local", 100);

  // 创建服务客户端
  ros::ServiceClient arming_client = nh.serviceClient<mavros_msgs::CommandBool>("mavros/cmd/arming");
  ros::ServiceClient set_mode_client = nh.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");

  // 设置话题发布频率，需要大于2Hz，飞控连接有500ms的心跳包
  ros::Rate rate(20);

  // 参数读取（全部来自 config/mission.yaml）
  load_params(nh);
  print_param();

  ros::spinOnce();
  rate.sleep();

  // 等待连接到飞控
  while (ros::ok() && !current_state.connected)
  {
    ros::spinOnce();
    rate.sleep();
  }

  // 等第一帧里程计再抓局部原点；否则坐标会整体偏掉
  {
    ros::Time wait_t = ros::Time::now();
    // 【原始代码，已注释保留】
    // while (ros::ok() && local_pos.header.stamp == ros::Time(0))

    // 【修改后】直接等待 O0 锁存标志，与 to_odom 使用的数据来源一致。
    while (ros::ok() && !flag_init_position)
    {
      if (ros::Time::now() - wait_t > ros::Duration(10.0))
      {
        ROS_ERROR("[INIT] no /mavros/local_position/odom, abort");
        return 1;
      }
      ros::spinOnce();
      rate.sleep();
    }
  }

  // 【原始代码，已注释保留】
  // local0_x = local_pos.pose.pose.position.x;
  // local0_y = local_pos.pose.pose.position.y;
  // local0_z = local_pos.pose.pose.position.z;

  // 【修改后】统一复用 local_pos_cb 在第一帧锁存的 O0，避免两套原点不一致。
  local0_x = init_position_x_take_off;
  local0_y = init_position_y_take_off;
  local0_z = init_position_z_take_off;
  print_waypoints();

  // 起飞前的航向自检：库函数的到点条件里带 fabs(yaw - target_yaw) < 0.1，
  // 出生航向如果不是 0，所有航点都会“到了也不算到”
  ROS_WARN("[INIT] 当前 yaw = %.1f deg, target_yaw = %.1f deg",
           yaw * 180.0 / M_PI, target_yaw * 180.0 / M_PI);
  if (fabs(yaw - target_yaw) > 0.3)
  {
    ROS_WARN("[INIT] 航向差超过 17 deg，请检查 mission.launch 的 yaw 或把 target_yaw 改成当前值");
  }

  // 定义客户端变量，设置为offboard模式
  mavros_msgs::SetMode offb_set_mode;
  offb_set_mode.request.custom_mode = "OFFBOARD";

  // 定义客户端变量，请求无人机解锁
  mavros_msgs::CommandBool arm_cmd;
  arm_cmd.request.value = true;

  // 记录当前时间，并赋值给变量last_request
  ros::Time last_request = ros::Time::now();

  // ==================== 起飞段：沿用原逻辑（位置控制） ====================
  while (ros::ok())
  {
    if (current_state.mode != "OFFBOARD" && (ros::Time::now() - last_request > ros::Duration(3.0)))
    {
      if (if_debug == 1)
      {
        if (set_mode_client.call(offb_set_mode) && offb_set_mode.response.mode_sent)
        {
          ROS_INFO("Offboard enabled");
        }
      }
      else
      {
        ROS_INFO("Waiting for OFFBOARD mode");
      }
      last_request = ros::Time::now();
    }
    else
    {
      if (!current_state.armed && (ros::Time::now() - last_request > ros::Duration(3.0)))
      {
        if (arming_client.call(arm_cmd) && arm_cmd.response.success)
        {
          ROS_INFO("Vehicle armed");
        }
        last_request = ros::Time::now();
      }
    }

    // 当无人机到达起飞高度后，悬停 takeoff_hold_sec 秒后进入任务
    // 【原始代码，已注释保留】
    // if (fabs(local_pos.pose.pose.position.z - altitude) < 0.2)

    // 【原始代码，已注释保留】
    // if (fabs(local_pos.pose.pose.position.z - altitude - local0_z) < 0.2)
    // 【修改后】altitude 是 takeoff（模型根原点）高度；raw 目标为 altitude+O0_z。
    if (fabs(local_pos.pose.pose.position.z -
             (altitude + local0_z)) < 0.2)
    {
      if (ros::Time::now() - last_request > ros::Duration(takeoff_hold_sec))
      {
        mission_num = 2;
        last_request = ros::Time::now();
        break;
      }
    }

    mission_pos_cruise(0, 0, altitude, target_yaw, err_max);
    mavros_setpoint_pos_pub.publish(setpoint_raw);
    ros::spinOnce();
    rate.sleep();
  }

  // ==================== 穿环段：全部用三次曲线速度控制 ====================
  while (ros::ok())
  {
    switch (mission_num)
    {
      // ---- case 2：原地升到环心高度 ----
      // 起飞高度 ALTITUDE=0.8，环内孔 z ∈ [0.825, 1.575]，必须抬到 1.2
      case 2:
        if (cruise_world(start_world_x, start_world_y, ring_world_z,
                         nav_err, V_nav, A_nav, 2))
        {
          ROS_INFO("[2] at ring height, go to lane entry");
          mission_num = 3;
          last_request = ros::Time::now();
        }
        break;

      // ---- case 3：先离开 x=-10 的墙，再横移进侧向通道 ----
      case 3:
        if (cruise_world(lane_start_x, lane_world_y, ring_world_z,
                         lane_err, V_nav, A_nav, 3))
        {
          ROS_INFO("[3] lane entry ok, fly +x along lane");
          mission_num = 4;
          last_request = ros::Time::now();
        }
        break;

      // ---- case 4：沿 y=-6.8 的空通道飞到等待点的 x ----
      case 4:
        if (cruise_world(wait_world_x, lane_world_y, ring_world_z,
                         lane_err, V_nav, A_nav, 4))
        {
          ROS_INFO("[4] lane end ok, move to wait point");
          mission_num = 5;
          last_request = ros::Time::now();
        }
        break;

      // ---- case 5：横移到环前等待点，并清掉旧检测结果 ----
      case 5:
        if (cruise_world(wait_world_x, wait_world_y, ring_world_z,
                         nav_err, V_fine, A_fine, 5))
        {
          ROS_INFO("[5] at wait point, hover for point cloud");
          ring_new = false;
          ring_buf_n = 0;
          ring_buf_i = 0;
          ring_locked = false;
          retry_count = 0;
          watch_msg_cnt = ring_msg_cnt;
          wait_start = ros::Time::now();
          mission_num = 6;
          last_request = ros::Time::now();
        }
        break;

      // ---- case 6：原地悬停，等点云刷新（位置保持，别用 hover() 免得跟着漂） ----
      case 6:
        hold_world(wait_world_x, wait_world_y, ring_world_z);
        if ((ros::Time::now() - wait_start).toSec() >= wait_hover_sec)
        {
          ROS_INFO("[6] hover done, waiting ring on /point_topic");
          mission_num = 7;
          last_request = ros::Time::now();
        }
        break;

      // ---- case 7：判断环心，最近 N 帧均值 + 偏差在 lock_tol 内才锁定 ----
      case 7:
      {
        // 悬停期间继续保持位置，否则会漂
        hold_world(wait_world_x, wait_world_y, ring_world_z);

        if (ring_new)
        {
          ring_new = false;
          ring_push(ring_raw_x, ring_raw_y);

          float fx = 0.0f, fy = 0.0f, dev = 0.0f;
          if (ring_fit(fx, fy, dev))
          {
            ring_lock_x = fx;
            ring_lock_y = fy;
            ring_lock_z = ring_raw_z;
            ring_locked = true;

            // 【原始代码，已注释保留】
            // ROS_INFO("[7] ring locked world (%.2f, %.2f, %.2f)  %d 帧均值, 最大偏差 %.3f m",
            //          ring_lock_x, ring_lock_y, ring_lock_z, lock_need_hits, dev);

            // 【修改后】这里锁存的是 takeoff 环心。
            ROS_INFO("[7] ring locked takeoff (%.2f, %.2f, %.2f)  %d 帧均值, 最大偏差 %.3f m",
                     ring_lock_x, ring_lock_y, ring_lock_z, lock_need_hits, dev);
            mission_num = 8;
            last_request = ros::Time::now();
          }
          else
          {
            ROS_INFO("[7] ring candidate (%.2f, %.2f), %d/%d 帧, 最大偏差 %.3f m (限 %.2f)",
                     fx, fy, ring_buf_n, lock_need_hits, dev, lock_tol);
          }
        }

        // 每秒报一次现场：收到了几条消息、最新环心、窗口攒了几帧
        {
          static ros::Time diag7 = ros::Time(0);
          if ((ros::Time::now() - diag7).toSec() > 1.0)
          {
            diag7 = ros::Time::now();
            ROS_WARN("[7] wait ring: 本段新消息 %d 条, last(%.2f,%.2f,%.2f), 窗口 %d/%d 帧, t=%.1f/%.1fs, retry=%d",
                     ring_msg_cnt - watch_msg_cnt, ring_raw_x, ring_raw_y, ring_raw_z,
                     ring_buf_n, lock_need_hits,
                     (ros::Time::now() - wait_start).toSec(),
                     wait_hover_sec + lock_timeout, retry_count);
            if (ring_msg_cnt - watch_msg_cnt == 0)
            {
              ROS_WARN("[7] /point_topic 一条都没收到：查 debug 那边 kMinCluster / kTolerance / "
                       "x∈(-1.0,1.5) y∈(-5.3,-3.7) 这个门限，以及 /cloud_registered 是不是空的");
            }
          }
        }

        if (mission_num == 7 &&
            (ros::Time::now() - wait_start).toSec() > wait_hover_sec + lock_timeout)
        {
          retry_count++;
          if (retry_count >= max_retry)
          {
            ROS_WARN("[7] ring not found after %d retries, skip and land", retry_count);
            mission_num = 11;
          }
          else
          {
            ROS_WARN("[7] ring not found, retry %d", retry_count);
            ring_buf_n = 0;
            ring_buf_i = 0;
            watch_msg_cnt = ring_msg_cnt;
            wait_start = ros::Time::now();
            mission_num = 6;
          }
          last_request = ros::Time::now();
        }
        break;
      }

      // ---- case 8：飞到环前对齐点 ----
      case 8:
        // 【原始代码，已注释保留】
        // if (cruise_world(ring_lock_x - ring_before, ring_lock_y, ring_lock_z,
        //                  fine_err, V_fine, A_fine, 8))

        // 【修改后】点云环心已经是 takeoff，不能再按 world 转换。
        if (cruise_takeoff(ring_lock_x - ring_before, ring_lock_y, ring_lock_z,
                           fine_err, V_fine, A_fine, 8))
        {
          ROS_INFO("[8] at ring front, ready to pass");
          mission_num = 9;
          last_request = ros::Time::now();
        }
        break;

      // ---- case 9：沿 +x 穿环 ----
      case 9:
        // 【原始代码，已注释保留】
        // if (cruise_world(ring_lock_x + ring_after, ring_lock_y, ring_lock_z,
        //                  fine_err, V_fine, A_fine, 9))

        // 【修改后】点云环心已经是 takeoff，不能再按 world 转换。
        if (cruise_takeoff(ring_lock_x + ring_after, ring_lock_y, ring_lock_z,
                           fine_err, V_fine, A_fine, 9))
        {
          ROS_INFO("[9] ring passed");
          wait_start = ros::Time::now();
          mission_num = 10;
          last_request = ros::Time::now();
        }
        break;

      // ---- case 10：穿环后原地稳一下，再降落 ----
      case 10:
        // 【原始代码，已注释保留】
        // hold_world(ring_lock_x + ring_after, ring_lock_y, ring_lock_z);

        // 【修改后】点云环心已经是 takeoff，不能再按 world 转换。
        hold_takeoff(ring_lock_x + ring_after, ring_lock_y, ring_lock_z);
        if ((ros::Time::now() - wait_start).toSec() >= after_hover_sec)
        {
          ROS_INFO("[10] stable, landing");
          mission_num = 11;
          last_request = ros::Time::now();
        }
        break;

      // ---- case 11：降落 ----
      case 11:
        // 速度指令先清零，避免 precision_land 的掩码里仍带速度分量
        setpoint_raw.velocity.x = 0;
        setpoint_raw.velocity.y = 0;
        setpoint_raw.velocity.z = 0;
        if (precision_land())
        {
          mission_num = -1; // 任务结束
          last_request = ros::Time::now();
        }
        break;
    }

    mavros_setpoint_pos_pub.publish(setpoint_raw);
    ros::spinOnce();
    rate.sleep();

    if (mission_num == -1)
    {
      ROS_INFO("ring test done, exit");
      exit(0);
    }
  }
  return 0;
}

