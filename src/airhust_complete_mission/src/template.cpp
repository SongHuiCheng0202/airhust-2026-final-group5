#include <mission.h>
#include <airhust_complete_mission/cloudpoint_msg_set.h>

#include <clocale>
#include <cstdlib>
#include <iostream>

using std::cout;
using std::endl;

// 全局变量定义
int mission_num = 0;
float if_debug = 1;      // 1 = 自动 offboard，方便无人值守验证
float err_max = 0.2;

// ==================== 穿环验证参数（Gazebo world 坐标） ====================
// 起飞点世界坐标，必须和 mission.launch 里的 <arg name="x"/"y"/"z"> 一致
constexpr float START_WORLD_X = -9.5f;
constexpr float START_WORLD_Y = -4.0f;
constexpr float START_WORLD_Z = 0.1f;

// 环心高度：spawn_random.py 里 RING_Z = 1.2
constexpr float RING_WORLD_Z = 1.2f;
// 穿环前后各留出的距离
constexpr float RING_BEFORE  = 1.5f;
constexpr float RING_AFTER   = 1.5f;

// 柱区外侧的空通道观察点（柱区 y ∈ [-5.6, -0.4]，走 y = -7.2 这条）
constexpr float LANE_WORLD_X = -2.0f;
constexpr float LANE_WORLD_Y = -7.2f;

// 等待点云报出环心的最长时间
constexpr float WAIT_RING_SEC = 30.0f;

// 环面垂直于 x 轴，机头固定朝 +x，沿 +x 穿过去
constexpr float TARGET_YAW = 0.0f;

// 穿环阶段的位置误差，比巡航收得更紧，避免擦到环边
constexpr float RING_ERR = 0.10f;

// ==================== 点云给的环心 ====================
bool  ring_valid   = false;
float ring_world_x = 0.0f;
float ring_world_y = 0.0f;

// 锁定后的目标：飞行途中不再跟着点云抖动
float ring_lock_x = 0.0f;
float ring_lock_y = 0.0f;

ros::Time ring_wait_start;

void ring_cb(const airhust_complete_mission::cloudpoint_msg_set::ConstPtr &msg)
{
  for (const auto &p : msg->watpoints)
  {
    if (p.note == "穿环中心点")
    {
      ring_world_x = p.point.x;
      ring_world_y = p.point.y;
      ring_valid = true;
      ROS_INFO("[RING] world (%.2f, %.2f, %.2f)", ring_world_x, ring_world_y, p.point.z);
      return;
    }
  }
}

// 世界坐标 -> mission_pos_cruise 参数（该函数以起飞点为原点）
inline float wx(float v) { return v - START_WORLD_X; }
inline float wy(float v) { return v - START_WORLD_Y; }
inline float wz(float v) { return v - START_WORLD_Z; }

void print_param()
{
  std::cout << "=== 穿环验证参数 ===" << std::endl;
  std::cout << "err_max: " << err_max << std::endl;
  std::cout << "ALTITUDE: " << ALTITUDE << std::endl;
  std::cout << "if_debug: " << if_debug << std::endl;
  std::cout << "start world: (" << START_WORLD_X << ", " << START_WORLD_Y << ", " << START_WORLD_Z << ")" << std::endl;
  std::cout << "lane point : (" << LANE_WORLD_X << ", " << LANE_WORLD_Y << ", " << RING_WORLD_Z << ")" << std::endl;
  if (if_debug == 1) cout << "自动offboard" << std::endl;
  else cout << "遥控器offboard" << std::endl;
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
  ros::Subscriber ring_sub = nh.subscribe<airhust_complete_mission::cloudpoint_msg_set>("/point_topic", 10, ring_cb);

  // 发布无人机多维控制话题
  ros::Publisher mavros_setpoint_pos_pub = nh.advertise<mavros_msgs::PositionTarget>("/mavros/setpoint_raw/local", 100);

  // 创建服务客户端
  ros::ServiceClient arming_client = nh.serviceClient<mavros_msgs::CommandBool>("mavros/cmd/arming");
  ros::ServiceClient set_mode_client = nh.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");

  // 设置话题发布频率，需要大于2Hz
  ros::Rate rate(20);

  // 参数读取
  nh.param<float>("err_max", err_max, 0.2f);
  nh.param<float>("if_debug", if_debug, 1.0f);
  print_param();

  ros::spinOnce();
  rate.sleep();

  // 等待连接到飞控
  while (ros::ok() && !current_state.connected)
  {
    ros::spinOnce();
    rate.sleep();
  }

  // 设置为offboard模式
  mavros_msgs::SetMode offb_set_mode;
  offb_set_mode.request.custom_mode = "OFFBOARD";

  // 请求无人机解锁
  mavros_msgs::CommandBool arm_cmd;
  arm_cmd.request.value = true;

  // 记录当前时间
  ros::Time last_request = ros::Time::now();

  // ==================== 起飞段：沿用原逻辑 ====================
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

    // 到达起飞高度后进入任务
    if (fabs(local_pos.pose.pose.position.z - ALTITUDE) < 0.2)
    {
      if (ros::Time::now() - last_request > ros::Duration(1.0))
      {
        mission_num = 2;
        last_request = ros::Time::now();
        break;
      }
    }

    mission_pos_cruise(0, 0, ALTITUDE, TARGET_YAW, err_max);
    mavros_setpoint_pos_pub.publish(setpoint_raw);
    ros::spinOnce();
    rate.sleep();
  }

  // ==================== 穿环段 ====================
  while (ros::ok())
  {
    ROS_WARN("mission_num = %d", mission_num);

    switch (mission_num)
    {
      // 抬到穿环高度，先贴到左侧通道
      case 2:
        if (mission_pos_cruise(wx(START_WORLD_X), wy(LANE_WORLD_Y), wz(RING_WORLD_Z), TARGET_YAW, err_max))
        {
          ROS_INFO("[NAV] at lane start, go right along lane");
          mission_num = 3;
          last_request = ros::Time::now();
        }
        break;

      // 沿 y = -7.2 的空通道向右飞到观察点
      case 3:
        if (mission_pos_cruise(wx(LANE_WORLD_X), wy(LANE_WORLD_Y), wz(RING_WORLD_Z), TARGET_YAW, err_max))
        {
          ROS_INFO("[NAV] at lane observe point, wait for point cloud");
          mission_num = 4;
          ring_wait_start = ros::Time::now();
          last_request = ros::Time::now();
        }
        break;

      // 原地保持，等点云把环心报出来
      case 4:
        mission_pos_cruise(wx(LANE_WORLD_X), wy(LANE_WORLD_Y), wz(RING_WORLD_Z), TARGET_YAW, err_max);

        if (ring_valid)
        {
          ring_lock_x = ring_world_x;
          ring_lock_y = ring_world_y;
          ROS_INFO("[RING] locked at world (%.2f, %.2f), go to front point", ring_lock_x, ring_lock_y);
          mission_num = 5;
          last_request = ros::Time::now();
        }
        else if (ros::Time::now() - ring_wait_start > ros::Duration(WAIT_RING_SEC))
        {
          ROS_WARN("[RING] nothing detected in %.0fs, skip ring and land", WAIT_RING_SEC);
          mission_num = 7;
          last_request = ros::Time::now();
        }
        break;

      // 飞到环前方（x 小的一侧）
      case 5:
        if (mission_pos_cruise(wx(ring_lock_x - RING_BEFORE), wy(ring_lock_y), wz(RING_WORLD_Z), TARGET_YAW, RING_ERR))
        {
          ROS_INFO("[NAV] at ring front, ready to pass");
          mission_num = 6;
          last_request = ros::Time::now();
        }
        break;

      // 沿 +x 穿过环
      case 6:
        if (mission_pos_cruise(wx(ring_lock_x + RING_AFTER), wy(ring_lock_y), wz(RING_WORLD_Z), TARGET_YAW, RING_ERR))
        {
          ROS_INFO("[RING] passed, landing");
          mission_num = 7;
          last_request = ros::Time::now();
        }
        break;

      // 降落
      case 7:
        if (precision_land())
        {
          mission_num = -1;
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

