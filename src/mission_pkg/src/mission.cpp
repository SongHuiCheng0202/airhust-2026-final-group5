#include <mission_pkg/mission.h>

<<<<<<< HEAD
// 【新增】从真实话题获取一帧带超时的里程计，用于显式锁存 O0。
#include <ros/topic.h>

#include <clocale>
#include <cstdlib>
#include <iostream>
=======
#include <clocale>
#include <cstdlib>
#include <iostream>
#include <geometry_msgs/PoseStamped.h> // 【新增】必须引入 PoseStamped
>>>>>>> 85248d41bdbd44d8e3fe2f06e99ad3c45f923cec

using std::cout;
using std::endl;

// ==================== 全局 ====================
<<<<<<< HEAD
// 全部显性使用takeoff系，避免混乱，然后所有控制函数里面都加了takeoff -> odom的转换。
=======
>>>>>>> 85248d41bdbd44d8e3fe2f06e99ad3c45f923cec
int mission_num = 0;
float if_debug = 1;
float err_max = 0.25f;
ros::Time last_request;

<<<<<<< HEAD
=======
// 视觉区三块板（odom 坐标）
>>>>>>> 85248d41bdbd44d8e3fe2f06e99ad3c45f923cec
float scan_pts[SCAN_NUM][3] = {
	{15.0f, 2.0f, VISION_ALTITUDE},
	{15.0f, 0.0f, VISION_ALTITUDE},
	{15.0f, -2.0f, VISION_ALTITUDE}};

float target_img_x = 0;
float target_img_y = 0;

<<<<<<< HEAD

#define AVOID_WP_NUM 6
#define AVOID_WP_TIMEOUT 5.0  // 每个避障航点的最长等待时间，超时进入下一航点
#define AVOID_ERR_MAX 0.3f    // 避障到位误差；其他航点仍使用 err_max
=======
// 避障航点（odom，相对起飞点；避障区 task x 1~7 → odom 0.5~6.5）
#define AVOID_WP_NUM 6
>>>>>>> 85248d41bdbd44d8e3fe2f06e99ad3c45f923cec
float avoid_wps[AVOID_WP_NUM][2] = {
	{0.5f, 1.0f},
	{2.0f, 1.0f},
	{3.5f, 1.0f},
	{5.0f, 1.0f},
	{6.5f, 1.0f},
<<<<<<< HEAD
	{7.0f, 1.0f}};

// 环区降级点（无点云时用）
// 统一在 mission.h 定义为随机环心范围中点 (9.75,-0.5)，供环区函数实际使用。
=======
	{7.5f, 1.0f}};

// 环区降级点（无点云时用）
#define RING_FALLBACK_X 9.5f
#define RING_FALLBACK_Y -0.5f
>>>>>>> 85248d41bdbd44d8e3fe2f06e99ad3c45f923cec

// 二维码位置
#define QR_X 13.0f
#define QR_Y 0.0f

void print_param()
{
	cout << "=== 控制参数 ===" << endl;
	cout << "err_max: " << err_max << endl;
	cout << "ALTITUDE: " << ALTITUDE << endl;
	cout << "VISION_ALTITUDE: " << VISION_ALTITUDE << endl;
<<<<<<< HEAD
	cout << "MISSION_V_MAX: " << MISSION_V_MAX << " m/s" << endl;
	cout << "MISSION_A_MAX: " << MISSION_A_MAX << " m/s^2" << endl;
	cout << "AVOID_ERR_MAX: " << AVOID_ERR_MAX << " m" << endl;
	cout << "AVOID_WP_TIMEOUT: " << AVOID_WP_TIMEOUT << " s" << endl;
=======
>>>>>>> 85248d41bdbd44d8e3fe2f06e99ad3c45f923cec
	cout << "if_debug: " << if_debug << endl;
}

int main(int argc, char **argv)
{
	setlocale(LC_ALL, "");

	ros::init(argc, argv, "mission");
	ros::NodeHandle nh;

	// ---------- 订阅 ----------
	ros::Subscriber state_sub = nh.subscribe<mavros_msgs::State>("mavros/state", 10, state_cb);
	ros::Subscriber local_pos_sub = nh.subscribe<nav_msgs::Odometry>("/mavros/local_position/odom", 10, local_pos_cb);

	ros::Subscriber avoid_sub = nh.subscribe<geometry_msgs::Vector3>("/avoid/offset", 1, avoid_cb);
<<<<<<< HEAD
	ros::Subscriber gate_sub = nh.subscribe<pointcloud_hu::cloudpoint_msg_set>("/point_topic", 1, gate_cb);
=======
	
	// 【核心修改】改为订阅你发出的平滑环心坐标
	ros::Subscriber gate_sub = nh.subscribe<geometry_msgs::PoseStamped>("/gate/center", 1, gate_cb);
>>>>>>> 85248d41bdbd44d8e3fe2f06e99ad3c45f923cec

	ros::Subscriber qr_sub = nh.subscribe<std_msgs::String>("/vision/qr", 1, vision_qr_cb);
	ros::Subscriber pad_sub = nh.subscribe<std_msgs::String>("/vision/pad", 1, vision_pad_cb);

	// ---------- 发布 ----------
	ros::Publisher mavros_setpoint_pos_pub =
		nh.advertise<mavros_msgs::PositionTarget>("/mavros/setpoint_raw/local", 100);
	ros::Publisher phase_pub = nh.advertise<std_msgs::String>("/mission/phase", 1);

	// ---------- 服务 ----------
	ros::ServiceClient arming_client = nh.serviceClient<mavros_msgs::CommandBool>("mavros/cmd/arming");
	set_mode_client = nh.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");

	ros::Rate rate(20);

	nh.param<float>("err_max", err_max, 0.25);
	nh.param<float>("if_debug", if_debug, 1);
<<<<<<< HEAD
	
	// 这个是因为team.launch的时候日志刷新会覆盖1 to go on ，所以就让他自动起飞了
	bool auto_start = true;                        
	nh.param<bool>("auto_start", auto_start, true); 
	
	print_param();

	if (!auto_start)
	{
		int choice = 0;
		cout << "1 to go on , else to quit" << endl;
		std::cin >> choice;
		if (choice != 1)
			return 0;
	}
	else
	{
		cout << "auto_start = true，直接起飞" << endl;
	}
=======
	print_param();

	int choice = 0;
	cout << "1 to go on , else to quit" << endl;
	std::cin >> choice;
	if (choice != 1)
		return 0;
>>>>>>> 85248d41bdbd44d8e3fe2f06e99ad3c45f923cec

	ros::spinOnce();
	rate.sleep();

	while (ros::ok() && !current_state.connected)
	{
		ros::spinOnce();
		rate.sleep();
	}

<<<<<<< HEAD

	// 【修改后】若订阅尚未锁存 O0，从真实话题取一帧；最多等待 5 秒，不会无限阻塞。
	if (!flag_init_position)
	{
		const auto first_odom = ros::topic::waitForMessage<nav_msgs::Odometry>(
			"/mavros/local_position/odom", nh, ros::Duration(5.0));
		if (first_odom)
		{
			local_pos_cb(first_odom);
		}
	}
	if (!flag_init_position)
	{
		ROS_ERROR("[INIT] 5 秒内未收到 /mavros/local_position/odom，无法锁存 O0，任务退出");
		return 1;
	}

=======
>>>>>>> 85248d41bdbd44d8e3fe2f06e99ad3c45f923cec
	mavros_msgs::SetMode offb_set_mode;
	offb_set_mode.request.custom_mode = "OFFBOARD";
	mavros_msgs::CommandBool arm_cmd;
	arm_cmd.request.value = true;
	last_request = ros::Time::now();

<<<<<<< HEAD
	// ====================+++++++====================
	// ==================== 起飞段 ====================
	// ====================+++++++====================
=======
	// ==================== 起飞段 ====================
>>>>>>> 85248d41bdbd44d8e3fe2f06e99ad3c45f923cec
	while (ros::ok())
	{
		if (current_state.mode != "OFFBOARD" && (ros::Time::now() - last_request > ros::Duration(3.0)))
		{
			if (if_debug == 1)
			{
				if (set_mode_client.call(offb_set_mode) && offb_set_mode.response.mode_sent)
					ROS_INFO("Offboard enabled");
			}
			else
			{
				ROS_INFO("Waiting for OFFBOARD mode");
			}
			last_request = ros::Time::now();
		}
		else if (!current_state.armed && (ros::Time::now() - last_request > ros::Duration(3.0)))
		{
			if (arming_client.call(arm_cmd) && arm_cmd.response.success)
				ROS_INFO("Vehicle armed");
			last_request = ros::Time::now();
		}

<<<<<<< HEAD

		bool takeoff_pose_arrived = mission_pos_cruise(0, 0, ALTITUDE, 0, err_max);
		if (current_state.mode == "OFFBOARD" && current_state.armed &&
			takeoff_pose_arrived && ros::Time::now() - last_request > ros::Duration(1.0))
		{
			mission_num = 1;
			last_request = ros::Time::now();
			break;
		}
=======
		if (fabs(local_pos.pose.pose.position.z - ALTITUDE) < 0.2)
		{
			if (ros::Time::now() - last_request > ros::Duration(1.0))
			{
				mission_num = 1;
				last_request = ros::Time::now();
				break;
			}
		}

		mission_pos_cruise(0, 0, ALTITUDE, 0, err_max);
>>>>>>> 85248d41bdbd44d8e3fe2f06e99ad3c45f923cec
		mavros_setpoint_pos_pub.publish(setpoint_raw);
		ros::spinOnce();
		rate.sleep();
	}

	// ==================== 主任务段 ====================
	std::string last_phase = "";

	while (ros::ok())
	{
		ROS_WARN("mission_num = %d", mission_num);

		// ---- 发布 phase ----
		const char *ph = "DONE";
<<<<<<< HEAD
		// 状态映射，给其他节点看的
=======
>>>>>>> 85248d41bdbd44d8e3fe2f06e99ad3c45f923cec
		switch (mission_num)
		{
		case 1: ph = "TAKEOFF"; break;
		case 2: ph = "AVOID";   break;
		case 3:
<<<<<<< HEAD
		case 4:
		case 5: ph = "RING";    break;
		case 6: ph = "QR";      break;
		case 7:
		case 8: ph = "VISION";  break;
		case 9: ph = "LAND";    break;
		default: ph = "DONE";   break;
		}
		
		// 这里是判断状态改变才发消息，节省带宽
=======
		case 4: ph = "RING";    break;
		case 5: ph = "QR";      break;
		case 6:
		case 7: ph = "VISION";  break;
		case 8: ph = "LAND";    break;
		default: ph = "DONE";   break;
		}
>>>>>>> 85248d41bdbd44d8e3fe2f06e99ad3c45f923cec
		if (last_phase != ph)
		{
			std_msgs::String pm;
			pm.data = ph;
			phase_pub.publish(pm);
			ROS_INFO("phase -> %s", ph);
			last_phase = ph;
		}

		switch (mission_num)
		{
		// ========== 1：起飞稳定 ==========
		case 1:
			if (mission_pos_cruise(0, 0, ALTITUDE, 0, err_max))
			{
<<<<<<< HEAD
				//不知道这里ai为什么没用hover函数，但是也能跑就先不管了
				// 可能会有errmax的偏差，所以我把时间调长一点
				if (lib_time_record_func(3.5, ros::Time::now()))
				{
					
=======
				if (lib_time_record_func(1.0, ros::Time::now()))
				{
>>>>>>> 85248d41bdbd44d8e3fe2f06e99ad3c45f923cec
					static int wp_init = 0;
					(void)wp_init;
					mission_num = 2;
					last_request = ros::Time::now();
				}
			}
<<<<<<< HEAD
			/*else if (ros::Time::now() - last_request >= ros::Duration(3.0))
			{
		//这一段好像是容错，如果一直达不到目标高度就先不管了，进下一步。好像没啥用，我先注释了
				mission_num = 2;
				last_request = ros::Time::now();
				lib_time_init_flag = true;
			}*/
=======
			else if (ros::Time::now() - last_request >= ros::Duration(3.0))
			{
				mission_num = 2;
				last_request = ros::Time::now();
				lib_time_init_flag = true;
			}
>>>>>>> 85248d41bdbd44d8e3fe2f06e99ad3c45f923cec
			break;

		// ========== 2：避障穿越 ==========
		case 2:
		{
			static int awp = 0;
<<<<<<< HEAD
			static ros::Time avoid_wp_start(0);
			if (awp < AVOID_WP_NUM)
			{
				ros::Time now = ros::Time::now();
				if (avoid_wp_start.isZero())
				{
					avoid_wp_start = now;
					ROS_INFO("开始避障航点 %d，超时时间 %.1f s", awp, AVOID_WP_TIMEOUT);
				}

				bool reached = mission_avoid_cruise(avoid_wps[awp][0], avoid_wps[awp][1],
											   ALTITUDE, 0, AVOID_ERR_MAX);
				double elapsed = (now - avoid_wp_start).toSec();


				// 加上超时判断，未到位持续 5 秒也进入下一航点，避免永久卡住
				// 避障提升errormax，因为模型可能生成在预定航点然后一直卡那
				if (reached || elapsed >= AVOID_WP_TIMEOUT)
				{
					if (reached)
					{
						ROS_INFO("避障航点 %d (%.1f, %.1f) 到达", awp,
								 avoid_wps[awp][0], avoid_wps[awp][1]);
					}
					else
					{
						ROS_WARN("避障航点 %d 等待 %.1f s 未到位，超时进入下一航点",
								 awp, AVOID_WP_TIMEOUT);
					}
					awp++;
					avoid_wp_start = ros::Time(0);
					mission_reset_navigation_state();
=======
			if (awp < AVOID_WP_NUM)
			{
				if (mission_avoid_cruise(avoid_wps[awp][0], avoid_wps[awp][1],
										 ALTITUDE, 0, err_max))
				{
					ROS_INFO("避障航点 %d (%.1f, %.1f) 到达", awp,
							 avoid_wps[awp][0], avoid_wps[awp][1]);
					awp++;
>>>>>>> 85248d41bdbd44d8e3fe2f06e99ad3c45f923cec
				}
			}
			else
			{
				ROS_INFO("=== 避障区穿越完成 ===");
				mission_num = 3;
				last_request = ros::Time::now();
			}
			break;
		}
<<<<<<< HEAD
		// 这三个函数在定义的时候调用了那个环移动函数，在调用的时候统一了起飞系，这里咱不改了~
		// ========== 3：对准环心 ==========
		case 3:
			if (mission_ring_prepare(err_max))
=======

		// ========== 3：对准环心 ==========
		case 3:
			if (mission_align_ring(RING_FALLBACK_X, RING_FALLBACK_Y, err_max))
>>>>>>> 85248d41bdbd44d8e3fe2f06e99ad3c45f923cec
			{
				mission_num = 4;
				last_request = ros::Time::now();
			}
			break;
<<<<<<< HEAD
		// ========== 4：飞到环前点 ==========
		case 4:
			if (mission_ring_approach(err_max))
=======

		// ========== 4：穿越环 ==========
		case 4:
			if (mission_cross_ring(err_max))
>>>>>>> 85248d41bdbd44d8e3fe2f06e99ad3c45f923cec
			{
				mission_num = 5;
				last_request = ros::Time::now();
			}
			break;

<<<<<<< HEAD
		// ========== 5：穿到环后点 ==========
		case 5:
			if (mission_ring_through(err_max))
			{
				mission_num = 6;
				last_request = ros::Time::now();
			}
			break;
		// ========== 6：二维码解码 ==========
		case 6:
			if (mission_qr_decode(QR_X, QR_Y, ALTITUDE, err_max))
			{
				mission_scan_begin();
				mission_num = 7;
=======
		// ========== 5：二维码解码 ==========
		case 5:
			if (mission_qr_decode(QR_X, QR_Y, ALTITUDE, err_max))
			{
				mission_scan_begin();
				mission_num = 6;
>>>>>>> 85248d41bdbd44d8e3fe2f06e99ad3c45f923cec
				last_request = ros::Time::now();
			}
			break;

<<<<<<< HEAD
		// ========== 7：扫描三块板 ==========
		case 7:
=======
		// ========== 6：扫描三块板 ==========
		case 6:
>>>>>>> 85248d41bdbd44d8e3fe2f06e99ad3c45f923cec
			if (scan_idx < SCAN_NUM)
			{
				if (mission_scan_point(scan_pts[scan_idx][0], scan_pts[scan_idx][1],
									   scan_pts[scan_idx][2], err_max))
				{
					scan_idx++;
				}
			}
			else
			{
				mission_deduce_missing(scan_pts);

				ROS_INFO("扫描完成，识别 %d 类", (int)pad_map.size());
				for (std::map<std::string, std::pair<float, float> >::iterator it = pad_map.begin();
					 it != pad_map.end(); ++it)
				{
					ROS_INFO("  %s -> (%.1f, %.1f)", it->first.c_str(),
							 it->second.first, it->second.second);
				}

				if (mission_select_image(&target_img_x, &target_img_y))
<<<<<<< HEAD
					mission_num = 8;
				else
					mission_num = 9;
=======
					mission_num = 7;
				else
					mission_num = 8;
>>>>>>> 85248d41bdbd44d8e3fe2f06e99ad3c45f923cec

				last_request = ros::Time::now();
			}
			break;

<<<<<<< HEAD
		// ========== 8：飞到目标板 ==========
		case 8:
		if (mission_pos_cruise(target_img_x, target_img_y,
		                       VISION_ALTITUDE, 0, err_max))
			{
				ROS_INFO("=== 已到目标图片上方 (%.1f, %.1f) ===", target_img_x, target_img_y);
				mission_num = 9;
=======
		// ========== 7：飞到目标板 ==========
		case 7:
			if (mission_pos_cruise(target_img_x - init_position_x_take_off,
								   target_img_y - init_position_y_take_off,
								   VISION_ALTITUDE, 0, err_max))
			{
				ROS_INFO("=== 已到目标图片上方 (%.1f, %.1f) ===", target_img_x, target_img_y);
				mission_num = 8;
>>>>>>> 85248d41bdbd44d8e3fe2f06e99ad3c45f923cec
				last_request = ros::Time::now();
			}
			break;

<<<<<<< HEAD
		// ========== 9：降落 ==========
		case 9:
=======
		// ========== 8：降落 ==========
		case 8:
>>>>>>> 85248d41bdbd44d8e3fe2f06e99ad3c45f923cec
			if (mission_auto_land())
			{
				mission_num = -1;
			}
			break;

		default:
			break;
		}

		mavros_setpoint_pos_pub.publish(setpoint_raw);
		ros::spinOnce();
		rate.sleep();

		if (mission_num == -1)
		{
			ROS_INFO("=== 任务结束 ===");
			return 0;
		}
	}
	return 0;
}
