#include "avoid_pkg/avoidance_node.h"
#include <cmath>
// 【新增】引入队友的自定义消息头文件
#include <pointcloud_hu/cloudpoint_msg_set.h> 

AvoidanceNode::AvoidanceNode() : nh_("~") {
    // 加载参数
    nh_.param("safe_distance", safe_distance_, 1.5);
    nh_.param("k_att", k_att_, 1.0);
    nh_.param("k_rep", k_rep_, 10.0);
    nh_.param("k_tan", k_tan_, 3.0);
    nh_.param("max_force", max_force_, 2.0);
    nh_.param("filter_alpha", filter_alpha_, 0.3);
    nh_.param("goal_threshold", goal_threshold_, 1.0);
    nh_.param("goal_x", goal_x_, 7.0);
    nh_.param("goal_y", goal_y_, -3.0);
    nh_.param("ring_smooth_alpha", ring_smooth_alpha_, 0.3);
    nh_.param("ring_max_step", ring_max_step_, 0.1);

    latest_cloud_.reset(new pcl::PointCloud<pcl::PointXYZ>());
    last_offset_ = Eigen::Vector3d(0, 0, 0);
    has_valid_ring_ = false;

    // 订阅与发布
    cloud_sub_ = nh_.subscribe("/pipeline_denoised", 1, &AvoidanceNode::cloudCallback, this);
    odom_sub_ = nh_.subscribe("/mavros/local_position/odom", 1, &AvoidanceNode::odomCallback, this);
    phase_sub_ = nh_.subscribe("/mission/phase", 1, &AvoidanceNode::phaseCallback, this);
    
    // 订阅队友发的环心 (注意：去掉了类型参数，让它自动推导)
    ring_sub_ = nh_.subscribe("/point_topic", 1, &AvoidanceNode::ringCallback, this);

    avoid_pub_ = nh_.advertise<geometry_msgs::Vector3>("/avoid/offset", 10);
    target_pub_ = nh_.advertise<geometry_msgs::PoseStamped>("/gate/center", 10); 
}

void AvoidanceNode::odomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
    current_position_ = Eigen::Vector3d(msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z);
}

void AvoidanceNode::cloudCallback(const sensor_msgs::PointCloud2::ConstPtr& msg) {
    pcl::fromROSMsg(*msg, *latest_cloud_);
    last_cloud_time_ = ros::Time::now();
}

void AvoidanceNode::phaseCallback(const std_msgs::String::ConstPtr& msg) {
    current_phase_ = msg->data;
}

// 【核心修改】收到队友发来的自定义消息
void AvoidanceNode::ringCallback(const pointcloud_hu::cloudpoint_msg_set::ConstPtr& msg) {
    // 遍历数组，寻找标签为环的数据
    for (const auto& wp : msg->watpoints) {
        // 如果队友在 note 里写的是 "ring"（请与队友确认是否全小写）
        if (wp.note == "ring" || wp.note == "RING") { 
            latest_ring_target_.header.frame_id = "map";
            latest_ring_target_.pose.position.x = wp.point.x;
            latest_ring_target_.pose.position.y = wp.point.y;
            latest_ring_target_.pose.position.z = wp.point.z;
            latest_ring_target_.pose.orientation.w = 1.0; // 默认朝向
            
            has_valid_ring_ = true;
            break; // 找到一个环就可以退出循环了
        }
    }
}

// ========== 人工势场法 (带目标距离衰减) ==========
geometry_msgs::Vector3 AvoidanceNode::calculateAPF(const Eigen::Vector3d& current_pos) {
    Eigen::Vector3d goal_pos(goal_x_, goal_y_, current_pos.z());
    Eigen::Vector3d vec_to_goal = goal_pos - current_pos;
    double dist_to_goal = vec_to_goal.norm();

    // 1. 引力
    Eigen::Vector3d f_att = k_att_ * vec_to_goal;
    if (f_att.norm() > max_force_) f_att = f_att.normalized() * max_force_;

    // 2. 改进的斥力
    Eigen::Vector3d f_rep(0, 0, 0), f_tan(0, 0, 0);
    if (!latest_cloud_->empty()) {
        pcl::KdTreeFLANN<pcl::PointXYZ> kdtree;
        kdtree.setInputCloud(latest_cloud_);
        pcl::PointXYZ sp; sp.x = current_pos.x(); sp.y = current_pos.y(); sp.z = current_pos.z();
        std::vector<int> idx; std::vector<float> dist_sq;
        
        if (kdtree.radiusSearch(sp, safe_distance_, idx, dist_sq) > 0) {
            for (size_t i = 0; i < idx.size(); ++i) {
                pcl::PointXYZ pt = latest_cloud_->points[idx[i]];
                if (pt.z < 0.2 || pt.z > 2.0) continue;

                Eigen::Vector3d obs(pt.x, pt.y, pt.z);
                Eigen::Vector3d vec_to_obs = obs - current_pos; vec_to_obs.z() = 0;
                double dist_to_obs = vec_to_obs.norm();
                if (dist_to_obs < 0.3) dist_to_obs = 0.3;
                if (dist_to_obs > safe_distance_) continue;

                Eigen::Vector3d dir = vec_to_obs.normalized();
                
                // 核心改进：目标距离因子衰减
                double goal_factor = 1.0;
                if (dist_to_goal < goal_threshold_) {
                    goal_factor = std::pow(dist_to_goal / goal_threshold_, 2.0); 
                }

                // ================== 升级：双层连续斥力 ==================
  double inner_dist = 0.8; // 内层临界距离
  double k_rep_inner = 20.0; // 内层斥力增益

  // 1. 计算外层斥力（常规平滑势场）
  double f_outer = k_rep_ * (1.0 / dist_to_obs - 1.0 / safe_distance_) * (1.0 / (dist_to_obs * dist_to_obs));

 // 2. 计算内层斥力（近距离叠加，保证在 inner_dist 处为 0，实现连续）
 double f_inner = 0.0;
 if (dist_to_obs < inner_dist) {
    // 使用平方项保证一阶导数平滑
    f_inner = k_rep_inner * std::pow((1.0 / dist_to_obs - 1.0 / inner_dist), 2.0);
 }

// 3. 总斥力 = 外层 + 内层，并乘以目标距离衰减因子
double mag = (f_outer + f_inner) * goal_factor;

// 4. 安全限幅（防止极端情况）
if (mag > max_force_ * 1.5) mag = max_force_ * 1.5;
// =======================================================
                f_rep += dir * mag;

                // 切向力
                Eigen::Vector3d dir_tan(-dir.y(), dir.x(), 0); 
                if (dir_tan.dot(vec_to_goal.normalized()) < 0) dir_tan = -dir_tan; 
                f_tan += dir_tan * (k_tan_ * mag);
            }
        }
    }

    // 3. 合力与低通滤波
    Eigen::Vector3d f_total = f_att + f_rep + f_tan;
    if (f_total.norm() > max_force_) f_total = f_total.normalized() * max_force_;
    f_total = filter_alpha_ * f_total + (1.0 - filter_alpha_) * last_offset_;
    last_offset_ = f_total;

    geometry_msgs::Vector3 msg;
    msg.x = f_total.x(); msg.y = f_total.y(); msg.z = 0.0;
    return msg;
}

// ========== 环心平滑函数 ==========
geometry_msgs::PoseStamped AvoidanceNode::smoothRingCenter(const geometry_msgs::PoseStamped& new_ring) {
    geometry_msgs::PoseStamped out = new_ring;
    
    // 确保接收到的数据不是0点
    if (has_valid_ring_ && latest_ring_target_.pose.position.x != 0) {
        static geometry_msgs::PoseStamped last_out = new_ring;
        
        // 1. 低通滤波
        double sx = ring_smooth_alpha_ * new_ring.pose.position.x + (1.0 - ring_smooth_alpha_) * last_out.pose.position.x;
        double sy = ring_smooth_alpha_ * new_ring.pose.position.y + (1.0 - ring_smooth_alpha_) * last_out.pose.position.y;
        double sz = ring_smooth_alpha_ * new_ring.pose.position.z + (1.0 - ring_smooth_alpha_) * last_out.pose.position.z;

        // 2. 步长限幅
        double dx = sx - last_out.pose.position.x;
        double dy = sy - last_out.pose.position.y;
        double dz = sz - last_out.pose.position.z;
        double dist = std::sqrt(dx*dx + dy*dy + dz*dz);
        
        if (dist > ring_max_step_) {
            dx = dx / dist * ring_max_step_;
            dy = dy / dist * ring_max_step_;
            dz = dz / dist * ring_max_step_;
        }

        out.pose.position.x = last_out.pose.position.x + dx;
        out.pose.position.y = last_out.pose.position.y + dy;
        out.pose.position.z = last_out.pose.position.z + dz;
        
        out.header.frame_id = "map";
        out.pose.orientation.w = 1.0;
        last_out = out;
    }
    return out;
}

// ========== 主循环 ==========
void AvoidanceNode::run() {
    ros::Rate rate(10); 
    while (ros::ok()) {
        ros::spinOnce();
        bool cloud_fresh = (ros::Time::now() - last_cloud_time_).toSec() < 0.5;

        if (current_phase_ == "AVOID") {
            if (cloud_fresh) {
                geometry_msgs::Vector3 offset = calculateAPF(current_position_);
                avoid_pub_.publish(offset);
            }
        } 
        else if (current_phase_ == "RING") { // 只用穿环
            if (has_valid_ring_) {
                // 收到队友发来的点后，做平滑处理再发给主控
                geometry_msgs::PoseStamped smooth_ring = smoothRingCenter(latest_ring_target_);
                target_pub_.publish(smooth_ring);
            }
        }
        
        rate.sleep();
    }
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "avoidance_node");
    AvoidanceNode node;
    node.run();
    return 0;
}
