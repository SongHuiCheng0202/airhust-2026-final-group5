#include <pcl/common/centroid.h>
#include <pcl/filters/crop_box.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl_conversions/pcl_conversions.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/Header.h>
#include <pointcloud_hu/cloudpoint_msg_set.h>
#include <pointcloud_hu/PointWithNote.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <vector>

using Cloud = pcl::PointCloud<pcl::PointXYZI>;


//////////////////////// 点云和参数 ////////////////////////

// 修改处理参数后重新编译。
constexpr double kLeaf = 0.08;
constexpr int kMeanK = 20;
constexpr double kStddev = 1.0;

// 【新增】内部点云始终使用 Gazebo world；仅在发布出口转换到起飞点相对坐标。
// takeoff = world - (-9.5, -4.0, 0.1)，轴向与 world/ENU 一致。
constexpr float kWorldToTakeoffX = 9.5f;
constexpr float kWorldToTakeoffY = 4.0f;
constexpr float kWorldToTakeoffZ = -0.1f;
constexpr char kOutputFrame[] = "takeoff";

template <typename PointT>
void worldToTakeoff(PointT& point) {
  point.x += kWorldToTakeoffX;
  point.y += kWorldToTakeoffY;
  point.z += kWorldToTakeoffZ;
}
//包围盒1
constexpr float kCropMinX = -10.0f;
constexpr float kCropMinY = -8.0f;
constexpr float kCropMinZ = 0.05f;
constexpr float kCropMaxX = 7.0f;
constexpr float kCropMaxY = 0.0f;
constexpr float kCropMaxZ = 2.0f;

//两侧墙的内表面
const float kWallY0 = -6.00f;   
const float kWallY1 = -3.00f;   
const float kWallIn  = 0.02f;   // 从墙面往里收多少，别超过 0.09（环离墙就 0.095）

//环心高度
const float kRingZ = 1.20f;     

//包围盒2
const float kX0 = -1.06f; 
const float kX1 =  1.56f; 
const float kY0 = kWallY0 + kWallIn;
const float kY1 = kWallY1 - kWallIn;
const float kZ0 =  0.68f;   
const float kZ1 =  1.72f;   

// 回调中复用的点云。
Cloud::Ptr map = pcl::make_shared<Cloud>();
Cloud::Ptr cropped = pcl::make_shared<Cloud>();
Cloud::Ptr filtered = pcl::make_shared<Cloud>();
Cloud::Ptr denoised = pcl::make_shared<Cloud>();
int frame_count = 0;


ros::Publisher pub_denoised;
ros::Publisher pub_msg;


//////////////////////// 处理函数 ////////////////////////

// 把新来的一帧并进累计点云。
void accumulate(const Cloud::ConstPtr& frame, Cloud& map) {
  map.reserve(map.size() + frame->size());   // 一次分够，避免反复扩容
  map.points.insert(map.points.end(),
                    frame->points.begin(), frame->points.end());
  map.width    = static_cast<std::uint32_t>(map.points.size());
  map.height   = 1;
  map.is_dense = true;
}

//裁剪
void crop(const Cloud::ConstPtr& cloud, Cloud& output,
          float min_x , float min_y , float min_z ,
          float max_x , float max_y , float max_z ) {
  output.clear();
  pcl::CropBox<pcl::PointXYZI> box;
  box.setInputCloud(cloud);
  box.setMin(Eigen::Vector4f(min_x, min_y, min_z, 1.0f));
  box.setMax(Eigen::Vector4f(max_x, max_y, max_z, 1.0f));
  box.filter(output);
}

//降采样
void downsample(const Cloud::ConstPtr& cloud, Cloud& output, float leaf) {
  pcl::VoxelGrid<pcl::PointXYZI> grid;
  grid.setInputCloud(cloud);
  grid.setLeafSize(leaf, leaf, leaf);
  grid.filter(output);
}

//去噪
void denoise(const Cloud::ConstPtr& cloud, Cloud& output, int mean_k, double stddev) {
  pcl::StatisticalOutlierRemoval<pcl::PointXYZI> sor;
  sor.setInputCloud(cloud);
  sor.setMeanK(mean_k);
  sor.setStddevMulThresh(stddev);
  sor.filter(output);
}


void point_publish(const Cloud::ConstPtr& cloud,
                   const ros::Publisher& pub,
                   const std_msgs::Header& header) {

  // 【修改后】沿用输入时间戳，并把输出坐标系明确设为 takeoff。
  pointcloud_hu::cloudpoint_msg_set po_msg;
  po_msg.header = header;
  if (po_msg.header.stamp.isZero()) {
    po_msg.header.stamp = ros::Time::now();
  }
  po_msg.header.frame_id = kOutputFrame;


  Cloud roi;
  crop(cloud, roi, kX0, kY0, kZ0, kX1, kY1, kZ1);

  if (!roi.empty()) {
    Eigen::Vector4f c;
    pcl::compute3DCentroid(roi, c);   // 对称的方框，质心就是孔中心

    pointcloud_hu::PointWithNote p1;

    // 【修改后】环心与点云一样，在发布出口从 world 转到 takeoff。
    p1.point.x = c[0] + kWorldToTakeoffX;
    p1.point.y = c[1] + kWorldToTakeoffY;
    p1.point.z = kRingZ + kWorldToTakeoffZ;  // world 1.2 m -> takeoff 1.1 m
    p1.note = "穿环中心点";
    po_msg.watpoints.push_back(p1);

    ROS_INFO("[ring] point count : %zu  -> takeoff center (%.2f, %.2f, %.2f[I set])",
             roi.size(), p1.point.x, p1.point.y, p1.point.z);
  }

  pub.publish(po_msg);
}


//////////////////////// 回调函数 ////////////////////////

template <typename CloudT>
void publishCloud(const CloudT& cloud, const ros::Publisher& pub, const std_msgs::Header& header) {

  CloudT output = cloud;
  for (auto& point : output.points) {
    worldToTakeoff(point);
  }

  sensor_msgs::PointCloud2 msg;
  pcl::toROSMsg(output, msg);
  msg.header = header;
  msg.header.frame_id = kOutputFrame;
  pub.publish(msg);
}

void cloudCallback(const sensor_msgs::PointCloud2::ConstPtr& msg) {
  auto frame = pcl::make_shared<Cloud>();
  pcl::fromROSMsg(*msg, *frame);


  accumulate(frame, *map);
  const auto accumulated_size = map->size();
  crop(map, *cropped,kCropMinX, kCropMinY, kCropMinZ, kCropMaxX, kCropMaxY, kCropMaxZ);
  downsample(cropped, *filtered, kLeaf);
  denoise(filtered, *denoised, kMeanK, kStddev);


  publishCloud(*denoised, pub_denoised, msg->header);
  point_publish(denoised, pub_msg, msg->header);

  *map = *filtered;


}

//////////////////////// 主函数 ////////////////////////

int main(int argc, char** argv) {
  ros::init(argc, argv, "s07_pipeline");
  ros::NodeHandle nh;

  pub_denoised = nh.advertise<sensor_msgs::PointCloud2>("/pipeline_denoised", 1, true);

  pub_msg = nh.advertise<pointcloud_hu::cloudpoint_msg_set>("/point_topic",10);
  auto sub = nh.subscribe("/cloud_registered", 1, cloudCallback);
  ROS_INFO("s07_pipeline: subscribed /cloud_registered");
  ros::spin();
  return 0;
}
