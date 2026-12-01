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
#include <airhust_complete_mission/cloudpoint_msg_set.h>
#include <airhust_complete_mission/PointWithNote.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <vector>

using Cloud = pcl::PointCloud<pcl::PointXYZI>;
// using ColoredCloud = pcl::PointCloud<pcl::PointXYZRGB>;

//////////////////////// 点云和参数 ////////////////////////

// 修改处理参数后重新编译。
constexpr double kLeaf = 0.08;
constexpr int kMeanK = 20;
constexpr double kStddev = 1.0;
constexpr double kTolerance = 0.20;
constexpr int kMinCluster = 20;

// 裁剪范围按点云坐标系和任务调整。
constexpr float kCropMinX = -10.0f;
constexpr float kCropMinY = -8.0f;
constexpr float kCropMinZ = 0.05f;
constexpr float kCropMaxX = 7.0f;
constexpr float kCropMaxY = 0.0f;
constexpr float kCropMaxZ = 2.0f;
// 回调中复用的点云。
Cloud::Ptr map = pcl::make_shared<Cloud>();
Cloud::Ptr cropped = pcl::make_shared<Cloud>();
Cloud::Ptr filtered = pcl::make_shared<Cloud>();
Cloud::Ptr denoised = pcl::make_shared<Cloud>();
int frame_count = 0;
/*
ros::Publisher pub_accumulated;
ros::Publisher pub_cropped;
ros::Publisher pub_filtered;
ros::Publisher pub_result;
*/
ros::Publisher pub_denoised;
ros::Publisher pub_msg;


//////////////////////// 处理函数 ////////////////////////

// 把新来的一帧并进累计点云。
void accumulate(const Cloud::ConstPtr& frame, Cloud& map) {
  // ---- TODO 1 -------------------------------------------------------------
  // 把 frame 里的点追加到 map 末尾，再更新 width / height。
  // -------------------------------------------------------------------------
  map.reserve(map.size() + frame->size());   // 一次分够，避免反复扩容
  map.points.insert(map.points.end(),
                    frame->points.begin(), frame->points.end());
  map.width    = static_cast<std::uint32_t>(map.points.size());
  map.height   = 1;
  map.is_dense = true;
}

void crop(const Cloud::ConstPtr& cloud, Cloud& output) {
  output.clear();
  pcl::CropBox<pcl::PointXYZI> box;
  box.setInputCloud(cloud);
  box.setMin(Eigen::Vector4f(kCropMinX, kCropMinY, kCropMinZ, 1.0f));
  box.setMax(Eigen::Vector4f(kCropMaxX, kCropMaxY, kCropMaxZ, 1.0f));
  box.filter(output);
}

void downsample(const Cloud::ConstPtr& cloud, Cloud& output, float leaf) {
  // ---- TODO 2 -------------------------------------------------------------
  // 用 pcl::VoxelGrid 按 leaf 降采样，见 3.3。
  // -------------------------------------------------------------------------
  pcl::VoxelGrid<pcl::PointXYZI> grid;
  grid.setInputCloud(cloud);
  grid.setLeafSize(leaf, leaf, leaf);
  grid.filter(output);
}

void denoise(const Cloud::ConstPtr& cloud, Cloud& output, int mean_k, double stddev) {
  // ---- TODO 3 -------------------------------------------------------------
  // 用 pcl::StatisticalOutlierRemoval 去噪，见 3.3。
  // -------------------------------------------------------------------------
  pcl::StatisticalOutlierRemoval<pcl::PointXYZI> sor;
  sor.setInputCloud(cloud);
  sor.setMeanK(mean_k);
  sor.setStddevMulThresh(stddev);
  sor.filter(output);
}

void cluster(const Cloud::ConstPtr& cloud, std::vector<pcl::PointIndices>& clusters,
             double tolerance, int min_size) {
  clusters.clear();
  // ---- TODO 4 -------------------------------------------------------------
  // 用 pcl::EuclideanClusterExtraction 聚类，容差和最少点数用参数，见 3.5。
  // -------------------------------------------------------------------------
  pcl::search::KdTree<pcl::PointXYZI>::Ptr tree(
      new pcl::search::KdTree<pcl::PointXYZI>);
  tree->setInputCloud(cloud);

  pcl::EuclideanClusterExtraction<pcl::PointXYZI> ec;
  ec.setInputCloud(cloud);
  ec.setSearchMethod(tree);
  ec.setClusterTolerance(tolerance);
  ec.setMinClusterSize(min_size);
  // setMaxClusterSize 不设则默认 INT_MAX，这里不用管——但见下面第 2 条
  ec.extract(clusters);
}

// 参照 publishCloud 的思路：pub 由参数传入，函数内构造消息后只 publish 一次。
void point_publish(const Cloud& cloud,
                   const std::vector<pcl::PointIndices>& clusters,
                   const ros::Publisher& pub,
                   const std_msgs::Header& header) {
  const std::size_t shown = std::min<std::size_t>(clusters.size(), 10);
  airhust_complete_mission::cloudpoint_msg_set po_msg;

  po_msg.header.stamp = ros::Time::now();
  po_msg.header.frame_id = "world";
  (void)header;   // 与 publishCloud 保持同一套接口，当前固定用 world

  for (std::size_t c = 0; c < clusters.size(); ++c) {
    Eigen::Vector4f centroid;
    pcl::compute3DCentroid(cloud, clusters[c].indices, centroid);
    // 坐标判断完全按你原来的写法，一个都没改
    if (((centroid[0] < 1.5f) && (centroid[0] > -1.0f)) && ((centroid[1] < -3.7) && (centroid[1] > -5.3)))
    {
      airhust_complete_mission::PointWithNote p1;
      p1.point.x = centroid[0];
      p1.point.y = centroid[1];
      p1.point.z = 1.2f;
      p1.note = "穿环中心点";
      po_msg.watpoints.push_back(p1);
    }
  }

  // 和 publishCloud 一样，每次调用只发一条消息，不要放进上面的 for 循环
  pub.publish(po_msg);
}

/*
void colorClusters(const Cloud& cloud, const std::vector<pcl::PointIndices>& clusters,
                   ColoredCloud& colored) {
  colored.clear();
  colored.resize(cloud.size());
  for (std::size_t i = 0; i < cloud.size(); ++i) {
    colored[i].x = cloud.points[i].x;
    colored[i].y = cloud.points[i].y;
    colored[i].z = cloud.points[i].z;
    colored[i].r = 255;
    colored[i].g = 255;
    colored[i].b = 255;
  }
  const std::array<std::array<std::uint8_t, 3>, 8> palette{{
      {{255, 0, 0}},   {{0, 255, 0}},   {{0, 0, 255}},   {{255, 255, 0}},
      {{0, 255, 255}}, {{255, 0, 255}}, {{255, 128, 0}}, {{128, 0, 255}},
  }};
  for (std::size_t c = 0; c < clusters.size(); ++c) {
    const auto& color = palette[c % palette.size()];
    for (int idx : clusters[c].indices) {
      colored[idx].r = color[0];
      colored[idx].g = color[1];
      colored[idx].b = color[2];
    }
  }
}
*/
//////////////////////// 回调函数 ////////////////////////

template <typename CloudT>
void publishCloud(const CloudT& cloud, const ros::Publisher& pub, const std_msgs::Header& header) {
  sensor_msgs::PointCloud2 msg;
  pcl::toROSMsg(cloud, msg);
  msg.header = header;
  pub.publish(msg);
}

void cloudCallback(const sensor_msgs::PointCloud2::ConstPtr& msg) {
  auto frame = pcl::make_shared<Cloud>();
  pcl::fromROSMsg(*msg, *frame);


  accumulate(frame, *map);
  const auto accumulated_size = map->size();
  crop(map, *cropped);
  downsample(cropped, *filtered, kLeaf);
  denoise(filtered, *denoised, kMeanK, kStddev);

  std::vector<pcl::PointIndices> clusters;
  cluster(denoised, clusters, kTolerance, kMinCluster);
  /*
  ColoredCloud colored;
  colorClusters(*denoised, clusters, colored);
  */

  // 每步都发一份，调试时可以单独看哪一步不对；多发几份会略增加开销。
  //publishCloud(*map, pub_accumulated, msg->header);
  //publishCloud(*cropped, pub_cropped, msg->header);
  //publishCloud(*filtered, pub_filtered, msg->header);
  publishCloud(*denoised, pub_denoised, msg->header);
  point_publish(*denoised, clusters, pub_msg, msg->header);

  //publishCloud(colored, pub_result, msg->header);

  // 地图保持降采样后的规模，下一帧在上面继续叠加。
  *map = *filtered;

/*
  if (++frame_count % 10 == 0) {
    std::cout << "第 " << frame_count << " 帧: 累计 " << accumulated_size << " 点, 降采样 "
              << filtered->size() << ", 去噪 " << denoised->size() << ", "
              << clusters.size() << " 个簇\n";
    describeClusters(*denoised, clusters);
  }
  */
}

//////////////////////// 主函数 ////////////////////////

int main(int argc, char** argv) {
  ros::init(argc, argv, "s07_pipeline");
  ros::NodeHandle nh;
  /*
  pub_accumulated = nh.advertise<sensor_msgs::PointCloud2>("/pipeline_accumulated", 1, true);
  pub_cropped = nh.advertise<sensor_msgs::PointCloud2>("/pipeline_cropped", 1, true);
  pub_filtered = nh.advertise<sensor_msgs::PointCloud2>("/pipeline_filtered", 1, true);
  pub_result = nh.advertise<sensor_msgs::PointCloud2>("/pipeline_result", 1, true);
  */
  pub_denoised = nh.advertise<sensor_msgs::PointCloud2>("/pipeline_denoised", 1, true);
  pub_msg = nh.advertise<airhust_complete_mission::cloudpoint_msg_set>("/point_topic",10);
  auto sub = nh.subscribe("/cloud_registered", 1, cloudCallback);
  ROS_INFO("s07_pipeline: subscribed /cloud_registered");
  ros::spin();
  return 0;
}

