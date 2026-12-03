cmake_minimum_required(VERSION 3.0.2)
project(avoid_pkg)

## 查找依赖包
find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  sensor_msgs
  nav_msgs
  pcl_ros
  pcl_conversions
  pointcloud_hu
)

## 声明 catkin 包
catkin_package(
  INCLUDE_DIRS include
  LIBRARIES avoid_pkg
  CATKIN_DEPENDS roscpp std_msgs geometry_msgs sensor_msgs nav_msgs pcl_ros pcl_conversions pointcloud_hu
)

## 包含头文件目录
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

## 声明可执行文件
add_executable(avoidance_node src/avoidance_node.cpp)

## 链接库
target_link_libraries(avoidance_node ${catkin_LIBRARIES})
