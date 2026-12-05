cmake_minimum_required(VERSION 3.0.2)
project(avoid_pkg)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  sensor_msgs
  nav_msgs
  geometry_msgs
  pcl_ros
  pcl_conversions
)

find_package(PCL REQUIRED COMPONENTS common)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)

link_directories(${PCL_LIBRARY_DIRS})

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS
    roscpp std_msgs sensor_msgs nav_msgs geometry_msgs
    pcl_ros pcl_conversions
  DEPENDS PCL
)

add_executable(avoidance_node src/avoidance_node.cpp)
target_link_libraries(avoidance_node ${catkin_LIBRARIES} ${PCL_LIBRARIES})
