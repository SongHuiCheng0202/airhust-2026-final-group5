cmake_minimum_required(VERSION 3.0.2)
project(mission_pkg)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  nav_msgs
  mavros_msgs
  tf
  pointcloud_hu
)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS roscpp std_msgs geometry_msgs nav_msgs mavros_msgs tf pointcloud_hu
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

add_executable(mission_node src/mission.cpp)
target_link_libraries(mission_node ${catkin_LIBRARIES})
add_dependencies(mission_node ${catkin_EXPORTED_TARGETS})

