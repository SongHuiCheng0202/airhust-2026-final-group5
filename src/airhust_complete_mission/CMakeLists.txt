cmake_minimum_required(VERSION 3.0.2)
project(airhust_complete_mission)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  mavros_msgs
  nav_msgs
  sensor_msgs
  geometry_msgs
  pcl_ros
  pcl_conversions
  message_generation
  tf
)
find_package(PCL REQUIRED COMPONENTS common io filters segmentation surface kdtree features)


include_directories(include ${catkin_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS})

link_directories(${PCL_LIBRARY_DIRS})

add_definitions(${PCL_DEFINITIONS})

add_message_files(
  FILES
  PointWithNote.msg
  cloudpoint_msg_set.msg
)
generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ${PROJECT_NAME}
  CATKIN_DEPENDS roscpp std_msgs sensor_msgs geometry_msgs pcl_ros pcl_conversions mavros_msgs nav_msgs tf message_runtime
  DEPENDS PCL
)



add_executable(cloudpoint src/cloudpoint.cpp)
add_dependencies(cloudpoint
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)
target_link_libraries(cloudpoint
  ${catkin_LIBRARIES}
)

add_executable(template src/template.cpp)
add_dependencies(template
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)
target_link_libraries(template
  ${catkin_LIBRARIES}
)
catkin_install_python(PROGRAMS scripts/spawn_random.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

install(DIRECTORY launch worlds models
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
