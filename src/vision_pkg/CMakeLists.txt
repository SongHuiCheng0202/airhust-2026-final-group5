cmake_minimum_required(VERSION 3.0.2)
project(vision_pkg)

find_package(catkin REQUIRED COMPONENTS rospy std_msgs sensor_msgs cv_bridge)
catkin_package()

catkin_install_python(PROGRAMS
  scripts/vision_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

install(DIRECTORY templates launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
