#!/bin/bash
roslaunch airhust_complete_mission mission.launch &
PID1=$!
roslaunch pointcloud_hu pointcloud_hu.launch &
PID2=$!
roslaunch avoid_pkg_vfh avoidance_node.launch &
PID3=$!
roslaunch mission_pkg mission.launch &
PID4=$!
roslaunch vision_pkg vision.launch &
PID5=$!
# 等待全部进程
wait $PID1 $PID2 $PID3 $PID4 $PID5

