#!/bin/bash
WORKSPACE_PATH="/home/nvidia/mapping_ws"
SOURCE_PATH="/home/nvidia/Documents/DATA/auto_map"

# rosbag 最好是在建图起点开始，如果不是，那就先用rviz定位好
gnome-terminal --tab --title="rosbag" -- bash -c "rosbag record /gps_imu /map_pose -O $SOURCE_PATH/lidar_gps.bag"

# nohup bash -c "rosbag record /gps_imu /map_pose -O $SOURCE_PATH/lidar_gps.bag" > /dev/null 2>&1 &
