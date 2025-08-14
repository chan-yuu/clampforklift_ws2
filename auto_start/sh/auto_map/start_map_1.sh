#!/bin/bash
###
 # @Author: CYUN && cyun@tju.enu.cn
 # @Date: 2024-12-11 18:18:05
 # @LastEditors: CYUN && cyun@tju.enu.cn
 # @LastEditTime: 2025-01-13 21:28:12
 # @FilePath: /undefined/home/nvidia/clamp_forklift_ws2/src/auto_start/sh/auto_map/start_map_1.sh
 # @Description: 
 # 
 # Copyright (c) 2024 by Tianjin University, All Rights Reserved. 
### 
WORKSPACE_PATH="/home/nvidia/clamp_forklift_ws2"
SOURCE_PATH="/home/nvidia/Documents/DATA/auto_map"


# lidar
gnome-terminal --tab --title="rslidar" -- bash -c "source $WORKSPACE_PATH/devel/setup.bash;roslaunch rslidar_sdk start_rviz.launch"
sleep 1s

gnome-terminal --tab --title="rslidar" -- bash -c "source $WORKSPACE_PATH/devel/setup.bash;roslaunch perception gps.launch"
sleep 3s
# rosbag
gnome-terminal --tab --title="rosbag" -- bash -c "rosbag record /rslidar_points /imu -O $SOURCE_PATH/lidar.bag"

# nohup bash -c "source $WORKSPACE_PATH/devel/setup.bash;roslaunch rslidar_sdk start_rviz.launch" > /dev/null 2>&1 &
# sleep 3s
# nohup bash -c "rosbag record /rslidar_points -O $SOURCE_PATH/lidar.bag" > /dev/null 2>&1 &

