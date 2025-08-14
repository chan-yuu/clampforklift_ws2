#!/bin/bash
###
 # @Author: CYUN && cyun@tju.enu.cn
 # @Date: 2024-12-11 18:18:05
 # @LastEditors: CYUN && cyun@tju.enu.cn
 # @LastEditTime: 2025-01-13 21:23:43
 # @FilePath: /undefined/home/nvidia/clamp_forklift_ws2/src/auto_start/sh/auto_map/start_map_2_j.sh
 # @Description: 
 # 
 # Copyright (c) 2024 by Tianjin University, All Rights Reserved. 
### 
WORKSPACE_PATH="/home/nvidia/clamp_forklift_ws2"


# # lego_loam
# gnome-terminal --tab --title="loam" -- bash -c "source $WORKSPACE_PATH/devel/setup.bash;roslaunch lego_loam run.launch"
# sleep 3s
# # rosbag 等待播放完
# gnome-terminal --tab --title="rosbag" -- bash -c "rosbag play /home/nvidia/Documents/DATA/auto_map/lidar.bag"


nohup bash -c "source $WORKSPACE_PATH/devel/setup.bash;roslaunch lio_sam run.launch" > /dev/null 2>&1 &
sleep 3s
# nohup bash -c "rosbag play /home/nvidia/Documents/DATA/auto_map/lidar.bag" > /dev/null 2>&1 &
gnome-terminal --tab --title="rosbag" -- bash -c "rosbag play /home/nvidia/Documents/DATA/auto_map/lidar.bag"
