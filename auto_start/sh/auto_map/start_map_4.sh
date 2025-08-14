#!/bin/bash
###
 # @Author: CYUN && cyun@tju.enu.cn
 # @Date: 2024-12-15 15:57:45
 # @LastEditors: CYUN && cyun@tju.enu.cn
 # @LastEditTime: 2025-01-13 21:36:14
 # @FilePath: /undefined/home/nvidia/clamp_forklift_ws2/src/auto_start/sh/auto_map/start_map_4.sh
 # @Description: 
 # 
 # Copyright (c) 2024 by Tianjin University, All Rights Reserved. 
### 
WORKSPACE_PATH="/home/nvidia/clamp_forklift_ws2"
SOURCE_PATH="/home/nvidia/Documents/DATA/auto_map"

# lidar
gnome-terminal --tab --title="rslidar" -- bash -c "source $WORKSPACE_PATH/devel/setup.bash;roslaunch rslidar_sdk start.launch"
sleep 2s
# description
gnome-terminal --tab --title="sim" -- bash -c "source $WORKSPACE_PATH/devel/setup.bash;roslaunch car_ori_display sim.launch"
sleep 2s
# ndt
gnome-terminal --tab --title="ndt_location" -- bash -c "source $WORKSPACE_PATH/devel/setup.bash;roslaunch ndt_localizer ndt_localizer_auto.launch"
sleep 1s
gnome-terminal --tab --title="gps" -- bash -c "source $WORKSPACE_PATH/devel/setup.bash;roslaunch perception gps.launch"


# nohup bash -c "source $WORKSPACE_PATH/devel/setup.bash;roslaunch rslidar_sdk start_no_rviz.launch" > /dev/null 2>&1 &
# sleep 2s
# nohup bash -c "source $WORKSPACE_PATH/devel/setup.bash;roslaunch car_ori_display sim.launch" > /dev/null 2>&1 &
# sleep 2s
# nohup bash -c "source $WORKSPACE_PATH/devel/setup.bash;roslaunch ndt_localizer ndt_localizer_rviz.launch" > /dev/null 2>&1 &
