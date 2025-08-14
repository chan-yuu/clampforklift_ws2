#!/bin/bash
###
 # @Author: CYUN && cyun@tju.enu.cn
 # @Date: 2024-12-11 18:18:05
 # @LastEditors: CYUN && cyun@tju.enu.cn
 # @LastEditTime: 2025-01-13 21:25:09
 # @FilePath: /undefined/home/nvidia/clamp_forklift_ws2/src/auto_start/sh/auto_map/start_map_3_j.sh
 # @Description: 
 # 
 # Copyright (c) 2024 by Tianjin University, All Rights Reserved. 
### 
WORKSPACE_PATH="/home/nvidia/clamp_forklift_ws2"


# # 2d map
# gnome-terminal --tab --title="pcd2pgm" -- bash -c "source $WORKSPACE_PATH/devel/setup.bash;roslaunch pcd2pgm run_pgm.launch"
# sleep 5s
# # map_server
# gnome-terminal --tab --title="rosbag" -- bash -c "cd $WORKSPACE_PATH/src/ndt_localizer/map;rosrun map_server map_saver"

nohup bash -c "source $WORKSPACE_PATH/devel/setup.bash;roslaunch pcd2pgm run_pgm.launch" > /dev/null 2>&1 &
sleep 5s
nohup bash -c "cd $WORKSPACE_PATH/src/ndt_localizer/map;rosrun map_server map_saver" > /dev/null 2>&1 &