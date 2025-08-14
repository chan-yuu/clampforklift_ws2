#!/bin/bash
###
 # @Author: CYUN && cyun@tju.enu.cn
 # @Date: 2024-12-11 18:18:05
 # @LastEditors: CYUN && cyun@tju.enu.cn
 # @LastEditTime: 2024-12-21 19:30:12
 # @FilePath: /src/media/cyun/Ventoy/夹抱车/12.19/mapping_ws/src/auto_start/sh/start_map_6_j.sh
 # @Description: 
 # 
 # Copyright (c) 2024 by Tianjin University, All Rights Reserved. 
### 
WORKSPACE_PATH="/home/nvidia/clamp_forklift_ws2"
# WORKSPACE_PATH="/home/cyun/learn_ws/mapping_ws"

# 转换，生成yaml
# gnome-terminal --tab --title="ndt-gps" -- bash -c "source $WORKSPACE_PATH/devel/setup.bash;rosrun ndt_localizer lidar_gps_fusion.py"

nohup bash -c "source $WORKSPACE_PATH/devel/setup.bash;rosrun ndt_localizer lidar_gps_fusion.py" > /dev/null 2>&1 &
