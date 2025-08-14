#!/bin/bash
###
 # @Author: CYUN && cyun@tju.enu.cn
 # @Date: 2024-12-11 18:18:05
 # @LastEditors: CYUN && cyun@tju.enu.cn
 # @LastEditTime: 2024-12-19 14:24:00
 # @FilePath: /undefined/home/nvidia/clamp_forklift_ws2/src/lidar_camera_det/sh/start_camera_lidar_det.sh
 # @Description: 
 # 
 # Copyright (c) 2024 by Tianjin University, All Rights Reserved. 
### 
WORKSPACE_PATH="/home/nvidia/clamp_forklift_ws2"

gnome-terminal --tab --title="camera" -- bash -c "source $WORKSPACE_PATH/src/lidar_camera_det/sh/start_camera_lidar_det1.sh"