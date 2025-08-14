#!/bin/bash
###
 # @Author: CYUN && cyun@tju.enu.cn
 # @Date: 2024-07-24 14:34:01
 # @LastEditors: CYUN && cyun@tju.enu.cn
 # @LastEditTime: 2024-12-22 20:12:37
 # @FilePath: /src/run/user/1000/gvfs/sftp:host=192.168.1.102/home/nvidia/clamp_forklift_ws2/src/lidar_camera_det/sh/start_camera_lidar_det1.sh
 # @Description: 
 # 
 # Copyright (c) 2024 by Tianjin University, All Rights Reserved. 
### 
WORKSPACE_PATH="/home/nvidia/clamp_forklift_ws2"

gnome-terminal --tab --title="camera" -- bash -c "source $WORKSPACE_PATH/devel/setup.bash; roslaunch camera_dev camera_node.launch"
sleep 3s
gnome-terminal --tab --title="det" -- bash -c "source $WORKSPACE_PATH/devel/setup.bash; roslaunch lidar_camera_det lidar_camera_det.launch"
