#!/bin/bash
###
 # @Author: CYUN && cyun@tju.enu.cn
 # @Date: 2024-07-24 14:34:01
 # @LastEditors: CYUN && cyun@tju.enu.cn
 # @LastEditTime: 2024-12-25 13:07:41
 # @FilePath: /undefined/home/nvidia/clamp_forklift_ws2/src/auto_start/sh/start_all.sh
 # @Description: 启动传感器等，开机自启，无终端
 # 
 # Copyright (c) 2024 by Tianjin University, All Rights Reserved. 
### 
# WORKSPACE_PATH="/home/nvidia/10.11_ws"
sleep 8s
WORKSPACE_PATH="/home/nvidia/clamp_forklift_ws2"

# gnome-terminal --tab --title="start_all" -- bash -c "source $WORKSPACE_PATH/src/auto_start/sh/start_sim1.sh"
nohup bash -c "source $WORKSPACE_PATH/src/auto_start/sh/start_sim1.sh" > /dev/null 2>&1 &
