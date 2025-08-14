#!/bin/bash
###
 # @Author: CYUN && cyun@tju.enu.cn
 # @Date: 2024-07-24 14:34:01
 # @LastEditors: CYUN && cyun@tju.enu.cn
 # @LastEditTime: 2024-12-21 19:53:29
 # @FilePath: /src/media/cyun/Ventoy/夹抱车/12.19/clamp_forklift_ws/src/auto_start/sh/start_work.sh
 # @Description: 启动作业，无终端版本
 # 
 # Copyright (c) 2024 by Tianjin University, All Rights Reserved. 
### 
# WORKSPACE_PATH="/home/nvidia/10.11_ws"
WORKSPACE_PATH="/home/nvidia/clamp_forklift_ws2"

# gnome-terminal --tab --title="start_all" -- bash -c "source $WORKSPACE_PATH/src/auto_start/sh/start_sim1.sh"
nohup bash -c "source $WORKSPACE_PATH/src/auto_start/sh/start_sim2.sh" > /dev/null 2>&1 &
