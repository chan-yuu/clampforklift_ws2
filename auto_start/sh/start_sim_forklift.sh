#!/bin/bash
###
 # @Author: CYUN && cyun@tju.enu.cn
 # @Date: 2024-07-24 14:34:01
 # @LastEditors: CYUN && cyun@tju.enu.cn
 # @LastEditTime: 2024-12-21 19:53:41
 # @FilePath: /src/media/cyun/Ventoy/夹抱车/12.19/clamp_forklift_ws/src/auto_start/sh/start_sim_forklift.sh
 # @Description: 界面的启动，不需要终端
 # 
 # Copyright (c) 2024 by Tianjin University, All Rights Reserved. 
### 
rosclean purge -y
# 自动执行 sudo apt autoremove
# expect -c '
# set timeout -1
# spawn sudo apt autoremove
# expect "nvidia 的密码："
# send -- "q\r"
# interact
# '
sleep 0.5s
# WORKSPACE_PATH="/home/nvidia/10.11_ws"
WORKSPACE_PATH="/home/nvidia/clamp_forklift_ws2"

# gnome-terminal --tab --title="keyboard_auto_all" -- bash -c "source /opt/ros/noetic/setup.bash;source $WORKSPACE_PATH/devel/setup.bash; roscore"
# gnome-terminal --tab --title="start" -- bash -c "source /opt/ros/noetic/setup.bash;source $WORKSPACE_PATH/devel/setup.bash && roslaunch auto_start auto_start.launch"

nohup bash -c "source /opt/ros/noetic/setup.bash;source $WORKSPACE_PATH/devel/setup.bash && roslaunch auto_start auto_start.launch" > /dev/null 2>&1 &
