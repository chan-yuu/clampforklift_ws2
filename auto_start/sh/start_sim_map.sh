#!/bin/bash
###
 # @Author: CYUN && cyun@tju.enu.cn
 # @Date: 2024-07-24 14:34:01
 # @LastEditors: CYUN && cyun@tju.enu.cn
 # @LastEditTime: 2025-01-13 21:18:14
 # @FilePath: /undefined/home/nvidia/clamp_forklift_ws2/src/auto_start/sh/start_sim_map.sh
 # @Description: 启动的第一步：roscore 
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
sleep 1s
# WORKSPACE_PATH="/home/nvidia/10.11_ws"
WORKSPACE_PATH="/home/nvidia/clamp_forklift_ws2"

# nohup bash -c 'source /home/cyun/forklift_sim_ws/devel/setup.bash && rosrun forklift_gazebo 1.py >/dev/null 2>&1' &
# gnome-terminal --tab --title="keyboard_auto_all" -- bash -c "source /opt/ros/noetic/setup.bash;source $WORKSPACE_PATH/devel/setup.bash; roscore"
# gnome-terminal --tab --title="start" -- bash -c "source /opt/ros/noetic/setup.bash;source $WORKSPACE_PATH/devel/setup.bash && roslaunch auto_start auto_start.launch"

nohup bash -c "source /opt/ros/noetic/setup.bash;source $WORKSPACE_PATH/devel/setup.bash && roslaunch auto_start ui.launch" > /dev/null 2>&1 &
