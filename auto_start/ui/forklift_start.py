#!/usr/bin/env python
'''
Author: CYUN && cyun@tju.enu.cn
Date: 2024-07-24 14:34:29
LastEditors: CYUN && cyun@tju.enu.cn
LastEditTime: 2025-01-16 17:00:04
FilePath: /undefined/home/nvidia/clamp_forklift_ws2/src/auto_start/ui/forklift_start.py
Description: 功能启动UI开发

Copyright (c) 2024 by Tianjin University, All Rights Reserved. 
'''
import sys
import os
import rospy
from PyQt5.QtWidgets import QApplication,QMessageBox, QWidget, QPushButton, QVBoxLayout, QLabel, QGridLayout, QHBoxLayout, QFrame, QProgressBar, QCheckBox
from PyQt5.QtCore import Qt, QTimer, QTime
from PyQt5.QtGui import QIcon, QFont, QPixmap
from geometry_msgs.msg import Twist, TwistStamped
from std_msgs.msg import Float64
import time
import math
import subprocess


def run_command(command):
    global debug_mode
    if debug_mode:
        os.system(f'terminator -e "{command}" &')
    else:
        os.system(f'nohup {command} > /dev/null 2>&1 &')


def run_command_restart(command):
    os.system(f'gnome-terminal -e  "{command}" &')
def stop_command(command_name):
    os.system(f'pkill -f "{command_name}"')

def start_top(button):
    run_command("bash -c ' top;'")
    button.setStyleSheet('background-color: #5e35b1; color: white;')

def stop_top(button):
    stop_command("top")
    button.setStyleSheet('')

def start_urdf(button):
    run_command(f"bash -c 'source {WORKSPACE_PATH}/devel/setup.bash; roslaunch forklift_description real_clamp.launch'")
    button.setStyleSheet('background-color: #5e35b1; color: white;')

def stop_urdf(button):
    stop_command("real_clamp.launch")
    button.setStyleSheet('')

def start_rviz(button):
    run_command(f"bash -c 'source {WORKSPACE_PATH}/devel/setup.bash; roslaunch fusion_pointclouds fusion_pointclouds.launch;exec bash'")
    button.setStyleSheet('background-color: #5e35b1; color: white;')

def stop_rviz(button):
    stop_command("fusion_pointclouds.launch")
    button.setStyleSheet('')

def start_lidar_obstacle(button):
    run_command(f"bash -c 'source {WORKSPACE_PATH}/devel/setup.bash; roslaunch lidar_detection_track lidar_detection_track.launch;exec bash'")
    button.setStyleSheet('background-color: #5e35b1; color: white;')

def stop_lidar_obstacle(button):
    stop_command("lidar_detection_track.launch")
    button.setStyleSheet('')

def start_rviz_ui(button):
    run_command(f"bash -c 'source {WORKSPACE_PATH}/devel/setup.bash; roslaunch car_ori_display sim.launch'")
    button.setStyleSheet('background-color: #5e35b1; color: white;')

def stop_rviz_ui(button):
    stop_command("sim.launch")
    button.setStyleSheet('')

def start_forklift_grey_world(button):
    if (debug_mode):
        command = "bash -c 'source /home/nvidia/clamp_forklift_ws2/src/lidar_camera_det/sh/start_camera_lidar_det.sh;'"
        os.system(f'terminator -e "{command}" &')
    else:
        command = "bash -c 'source /home/nvidia/clamp_forklift_ws2/src/lidar_camera_det/sh/start_camera_lidar_det_j.sh;'"
        os.system(f'nohup {command} > /dev/null 2>&1 &')
    # run_command(f"bash -c 'source /home/nvidia/clamp_forklift_ws2/src/lidar_camera_det/sh/start_camera_lidar_det.sh;'")
    # run_command(f"bash -c 'source {WORKSPACE_PATH}/devel/setup.bash; roslaunch lidar_camera_det lidar_camera_det.launch;'")
    button.setStyleSheet('background-color: #5e35b1; color: white;')

def stop_forklift_grey_world(button):
    stop_command("lidar_camera_det.launch")
    button.setStyleSheet('')

def start_lidar_full_gazebo(button):
    run_command(f"bash -c 'source {WORKSPACE_PATH}/devel/setup.bash; roslaunch perception odom.launch'")
    button.setStyleSheet('background-color: #5e35b1; color: white;')

def stop_lidar_full_gazebo(button):
    stop_command("odom.launch")
    button.setStyleSheet('')

def start_lego_loam(button):
    run_command(f"bash -c 'source {WORKSPACE_PATH}/devel/setup.bash;rosrun auto_start pub_ui.py'")
    button.setStyleSheet('background-color: #5e35b1; color: white;')
def stop_lego_loam(button):
    stop_command("pub_ui.py")
    button.setStyleSheet('')

def start_lio_sam(button):
    run_command(f"bash -c 'source {WORKSPACE_PATH}/devel/setup.bash; roslaunch control pid_controller.launch'")
    button.setStyleSheet('background-color: #5e35b1; color: white;')

def stop_lio_sam(button):
    stop_command("pid_controller.launch")
    button.setStyleSheet('')

def start_forklift_gmapping(button):
    run_command(f"bash -c 'source {WORKSPACE_PATH}/devel/setup.bash; roslaunch control vehicle_control.launch'")
    button.setStyleSheet('background-color: #5e35b1; color: white;')

def stop_forklift_gmapping(button):
    stop_command("vehicle_control.launch")
    button.setStyleSheet('')

def start_yolov5ros(button):
    run_command(f"bash -c 'source {WORKSPACE_PATH}/devel/setup.bash; roslaunch control can_pub.launch'")
    button.setStyleSheet('background-color: #5e35b1; color: white;')

def stop_yolov5ros(button):
    stop_command("can_pub.launch")
    button.setStyleSheet('')

def start_forklift_nav(button):
    run_command(f"bash -c 'source /home/nvidia/.bashrc;source {WORKSPACE_PATH}/devel/setup.bash; rosrun smach_fork smach_visual.py'")
    button.setStyleSheet('background-color: #5e35b1; color: white;')

def stop_forklift_nav(button):
    stop_command("smach_visual.py")
    button.setStyleSheet('')

def start_forklift_mpc(button):
    run_command(f"bash -c 'source {WORKSPACE_PATH}/devel/setup.bash; roslaunch ndt_localizer ndt_localizer.launch'")
    button.setStyleSheet('background-color: #5e35b1; color: white;')

def stop_forklift_mpc(button):
    stop_command("ndt_localizer.launch")
    button.setStyleSheet('')

def start_keyboard_control(button):
    run_command(f"bash -c 'source {WORKSPACE_PATH}/devel/setup.bash; roslaunch control can_feedback.launch'")
    button.setStyleSheet('background-color: #5e35b1; color: white;')

def stop_keyboard_control(button):
    stop_command("can_feedback.launch")
    button.setStyleSheet('')

def start_det_3d(button):
    run_command(f"bash -c 'source {WORKSPACE_PATH}/devel/setup.bash;roslaunch perception location_ndt_gps.launch'")
    button.setStyleSheet('background-color: #5e35b1; color: white;')

def stop_det_3d(button):
    stop_command("location_ndt_gps.launch")
    button.setStyleSheet('')

def start_uav_sim(button):
    run_command(f"bash -c 'source {WORKSPACE_PATH}/devel/setup.bash;rosrun plotjuggler plotjuggler'")
    # time.sleep(6)
    # run_command(f"bash -c 'source {WORKSPACE_PATH}/devel/setup.bash;roslaunch uav_simulation uav_simulation.launch'")
    # time.sleep(1)
    # run_command(f"bash -c 'source {WORKSPACE_PATH}/devel/setup.bash;roslaunch uav_simulation referee_system.launch'")
    # time.sleep(1)
    # run_command(f"bash -c 'source {WORKSPACE_PATH}/devel/setup.bash;rosrun uav_simulation command_process.py'")
    # time.sleep(1)
    # run_command(f"bash -c 'source {WORKSPACE_PATH}/devel/setup.bash;rosrun uav_simulation keyboard_control.py'")
    button.setStyleSheet('background-color: #5e35b1; color: white;')

def stop_uav_sim(button):
    stop_command("plotjuggler")
    button.setStyleSheet('')

def start_ollama(button):
    run_command("bash -c 'rqt;'")
    button.setStyleSheet('background-color: #5e35b1; color: white;')

def stop_ollama(button):
    stop_command("rqt")
    button.setStyleSheet('')

def start_label(button):
    run_command(f"bash -c 'source {WORKSPACE_PATH}/devel/setup.bash; roslaunch camera_dev camera_node.launch'")
    button.setStyleSheet('background-color: #5e35b1; color: white;')
def stop_label(button):
    stop_command("camera_node.launch")
    button.setStyleSheet('')

def start_rl_td3(button):
    run_command(f"bash -c 'cd {WORKSPACE_PATH};catkin_make -DCATKIN_WHITELIST_PACKAGES=car_interfaces'")
    button.setStyleSheet('background-color: #5e35b1; color: white;')
def stop_rl_td3(button):
    stop_command("train_velodyne_td3.launch")
    button.setStyleSheet('')

def start_label_cloud(button):
    run_command(f"bash -c 'source {WORKSPACE_PATH}/devel/setup.bash;roslaunch hybrid_a_star run_hybrid_a_star.launch'")
    button.setStyleSheet('background-color: #5e35b1; color: white;')

def stop_label_cloud(button):
    stop_command("run_hybrid_a_star.launch")
    button.setStyleSheet('')


def start_joy_control(button):
    run_command("bash -c ' htop;'")
    button.setStyleSheet('background-color: #5e35b1; color: white;')

def stop_joy_control(button):
    stop_command("htop")
    button.setStyleSheet('')

def start_mapviz(button):
    run_command(f"bash -c 'source {WORKSPACE_PATH}/devel/setup.bash;roslaunch mapviz mapviz.launch'")
    button.setStyleSheet('background-color: #5e35b1; color: white;')

def stop_mapviz(button):
    stop_command("mapviz.launch")
    button.setStyleSheet('')

def start_forklift_sim(button):
    run_command(f"bash -c 'source {WORKSPACE_PATH}/devel/setup.bash;roslaunch forklift_nav forklift_nav_runner.launch'")
    button.setStyleSheet('background-color: #5e35b1; color: white;')
def stop_forklift_sim(button):
    stop_command("forklift_nav_runner.launch")
    button.setStyleSheet('')

def start_forklift_nav_2(button):
    run_command("bash -c ' gnome-mines;'")
    button.setStyleSheet('background-color: #5e35b1; color: white;')

def stop_forklift_nav_2(button):
    stop_command("gnome-mines")
    button.setStyleSheet('')

def start_forklift_nav_3(button):
    global debug_mode
    if(debug_mode):
        run_command(f"bash -c '{WORKSPACE_PATH}/src/auto_start/sh/start_all_d.sh'")
        button.setStyleSheet('background-color: #5e35b1; color: white;')
    else:
        run_command(f"bash -c '{WORKSPACE_PATH}/src/auto_start/sh/start_all_2.sh'")
        button.setStyleSheet('background-color: #5e35b1; color: white;')
        
    button.setStyleSheet('background-color: #5e35b1; color: white;')


def stop_forklift_nav_3(button):
    stop_command("real_clamp.launch")
    stop_command("sim.launch")
    stop_command("camera_node.launch")
    stop_command("lidar_camera_det.launch")
    stop_command("vehicle_control.launch")
    stop_command("location_ndt_gps.launch")
    stop_command("ndt_localizer.launch")
    stop_command("smach_fork.launch")
    stop_command("mapviz.launch")
    stop_command("lidar_obstacle_detection.launch")

    stop_command("run_hybrid_a_star.launch")
    stop_command("htop")
    stop_command("agv_status_report.py")
    stop_command("sub_cloud.py")
    stop_command("v2n.launch")
    stop_command("fusion_pointclouds.launch")

    stop_command("real_clamp.launch")
    stop_command("sim.launch")
    stop_command("camera_node.launch")
    stop_command("lidar_camera_det.launch")
    stop_command("vehicle_control.launch")
    stop_command("location_ndt_gps.launch")
    stop_command("ndt_localizer.launch")
    stop_command("smach_fork.launch")
    stop_command("run_hybrid_a_star.launch")
    stop_command("htop")
    stop_command("agv_status_report.py")
    stop_command("sub_cloud.py")
    stop_command("auto_start.launch")
    stop_command("v2n.launch")
    stop_command("fusion_pointclouds.launch")
    stop_command("forklift_start.py")
    QApplication.quit()
    button.setStyleSheet('')

def start_forklift_mpc_2(button):
    run_command(f"bash -c 'source {WORKSPACE_PATH}/devel/setup.bash;roslaunch smach_fork smach_fork.launch'")
    button.setStyleSheet('background-color: #5e35b1; color: white;')

def stop_forklift_mpc_2(button):
    stop_command("smach_fork.launch")
    button.setStyleSheet('')

def start_forklift_mpc_3(button):
    run_command(f"bash -c 'source {WORKSPACE_PATH}/devel/setup.bash;roslaunch v2n v2n.launch'")
    button.setStyleSheet('background-color: #5e35b1; color: white;')

def stop_forklift_mpc_3(button):
    stop_command("v2n.launch")
    button.setStyleSheet('')

def start_keyboard_control_2(button):
    run_command(f"bash -c 'source {WORKSPACE_PATH}/devel/setup.bash;rosrun joy_control keyboard_control.py'")
    button.setStyleSheet('background-color: #5e35b1; color: white;')

def stop_keyboard_control_2(button):
    stop_command("keyboard_control.py")
    button.setStyleSheet('')

def start_cotton_forklift(button):
    run_command(f"bash -c 'source {WORKSPACE_PATH}/devel/setup.bash;roslaunch forklift_gazebo clamp_forklift_sim.launch'")
    button.setStyleSheet('background-color: #5e35b1; color: white;')
def stop_cotton_forklift(button):
    stop_command("clamp_forklift_sim.launch")
    button.setStyleSheet('')

def start_cotton_joy_control(button):
    run_command(f"bash -c 'jstest /dev/input/js0;'")
    time.sleep(1)
    run_command(f"bash -c 'source {WORKSPACE_PATH}/devel/setup.bash;roslaunch joy_control cotton_joy.launch'")
    button.setStyleSheet('background-color: #5e35b1; color: white;')

def stop_cotton_joy_control(button):
    stop_command("jstest")
    stop_command("cotton_joy.launch")
    button.setStyleSheet('')

def start_cotton_keyboard_control(button):
    run_command(f"bash -c 'source {WORKSPACE_PATH}/devel/setup.bash;rosrun joy_control cotton_keyboard_control.py'")
    button.setStyleSheet('background-color: #5e35b1; color: white;')
def stop_cotton_keyboard_control(button):
    stop_command("cotton_keyboard_control.py")
    button.setStyleSheet('')

def start_cotton_sim2(button):
    run_command(f"bash -c 'source {WORKSPACE_PATH}/devel/setup.bash;roslaunch forklift_gazebo spawn_fork.launch'")
    button.setStyleSheet('background-color: #5e35b1; color: white;')
def stop_cotton_sim2(button):
    stop_command("spawn_fork.launch")
    button.setStyleSheet('')


def start_cotton_sim3(button):
    run_command(f"bash -c 'source {WORKSPACE_PATH}/devel/setup.bash;roslaunch clamp_fork spawn_fork.launch'")
    button.setStyleSheet('background-color: #5e35b1; color: white;')
def stop_cotton_sim3(button):
    stop_command("spawn_fork.launch")
    button.setStyleSheet('')

def start_cotton_loc(button):
    run_command(f"bash -c 'source {WORKSPACE_PATH}/devel/setup.bash;roslaunch clamp_fork ndt_localizer.launch'")
    button.setStyleSheet('background-color: #5e35b1; color: white;')
def stop_cotton_loc(button):
    stop_command("ndt_localizer.launch")
    button.setStyleSheet('')

def start_cotton_con(button):
    run_command(f"bash -c 'source {WORKSPACE_PATH}/devel/setup.bash;roslaunch control_pkg control.launch'")
    button.setStyleSheet('background-color: #5e35b1; color: white;')
def stop_cotton_con(button):
    stop_command("control.launch")
    button.setStyleSheet('')
def start_cotton_hybrid(button):
    run_command(f"bash -c 'source {WORKSPACE_PATH}/devel/setup.bash;roslaunch hybrid_a_star run_hybrid_a_star.launch'")
    button.setStyleSheet('background-color: #5e35b1; color: white;')
def stop_cotton_hybrid(button):
    stop_command("run_hybrid_a_star.launch")
    button.setStyleSheet('')

def start_cotton_smach(button):
    run_command(f"bash -c 'source {WORKSPACE_PATH}/devel/setup.bash;roslaunch smach_fork smach_service.launch'")
    button.setStyleSheet('background-color: #5e35b1; color: white;')
def stop_cotton_smach(button):
    stop_command("smach_service.launch")
    button.setStyleSheet('')

def start_cotton_smach_auto(button):
    run_command(f"bash -c 'source {WORKSPACE_PATH}/devel/setup.bash;roslaunch smach_fork smach_service_auto.launch'")
    button.setStyleSheet('background-color: #5e35b1; color: white;')
def stop_cotton_smach_auto(button):
    stop_command("smach_service_auto.launch")
    button.setStyleSheet('')

class RuntimeManager(QWidget):
    def __init__(self):
        super().__init__()
        # 读取传递的参数
        global WORKSPACE_PATH
        global debug_mode

        debug_mode = rospy.get_param('debug_mode', False)

        self.workspace_path = rospy.get_param('workspace_path', '/home/nvidia/10.11_ws')
        WORKSPACE_PATH = self.workspace_path
        
        self.commands = [
            ("AUTO DRIVE", start_forklift_nav_3, stop_forklift_nav_3),
            ("Top", start_top, stop_top),
            ("Htop", start_joy_control, stop_joy_control),
            ("Mapviz", start_mapviz, stop_mapviz),
            ("Rviz UI", start_rviz_ui, stop_rviz_ui),
            ("Lidar Fusion", start_rviz, stop_rviz),
            ("Location", start_det_3d, stop_det_3d),
            ("Lidar Obstacle", start_lidar_obstacle, stop_lidar_obstacle),
            # ("Camera", start_label, stop_label),
            ("Camera", start_forklift_grey_world, stop_forklift_grey_world),
            ("Planning", start_label_cloud, stop_label_cloud),
            ("Control", start_forklift_gmapping, stop_forklift_gmapping),
            ("Smach", start_forklift_mpc_2, stop_forklift_mpc_2),
            ("V2N", start_forklift_mpc_3, stop_forklift_mpc_3),
            ("Poltjuggle", start_uav_sim, stop_uav_sim),
            ("RQT", start_ollama, stop_ollama),
            ("Mines", start_forklift_nav_2, stop_forklift_nav_2),
            ("SmachCustom", start_forklift_nav, stop_forklift_nav),
        ]
        self.active_button_style = 'background-color: #5e35b1; color: white; font-size: 12pt; padding: 10px; min-width: 80px; min-height: 20px;'

        self.initUI()
        rospy.init_node('runtime_manager', anonymous=True)
        self.cmd_vel_subscriber = rospy.Subscriber('/twist', TwistStamped, self.update_velocity)
        self.steering_angle_subscriber = rospy.Subscriber('/steering_state', Float64, self.update_steering)

        self.linear_velocity = 0.0
        self.angular_velocity = 0.0
        self.last_received_time = QTime.currentTime()  # Record the time when a message is received
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh_velocity_display)
        self.timer.start(100)
    def is_program_running(self, program_name):
        try:
            result = subprocess.check_output(f"ps -ef | grep {program_name} | grep -v grep | wc -l", shell=True)
            count = int(result.decode('utf-8').strip())
            return count > 0
        except subprocess.CalledProcessError:
            return False
        
    def start_button_clicked(self, button, start_command, command_title):
        node_name_to_check = None
        # AUTO DRIVE 开启了太多内容，不好直接加到判断中
        if "Rviz UI" in command_title:
            node_name_to_check = "sim.launch"
        elif "Lidar Fusion" in command_title:
            node_name_to_check = "fusion_pointclouds.launch"
        elif "Location" in command_title:
            node_name_to_check = "location_ndt_gps.launch"
        elif "Camera" in command_title:
            node_name_to_check = "camera_node.launch"
        elif "Fusion detect" in command_title:
            node_name_to_check = "lidar_camera_det.launch"
        elif "Planning" in command_title:
            node_name_to_check = "run_hybrid_a_star.launch"
        elif "Control" in command_title:
            node_name_to_check = "vehicle_control.launch"
        elif "Smach" in command_title:
            node_name_to_check = "smach_fork.launch"
        elif "V2N" in command_title:
            node_name_to_check = "v2n.launch"
        elif "Lidar Obstacle" in command_title:
            node_name_to_check = "lidar_detection_track.launch"
            
        if node_name_to_check and self.is_program_running(node_name_to_check):
            print(f"{command_title} is already running.")
            # 弹出提示框告知用户程序已在运行
            msg_box = QMessageBox()
            msg_box.setIcon(QMessageBox.Information)
            msg_box.setText(f"{command_title} 已经启动!")
            msg_box.setWindowTitle("提示")
            msg_box.setStandardButtons(QMessageBox.Ok)
            msg_box.exec_()
            for index in range(len(self.commands)):
                if self.commands[index][0] == command_title:
                    start_button = self.grid_layout.itemAtPosition(index, 1).widget()
                    start_button.setStyleSheet(self.active_button_style)
                    return
        else:
            start_command(button)

    def initUI(self):
        self.setWindowTitle('Runtime Manager')
        self.setWindowIcon(QIcon(f'{WORKSPACE_PATH}/src/auto_start/png/icon.png'))

        # Styling
        button_style = 'font-size: 12pt; padding: 10px; min-width: 60px; min-height: 20px;'
        # active_button_style = 'background-color: #5e35b1; color: white; font-size: 12pt; padding: 10px; min-width: 80px; min-height: 20px;'

        # Layouts
        main_layout = QVBoxLayout()
        # grid_layout = QGridLayout()
        self.grid_layout = QGridLayout()

        # 添加调试模式复选框
        self.debug_checkbox = QCheckBox("Debug Mode")
        self.debug_checkbox.stateChanged.connect(self.update_debug_mode)
        main_layout.addWidget(self.debug_checkbox)

        # commands = [
        #     ("自动驾驶", start_forklift_nav_3, stop_forklift_nav_3),
        #     ("Top", start_top, stop_top),
        #     ("Htop", start_joy_control, stop_joy_control),
        #     ("Mapviz", start_mapviz, stop_mapviz),
        #     ("Rviz UI", start_rviz_ui, stop_rviz_ui),
        #     ("Lidar Fusion", start_rviz, stop_rviz),
        #     ("Location", start_det_3d, stop_det_3d),
        #     ("Camera", start_label, stop_label),
        #     ("Fusion detect", start_forklift_grey_world, stop_forklift_grey_world),
        #     ("Planning", start_label_cloud, stop_label_cloud),
        #     ("Control", start_forklift_gmapping, stop_forklift_gmapping),
        #     ("Smach", start_forklift_mpc_2, stop_forklift_mpc_2),
        #     ("V2N", start_forklift_mpc_3, stop_forklift_mpc_3),

        #     ("Poltjuggle", start_uav_sim, stop_uav_sim),
        #     ("RQT", start_ollama, stop_ollama),
        #     ("Mines", start_forklift_nav_2, stop_forklift_nav_2),
        # ]

        total_commands = len(self.commands)
        left_count = (total_commands + 1) // 2
        right_count = total_commands // 2

        print("Total commands:", total_commands)
        print("Left count:", left_count)
        print("Right count:", right_count)

        # Fill left column
        for index in range(left_count):
            title, start_command, stop_command = self.commands[index]
            label = QLabel(title)
            label.setAlignment(Qt.AlignCenter)
            label.setStyleSheet('font-size: 14pt;')

            start_button = QPushButton('Start')
            start_button.setStyleSheet(button_style)
            start_button.setFixedSize(150, 60)
            # start_button.clicked.connect(lambda _, b=start_button, cmd=start_command: cmd(b))
            start_button.clicked.connect(lambda _, b = start_button, cmd = start_command, title = title: self.start_button_clicked(b, cmd, title))

            stop_button = QPushButton('Stop')
            stop_button.setStyleSheet(button_style)
            stop_button.setFixedSize(150, 60)
            stop_button.clicked.connect(lambda _, b=start_button, cmd=stop_command: cmd(b))

            self.grid_layout.addWidget(label, index, 0)
            self.grid_layout.addWidget(start_button, index, 1)
            self.grid_layout.addWidget(stop_button, index, 2)

        # Fill right column
        for index in range(right_count):
            title, start_command, stop_command = self.commands[left_count + index]
            label = QLabel(title)
            label.setAlignment(Qt.AlignCenter)
            label.setStyleSheet('font-size: 14pt;')

            start_button = QPushButton('Start')
            start_button.setStyleSheet(button_style)
            start_button.setFixedSize(150, 60)
            # start_button.clicked.connect(lambda _, b=start_button, cmd=start_command: cmd(b))
            start_button.clicked.connect(lambda _, b = start_button, cmd = start_command, title = title: self.start_button_clicked(b, cmd, title))

            stop_button = QPushButton('Stop')
            stop_button.setStyleSheet(button_style)
            stop_button.setFixedSize(150, 60)
            stop_button.clicked.connect(lambda _, b=start_button, cmd=stop_command: cmd(b))

            self.grid_layout.addWidget(label, index, 3)
            self.grid_layout.addWidget(start_button, index, 4)
            self.grid_layout.addWidget(stop_button, index, 5)


        for index in range(len(self.commands)):
            title, _, _ = self.commands[index]
            node_name_to_check = None
            # 根据不同的启动命令添加更多的节点名判断
            if "Rviz UI" in title:
                node_name_to_check = "sim.launch"
            elif "Lidar Fusion" in title:
                node_name_to_check = "fusion_pointclouds.launch"
            elif "Location" in title:
                node_name_to_check = "location_ndt_gps.launch"
            elif "Camera" in title:
                node_name_to_check = "camera_node.launch"
            elif "Fusion detect" in title:
                node_name_to_check = "nodelet"#"lidar_camera_det.launch"
            elif "Planning" in title:
                node_name_to_check = "run_hybrid_a_star.launch"
            elif "Control" in title:
                node_name_to_check = "vehicle_control.launch"
            elif "Smach" in title:
                node_name_to_check = "smach_fork.launch"
            elif "V2N" in title:
                node_name_to_check = "v2n.launch"#"v2n.launch"
            elif "Lidar Obstacle" in title:
                node_name_to_check = "lidar_detection_track.launch"

            if node_name_to_check and self.is_program_running(node_name_to_check):
                # print("index:", index)
                button_column_index = 1 if index < left_count else 4
                index = index - left_count if index > left_count else index
                # print("button_column_index:", button_column_index)
                item = self.grid_layout.itemAtPosition(index, button_column_index)
                # item = self.grid_layout.itemAtPosition(index, button_column_index)
                
                if item:
                    start_button = item.widget()
                    if start_button:
                        start_button.setStyleSheet(self.active_button_style)
                        print(f"{title} is already running.")
                    else:
                        print(f"Warning: Widget at position for {title} is None")
                else:
                    print(f"Warning: No item found at position for {title}")

                        
        start_button_style = 'background-color: #08f311; color: black; font-size: 12pt; padding: 10px; min-width: 80px; min-height: 20px;'
        restart_button_style = 'background-color: #0074D9; color: black; font-size: 12pt; padding: 10px; min-width: 80px; min-height: 20px;'
        # 添加编译功能：
        catkin_button_style = 'background-color: #0074D9; color: black; font-size: 12pt; padding: 10px; min-width: 80px; min-height: 20px;'
        shutdown_button_style = 'background-color: #C40000; color: black; font-size: 12pt; padding: 10px; min-width: 80px; min-height: 20px;'
        horizontal_layout = QHBoxLayout()
        buttons = [
            ("开始作业", start_button_style, self.start_all),
            ("棉包使能",restart_button_style, self.restart_all),
            ("Catkin-Make",catkin_button_style, self.catkin_make),
            ("关闭",shutdown_button_style, self.shutdown)
        ]

        for title, style, command in buttons:
            button = QPushButton(title)
            button.setStyleSheet(style)
            button.setFixedSize(150, 60)
            button.clicked.connect(command)
            horizontal_layout.addWidget(button)

        main_layout.addLayout(horizontal_layout)

        # box Display
        velocity_layout = QHBoxLayout()

        # linear velocity display
        linear_frame = QFrame()
        linear_frame.setFrameShape(QFrame.StyledPanel)
        linear_frame.setStyleSheet('background-color: #e1f5fe; border: 2px solid #0288d1; border-radius: 10px; padding: 10px;')
        linear_layout = QVBoxLayout()

        self.linear_velocity_bar = QProgressBar()
        self.linear_velocity_bar.setOrientation(Qt.Vertical)
        self.linear_velocity_bar.setRange(0, 100)
        self.linear_velocity_bar.setValue(0)
        self.linear_velocity_bar.setTextVisible(False)
        self.linear_velocity_bar.setStyleSheet('QProgressBar::chunk {background-color: #0288d1;}')
        linear_layout.addWidget(self.linear_velocity_bar, alignment=Qt.AlignCenter)

        self.linear_velocity_label = QLabel("0.0 m/s")
        self.linear_velocity_label.setAlignment(Qt.AlignCenter)
        self.linear_velocity_label.setFont(QFont('Arial', 14))
        linear_layout.addWidget(self.linear_velocity_label, alignment=Qt.AlignCenter)

        linear_frame.setLayout(linear_layout)
        velocity_layout.addWidget(linear_frame)

        # angular velocity display
        angular_frame = QFrame()
        angular_frame.setFrameShape(QFrame.StyledPanel)
        angular_frame.setStyleSheet('background-color: #e1f5fe; border: 2px solid #d32f2f; border-radius: 10px; padding: 10px;')
        angular_layout = QVBoxLayout()

        self.angular_velocity_bar = QProgressBar()
        self.angular_velocity_bar.setOrientation(Qt.Vertical)
        self.angular_velocity_bar.setRange(0, 100)
        self.angular_velocity_bar.setValue(0)
        self.angular_velocity_bar.setTextVisible(False)
        self.angular_velocity_bar.setStyleSheet('QProgressBar::chunk {background-color: #d32f2f;}')
        angular_layout.addWidget(self.angular_velocity_bar, alignment=Qt.AlignCenter)

        self.angular_velocity_label = QLabel("0.0 deg")
        self.angular_velocity_label.setAlignment(Qt.AlignCenter)
        self.angular_velocity_label.setFont(QFont('Arial', 14))
        angular_layout.addWidget(self.angular_velocity_label, alignment=Qt.AlignCenter)

        angular_frame.setLayout(angular_layout)
        velocity_layout.addWidget(angular_frame)

        main_layout.addLayout(velocity_layout)
        main_layout.addLayout(self.grid_layout)

        # Add author information
        author_label = QLabel('Contributed by CYUN')
        author_label.setAlignment(Qt.AlignCenter)
        author_label.setStyleSheet('font-size: 12pt; color: black;')
        main_layout.addWidget(author_label)
        self.setLayout(main_layout)


    def update_debug_mode(self, state):
        global debug_mode
        debug_mode = (state == Qt.Checked)

    def start_all(self):
        run_command_restart(f"bash -c '{WORKSPACE_PATH}/src/auto_start/sh/start_work_d.sh'")

    def restart_all(self):
        run_command(f"bash -c 'source {WORKSPACE_PATH}/devel/setup.bash;rosrun smach_fork cli.py'")

    def catkin_make(self):
        # 进入工作空间编译
        run_command(f"bash -c 'source {WORKSPACE_PATH}/devel/setup.bash;cd {WORKSPACE_PATH};catkin_make;exec bash;'")

    def shutdown(self):
        # 关机
        # run_command(f"bash -c 'cd {WORKSPACE_PATH};source {WORKSPACE_PATH}/devel/setup.bash;catkin_make; exec bash;'")
        # stop_command("roscore")
        # stop_command("real_clamp.launch")
        # stop_command("sim.launch")
        # stop_command("camera_node.launch")
        # stop_command("lidar_camera_det.launch")
        stop_command("vehicle_control.launch")
        # stop_command("location_ndt_gps.launch")
        # stop_command("ndt_localizer.launch")
        stop_command("smach_fork.launch")

        stop_command("run_hybrid_a_star.launch")
        # stop_command("htop")
        # stop_command("agv_status_report.py")
        # stop_command("sub_cloud.py")
        # stop_command("auto_start.launch")
        # stop_command("v2n.launch")
        # stop_command("fusion_pointclouds.launch")
        stop_command("forklift_start.py")
        QApplication.quit()
        
    def update_velocity(self, msg):
        self.linear_velocity = msg.twist.linear.x
        # self.angular_velocity = msg.twist.angular.z
        self.last_received_time = QTime.currentTime()  # Update the time when a message is received

    def update_steering(self, msg):
        self.angular_velocity = msg.data * 180 / math.pi

    def refresh_velocity_display(self):

        # self.linear_velocity_label.setText(f"{self.linear_velocity:.2f} m/s")
        # self.angular_velocity_label.setText(f"{self.angular_velocity:.2f} rad/s")
        # self.angular_velocity_label.setText(f"{self.angular_velocity:.2f} rad/s")

        # self.linear_velocity = abs(self.linear_velocity)
        # self.angular_velocity = abs(self.angular_velocity)

        self.linear_velocity = (self.linear_velocity)
        self.angular_velocity = (self.angular_velocity)

        # Check if the time since the last message is greater than 500ms
        if self.last_received_time.msecsTo(QTime.currentTime()) > 500:
            self.linear_velocity = 0.0
            self.angular_velocity = 0.0
        
        # Assume max linear velocity is 4 m/s and max angular velocity is 2 rad/s for scaling
        max_linear_velocity = 2.0
        max_angular_velocity = 70
        
        self.linear_velocity_bar.setValue(int((self.linear_velocity / max_linear_velocity) * 100))
        self.angular_velocity_bar.setValue(int((self.angular_velocity / max_angular_velocity) * 100))

if __name__ == '__main__':
    global WORKSPACE_PATH
    app = QApplication(sys.argv)
    ex = RuntimeManager()
    ex.show()
    sys.exit(app.exec_())