#!/usr/bin/env python3
'''
Author: CYUN && cyun@tju.enu.cn
Date: 2024-07-24 14:34:29
LastEditors: CYUN && cyun@tju.enu.cn
LastEditTime: 2025-01-13 21:39:48
FilePath: /undefined/home/nvidia/clamp_forklift_ws2/src/auto_start/ui/auto_mapping.py
Description: 自动建图功能按钮

Copyright (c) 2024 by Tianjin University, All Rights Reserved. 
'''
import sys
import os
import rospy
from PyQt5.QtWidgets import QApplication,QMessageBox, QWidget, QPushButton, QVBoxLayout, QLabel, QGridLayout, QHBoxLayout, QCheckBox
from PyQt5.QtCore import Qt
from PyQt5.QtGui import QIcon
import rospkg
import subprocess


# def run_command(command):
#     os.system(f'terminator -e  "{command}" &')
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

def start0(button):
    run_command(f"bash -c 'source {WORKSPACE_PATH}/devel/setup.bash;roslaunch v2n v2n.launch'")
    button.setStyleSheet('background-color: #5e35b1; color: white;')

def stop0(button):
    stop_command("v2n.launch")
    button.setStyleSheet('')

def start1(button):
    if (debug_mode):
        run_command(f"bash -c '{WORKSPACE_PATH}/src/auto_start/sh/auto_map/start_map_1.sh'")
        button.setStyleSheet('background-color: #5e35b1; color: white;')
    else:
        run_command(f"bash -c '{WORKSPACE_PATH}/src/auto_start/sh/auto_map/start_map_1_j.sh'")
        button.setStyleSheet('background-color: #5e35b1; color: white;')

def stop1(button):
    stop_command("start_rviz.launch")
    stop_command("gps.launch")
    stop_command("rosbag")
    button.setStyleSheet('')

def start2(button):
    if (debug_mode):
        run_command(f"bash -c '{WORKSPACE_PATH}/src/auto_start/sh/auto_map/start_map_2.sh'")
        button.setStyleSheet('background-color: #5e35b1; color: white;')
    else:
        run_command(f"bash -c '{WORKSPACE_PATH}/src/auto_start/sh/auto_map/start_map_2_j.sh'")
        button.setStyleSheet('background-color: #5e35b1; color: white;')
def stop2(button):
    stop_command("run.launch")
    stop_command("rosbag")
    button.setStyleSheet('')

def start3(button):
    if (debug_mode):
        run_command(f"bash -c '{WORKSPACE_PATH}/src/auto_start/sh/auto_map/start_map_3.sh'")
        button.setStyleSheet('background-color: #5e35b1; color: white;')
    else:
        run_command(f"bash -c '{WORKSPACE_PATH}/src/auto_start/sh/auto_map/start_map_3_j.sh'")
        button.setStyleSheet('background-color: #5e35b1; color: white;')

def stop3(button):
    stop_command("run_pgm.launch")
    button.setStyleSheet('')

def start4(button):
    if (debug_mode):
        run_command(f"bash -c '{WORKSPACE_PATH}/src/auto_start/sh/auto_map/start_map_4.sh'")
        button.setStyleSheet('background-color: #5e35b1; color: white;')
    else:
        run_command(f"bash -c '{WORKSPACE_PATH}/src/auto_start/sh/auto_map/start_map_4_j.sh'")
        button.setStyleSheet('background-color: #5e35b1; color: white;')

def stop4(button):
    stop_command("ndt_localizer_auto.launch")
    stop_command("start.launch")
    stop_command("gps.launch")
    stop_command("rviz")
    stop_command("sim.launch")
    # stop_command("lidar_start_2.launch")
    button.setStyleSheet('')

def start5(button):
    if (debug_mode):
        run_command(f"bash -c '{WORKSPACE_PATH}/src/auto_start/sh/auto_map/start_map_5.sh'")
        button.setStyleSheet('background-color: #5e35b1; color: white;')
    else:
        run_command(f"bash -c '{WORKSPACE_PATH}/src/auto_start/sh/auto_map/start_map_5_j.sh'")
        button.setStyleSheet('background-color: #5e35b1; color: white;')

def stop5(button):
    stop_command("rosbag")
    button.setStyleSheet('')

def start6(button):
    if (debug_mode):
        run_command(f"bash -c '{WORKSPACE_PATH}/src/auto_start/sh/auto_map/start_map_6.sh'")
        button.setStyleSheet('background-color: #5e35b1; color: white;')
    else:
        run_command(f"bash -c '{WORKSPACE_PATH}/src/auto_start/sh/auto_map/start_map_6_j.sh'")
        button.setStyleSheet('background-color: #5e35b1; color: white;')

def stop6(button):
    stop_command("lidar_gps_fusion.py")
    button.setStyleSheet('')


class RuntimeManager(QWidget):
    def __init__(self):
        super().__init__()
        # 读取传递的参数
        global WORKSPACE_PATH
        global debug_mode

        debug_mode = rospy.get_param('debug_mode', False)
        # # 使用rospkg获取当前功能包的路径 !!!
        rp = rospkg.RosPack()
        package_name = "auto_start"
        self.package_path = rp.get_path(package_name)

        self.workspace_path = os.path.dirname(os.path.dirname(self.package_path))
        WORKSPACE_PATH = self.workspace_path

        self.commands = [
            ("启动云端", start0, stop0, "启动雷达sdk并且进行rviz显示，然后绕着场地跑动，最好完成一个闭环"),
            ("建图1", start1, stop1, "启动雷达sdk并且进行rviz显示，然后绕着场地跑动，最好完成一个闭环"),
            ("建图2", start2, stop2, "启动lego_loam，然后播放ros包，保存3维建图结果"),
            ("建图3", start3, stop3, "启动pcd2pgm，将三维地图转为二维并保存到指定目录"),
            ("建图4", start4, stop4, "开启定位，并且rviz显示，请在建图起点附件进行，或者用rviz给出初始位姿"),
            ("建图5", start5, stop5, "记录map_pose和gps到指定文件夹中"),
            ("建图6", start6, stop6, "对记录的数据进行转换，生成yaml文件到指定文件夹中")
        ]

        self.active_button_style = 'background-color: #5e35b1; color: white; font-size: 12pt; padding: 10px; min-width: 80px; min-height: 20px;'

        self.initUI()
        rospy.init_node('auto_mapping', anonymous=True)

    def is_program_running(self, program_name):
        try:
            result = subprocess.check_output(f"ps -ef | grep {program_name} | grep -v grep | wc -l", shell=True)
            count = int(result.decode('utf-8').strip())
            return count > 0
        except subprocess.CalledProcessError:
            return False
        
    def start_button_clicked(self, button, start_command, command_title):
        node_name_to_check = None
        if "启动云端" in command_title:
            node_name_to_check = "mqtt.launch"
        elif "建图1" in command_title:
            node_name_to_check = "start_rviz.launch"
        elif "建图2" in command_title:
            node_name_to_check = "run_lego_loam.launch"
        elif "建图3" in command_title:
            node_name_to_check = "run_pgm.launch"
        elif "建图4" in command_title:
            node_name_to_check = "ndt_localizer_rviz.launch"
        # elif "建图5" in command_title:
        #     node_name_to_check = "run_hybrid_a_star.launch"
        # elif "建图6" in command_title:
        #     node_name_to_check = "vehicle_control.launch"

            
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
        self.setWindowTitle('Auto Mapping')
        self.setWindowIcon(QIcon(f'{WORKSPACE_PATH}/src/auto_start/png/y.png'))

        # Styling
        button_style = 'font-size: 12pt; padding: 10px; min-width: 60px; min-height: 20px;'
        # active_button_style = 'background-color: #5e35b1; color: white; font-size: 12pt; padding: 10px; min-width: 80px; min-height: 20px;'

        # Layouts
        main_layout = QVBoxLayout()
        self.grid_layout = QGridLayout()

        # 添加调试模式复选框
        self.debug_checkbox = QCheckBox("Debug Mode")
        self.debug_checkbox.stateChanged.connect(self.update_debug_mode)
        main_layout.addWidget(self.debug_checkbox)


        total_commands = len(self.commands)
        left_count = (total_commands + 1) // 2
        right_count = total_commands // 2

        # Fill left column
        for index in range(left_count):
            title, start_command, stop_command, description = self.commands[index]
            label = QLabel(title)
            label.setAlignment(Qt.AlignCenter)
            label.setStyleSheet('font-size: 14pt;')

            start_button = QPushButton('Start')
            start_button.setStyleSheet(button_style)
            start_button.setFixedSize(150, 60)
            # start_button.clicked.connect(lambda _, b=start_button, cmd=start_command: cmd(b))
            start_button.clicked.connect(lambda _, b = start_button, cmd = start_command, title = title: self.start_button_clicked(b, cmd, title))
            start_button.setToolTip(description)  # 设置鼠标悬停提示信息，显示功能描述

            stop_button = QPushButton('Stop')
            stop_button.setStyleSheet(button_style)
            stop_button.setFixedSize(150, 60)
            stop_button.clicked.connect(lambda _, b=start_button, cmd=stop_command: cmd(b))

            self.grid_layout.addWidget(label, index, 0)
            self.grid_layout.addWidget(start_button, index, 1)
            self.grid_layout.addWidget(stop_button, index, 2)

        # Fill right column
        for index in range(right_count):
            title, start_command, stop_command, description = self.commands[left_count + index]
            label = QLabel(title)
            label.setAlignment(Qt.AlignCenter)
            label.setStyleSheet('font-size: 14pt;')

            start_button = QPushButton('Start')
            start_button.setStyleSheet(button_style)
            start_button.setFixedSize(150, 60)
            # start_button.clicked.connect(lambda _, b=start_button, cmd=start_command: cmd(b))
            start_button.clicked.connect(lambda _, b = start_button, cmd = start_command, title = title: self.start_button_clicked(b, cmd, title))
            start_button.setToolTip(description)  # 设置鼠标悬停提示信息，显示功能描述

            stop_button = QPushButton('Stop')
            stop_button.setStyleSheet(button_style)
            stop_button.setFixedSize(150, 60)
            stop_button.clicked.connect(lambda _, b=start_button, cmd=stop_command: cmd(b))

            self.grid_layout.addWidget(label, index, 3)
            self.grid_layout.addWidget(start_button, index, 4)
            self.grid_layout.addWidget(stop_button, index, 5)

        start_button_style = 'background-color: #08f311; color: black; font-size: 12pt; padding: 10px; min-width: 80px; min-height: 20px;'
        restart_button_style = 'background-color: #0074D9; color: black; font-size: 12pt; padding: 10px; min-width: 80px; min-height: 20px;'
        # 添加编译功能：
        catkin_button_style = 'background-color: #0074D9; color: black; font-size: 12pt; padding: 10px; min-width: 80px; min-height: 20px;'
        shutdown_button_style = 'background-color: #C40000; color: black; font-size: 12pt; padding: 10px; min-width: 80px; min-height: 20px;'
        horizontal_layout = QHBoxLayout()
        buttons = [
            ("Catkin-Make", catkin_button_style, self.catkin_make),
            ("关闭", shutdown_button_style, self.shutdown)
        ]

        for title, style, command in buttons:
            button = QPushButton(title)
            button.setStyleSheet(style)
            button.setFixedSize(150, 60)
            button.clicked.connect(command)

            horizontal_layout.addWidget(button)

        main_layout.addLayout(horizontal_layout)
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
        run_command_restart(f"bash -c '{WORKSPACE_PATH}/src/auto_start/sh/auto_map/start_all.sh'")

    def restart_all(self):
        run_command(f"bash -c 'source {WORKSPACE_PATH}/devel/setup.bash;rosrun smach_fork cli.py'")

    def catkin_make(self):
        # 进入工作空间编译
        run_command(f"bash -c 'source {WORKSPACE_PATH}/devel/setup.bash;cd {WORKSPACE_PATH};catkin_make;exec bash;'")

    def shutdown(self):
        # 关机
        stop_command("ui.launch")
        stop_command("auto_mapping.py")
        QApplication.quit()


if __name__ == '__main__':
    global WORKSPACE_PATH
    app = QApplication(sys.argv)
    ex = RuntimeManager()
    ex.show()
    sys.exit(app.exec_())