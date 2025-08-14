#!/usr/bin/env python
#coding=utf-8
import pandas as pd
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D

csv_File_name1 = "/home/jkroly/Jkroly/Code/Truck/TrayDetect/src/tray_detect/lidar_camera_det/config/detect_results_novex_5hz.csv"
csv_File_name2 = "/home/jkroly/Jkroly/Code/Truck/TrayDetect/src/tray_detect/lidar_camera_det/config/detect_results_vex0.008_5hz.csv"
#csv_File_name3 = "/home/jkroly/Jkroly/Code/Truck/TrayDetect/src/tray_detect/lidar_camera_det/config/7.9data2/detect_results8.1.csv"
csv_File_name3 = "/home/jkroly/Jkroly/Code/Truck/TrayDetect/src/lidar_camera_det/config/detect_resultsfront.csv"
csv_File_name4 = "/home/jkroly/Jkroly/Code/Truck/TrayDetect/src/lidar_camera_det/config/detect_resultsmap.csv"
# 读取CSV文件
# df_novex = pd.read_csv(csv_File_name1)
# df_vex = pd.read_csv(csv_File_name2)
df_kalman = pd.read_csv(csv_File_name3)
df_confirm = pd.read_csv(csv_File_name4)



plt.figure(figsize=(10, 6))
plt.plot(df_kalman['lx'], label='front x',color= 'r')
plt.plot(df_confirm['lx'], label='map x',color= 'b')
plt.title('tray x')
plt.xlabel('time')
plt.ylabel('m')
plt.legend()
plt.grid(True)
plt.show()

plt.figure(figsize=(10, 6))
plt.plot(df_kalman['ly'], label='front y',color= 'r')
plt.plot(df_confirm['ly'], label='map x',color= 'b')
plt.title('tray y')
plt.xlabel('time')
plt.ylabel('m')
plt.legend()
plt.grid(True)
plt.show()

# plt.figure(figsize=(10, 6))
# plt.plot(df_kalman['lz'], label='front z',color= 'r')
# plt.plot(df_confirm['lz'], label='map z',color= 'b')
# plt.title('tray z')
# plt.xlabel('time')
# plt.ylabel('m')
# plt.legend()
# plt.grid(True)
# plt.show()

plt.figure(figsize=(10, 6))
plt.plot(df_kalman['distance'], label='front distance',color= 'r')
plt.plot(df_confirm['distance'], label='map distance',color= 'b')
plt.title('tray distance')
plt.xlabel('time')
plt.ylabel('m')
plt.legend()
plt.grid(True)
plt.show()

# plt.figure(figsize=(10, 6))
# plt.plot(df_kalman['pitch'], label='pitch',color= 'r')
# plt.title('tray pitch')
# plt.xlabel('time')
# plt.ylabel('degree')
# plt.legend()
# plt.grid(True)
# plt.show()

# plt.figure(figsize=(10, 6))
# plt.plot(df_kalman['roll'], label='roll',color= 'r')
# plt.title('tray roll')
# plt.xlabel('time')
# plt.ylabel('degree')
# plt.legend()
# plt.grid(True)
# plt.show()

# plt.figure(figsize=(10, 6))
# plt.plot(df_kalman['yaw'], label='yaw',color= 'r')
# plt.title('tray yaw')
# plt.xlabel('time')
# plt.ylabel('degree')
# plt.legend()
# plt.grid(True)
# plt.show()
#####################################################################
# plt.figure(figsize=(10, 6))
# plt.plot(df_kalman['最小x'], label='min x',color= 'r')
# plt.plot(df_kalman['中心x'], label='centroid x',color= 'b')
# plt.plot(df_kalman['最大x'], label='max x',color= 'g')
# plt.title('tray point')
# plt.xlabel('time')
# plt.ylabel('m')
# plt.legend()
# plt.grid(True)
# plt.show()

# plt.figure(figsize=(10, 6))
# plt.plot(df_kalman['最小y'], label='min y',color= 'r')
# plt.plot(df_kalman['中心y'], label='centroid y',color= 'b')
# plt.plot(df_kalman['最大y'], label='max y',color= 'g')
# plt.title('tray point')
# plt.xlabel('time')
# plt.ylabel('m')
# plt.legend()
# plt.grid(True)
# plt.show()

# plt.figure(figsize=(10, 6))
# plt.plot(df_kalman['最小z'], label='min z',color= 'r')
# plt.plot(df_kalman['中心z'], label='centroid z',color= 'b')
# plt.plot(df_kalman['最大z'], label='max z',color= 'g')
# plt.title('tray point')
# plt.xlabel('time')
# plt.ylabel('m')
# plt.legend()
# plt.grid(True)
# plt.show()

#####################################################################



# plt.figure(figsize=(10, 6))
# plt.plot(df_kalman['中心角度'], label='centorid',color= 'r')
# plt.title('tray degree')
# plt.xlabel('time')
# plt.ylabel('degree')
# plt.legend()
# plt.grid(True)
# plt.show()

# plt.figure(figsize=(10, 6))
# plt.plot(df_kalman['中心距离'], label='centorid',color= 'r')
# plt.title('tray distance')
# plt.xlabel('time')
# plt.ylabel('m')
# plt.legend()
# plt.grid(True)
# plt.show()

# plt.figure(figsize=(10, 6))
# plt.plot(df_kalman['中心高度'], label='centorid',color= 'r')
# plt.title('tray height')
# plt.xlabel('time')
# plt.ylabel('m')
# plt.legend()
# plt.grid(True)
# plt.show()

#csvFile << "质心角度,质心距离,法线角度,法线距离,新法线角度,新法线距离\n";

# plt.figure(figsize=(10, 6))
# plt.plot(df_kalman['质心角度'], label='pcl',color= 'r')
# #plt.plot(df_kalman['cv角度'], label='cv',color= 'b')
# #plt.plot(df_kalman['卡尔曼角度'], label='norm',color= 'g')
# plt.title('tray degree')
# plt.xlabel('time')
# plt.ylabel('degree')
# plt.legend()
# plt.grid(True)
# plt.show()

# plt.figure(figsize=(10, 6))
# plt.plot(df_kalman['质心距离'], label='pcl',color= 'r')
# #plt.plot(df_kalman['cv距离'], label='cv ',color= 'b')
# #plt.plot(df_kalman['卡尔曼距离'], label='norm',color= 'g')
# plt.title('tray distance')
# plt.xlabel('time')
# plt.ylabel('m')
# plt.legend()
# plt.grid(True)
# plt.show()

# plt.figure(figsize=(10, 6))
# plt.plot(df_kalman['质心高度'], label='centorid',color= 'r')
# #plt.plot(df_kalman['cv高度'], label='cv centorid',color= 'b')
# #plt.plot(df_kalman['卡尔曼距离'], label='norm',color= 'g')
# plt.title('tray height')
# plt.xlabel('time')
# plt.ylabel('m')
# plt.legend()
# plt.grid(True)
# plt.show()

# plt.figure(figsize=(10, 6))
# plt.plot(df_novex['质心角度'], label='centroid',color= 'r')
# plt.plot(df_vex['质心角度'], label='centroid vex',color= 'b')
# plt.title('tray degree')
# plt.xlabel('time')
# plt.ylabel('degree')
# plt.legend()
# plt.grid(True)
# plt.show()

# plt.figure(figsize=(10, 6))
# plt.plot(df_novex['质心距离'], label='centroid',color= 'r')
# plt.plot(df_vex['质心距离'], label='centroid vex',color= 'b')
# plt.title('tray distance')
# plt.xlabel('time')
# plt.ylabel('m')
# plt.legend()
# plt.grid(True)
# plt.show()

# plt.figure(figsize=(10, 6))
# plt.plot(df_novex['法线角度'], label='norm',color= 'r')
# plt.plot(df_vex['法线角度'], label='norm vex',color= 'b')
# plt.title('tray degree')
# plt.xlabel('time')
# plt.ylabel('degree')
# plt.legend()
# plt.grid(True)
# plt.show()


# plt.figure(figsize=(10, 6))
# plt.plot(df_novex['法线距离'], label='norm',color= 'r')
# plt.plot(df_vex['法线距离'], label='norm vex',color= 'b')
# plt.title('tray distance')
# plt.xlabel('time')
# plt.ylabel('m')
# plt.legend()
# plt.grid(True)
# plt.show()


# plt.figure(figsize=(10, 6))
# plt.plot(df_novex['新法线距离'], label='new norm',color= 'r')
# plt.plot(df_vex['新法线距离'], label='new norm vex',color= 'b')
# plt.title('tray distance')
# plt.xlabel('time')
# plt.ylabel('m')
# plt.legend()
# plt.grid(True)
# plt.show()

# plt.figure(figsize=(10, 6))
# plt.plot(df_novex['新法线角度'], label='new norm',color= 'r')
# plt.plot(df_novex['新法线角度'], label='new norm vex',color= 'b')
# plt.title('tray degree')
# plt.xlabel('time')
# plt.ylabel('degree')
# plt.legend()
# plt.grid(True)
# plt.show()

# plt.figure(figsize=(10, 6))
# plt.plot(df_novex['法线角度'], label='norm',color= 'r')
# plt.plot(df_novex['新法线角度'], label='new norm',color= 'b')
# plt.title('tray degree')
# plt.xlabel('time')
# plt.ylabel('degree')
# plt.legend()
# plt.grid(True)
# plt.show()


# plt.figure(figsize=(10, 6))
# plt.plot(df_novex['法线距离'], label='norm',color= 'r')
# plt.plot(df_novex['新法线距离'], label='new norm',color= 'b')
# plt.title('tray distance')
# plt.xlabel('time')
# plt.ylabel('m')
# plt.legend()
# plt.grid(True)
# plt.show()



# # 数据可视化
# fig = plt.figure(figsize=(10, 8))
# ax = fig.add_subplot(111, projection='3d')

# # 绘制相机坐标系下的xyz
# ax.scatter(df['相机坐标系x'], df['相机坐标系y'], df['相机坐标系z'], c='r', marker='o', label='camera')

# # 绘制世界坐标系下的xyz
# ax.scatter(df['世界坐标系x'], df['世界坐标系y'], df['世界坐标系z'], c='b', marker='^', label='world')

# ax.set_xlabel('X轴')
# ax.set_ylabel('Y轴')
# ax.set_zlabel('Z轴')
# ax.set_title('相机坐标系和世界坐标系下的数据可视化')

# plt.legend()
# plt.show()


# # 绘制角度-距离曲线
# plt.figure(figsize=(10, 6))
# plt.plot(df['角度'], label='angle', color = 'r')
# plt.title('角度')
# plt.xlabel('degree')
# plt.ylabel('degree')
# plt.legend()
# plt.grid(True)
# plt.show()

# plt.figure(figsize=(10, 6))
# plt.plot(df['距离'], label='distance', color = 'r')
# plt.title('distance')
# plt.xlabel('m')
# plt.ylabel('m')
# plt.legend()
# plt.grid(True)
# plt.show()

# # 绘制相机坐标系z和距离对比曲线图
# plt.figure(figsize=(10, 6))
# plt.plot(df['相机坐标系z'], label='cameara z',color= 'r')
# plt.plot(df['距离'], label='distance',color= 'b')
# plt.title('camera z with distance')
# plt.xlabel('m')
# plt.ylabel('m')
# plt.legend()
# plt.grid(True)
# plt.show()

# # 绘制相机坐标系y和世界坐标系z对比曲线图
# plt.figure(figsize=(10, 6))
# plt.plot(df['相机坐标系y'], label='camera y',color= 'r')
# plt.plot(df['世界坐标系z'], label='world z',color= 'b')
# plt.title('camera y-world z')
# plt.xlabel('m')
# plt.ylabel('m')
# plt.legend()
# plt.grid(True)
# plt.show()