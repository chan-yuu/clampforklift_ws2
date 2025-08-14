#!/usr/bin/env python
import cv2
import numpy as np
import yaml
import os

script_dir = os.path.dirname(os.path.realpath(__file__))

# # 构建配置文件的完整路径
# yaml_file_path = os.path.join(script_dir, '..', 'config', 'ost.yaml')

# with open(yaml_file_path, 'r') as file:
#     data = yaml.safe_load(file)

# # 从YAML数据中获取相机内参
# mtx = data['camera_matrix']['data']
# dist = data['distortion_coefficients']['data']
mtx = [[639.80304,0,296.0822],[0,637.82842,257.3032],[0,0,1]]
dist = [[0.090133, -0.296821, 0.020656, -0.020672, 0.000000]]
mtx = np.array(mtx)
dist = np.array(dist)


print("Camera Matrix:")
print(mtx)
print(type(mtx))
print(mtx.shape)
print("\nDistortion Coefficients:")
print(dist)
print(type(dist))
print(dist.shape)

def draw(img, corners, imgpts):
    #corner = tuple(corners[0].ravel())
    corner = tuple(map(int, corners[0].squeeze()))
    imgpt0 = tuple(map(int, imgpts[0].ravel()))
    imgpt1 = tuple(map(int, imgpts[1].ravel()))
    imgpt2 = tuple(map(int, imgpts[2].ravel()))
    img = cv2.line(img, corner, imgpt0, (255,0,0), 5)
    img = cv2.line(img, corner, imgpt1, (0,255,0), 5)
    img = cv2.line(img, corner, imgpt2, (0,0,255), 5)
    return img
 
# #标定图像保存路径
# photo_path = os.path.join(script_dir, '..', 'config', '1.png')
# #标定图像
# def calibration_photo(photo_path):
#     #设置要标定的角点个数
#     x_nums = 8                                                          #x方向上的角点个数
#     y_nums = 9
#     #设置(生成)标定图在世界坐标中的坐标
#     world_point = np.zeros((x_nums * y_nums,3),np.float32)            #生成x_nums*y_nums个坐标，每个坐标包含x,y,z三个元素
#     world_point[:,:2] = np.mgrid[:x_nums,:y_nums].T.reshape(-1, 2)    #mgrid[]生成包含两个二维矩阵的矩阵，每个矩阵都有x_nums列,y_nums行
#                                                                         #.T矩阵的转置
#                                                                         #reshape()重新规划矩阵，但不改变矩阵元素
#     #设置世界坐标的坐标
#     axis = np.float32([[3,0,0], [0,3,0], [0,0,-3]]).reshape(-1,3)
#     #设置角点查找限制
#     criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER,30,0.001)
 
#     image = cv2.imread(photo_path)
 
#     gray = cv2.cvtColor(image,cv2.COLOR_RGB2GRAY)

#     #查找角点
#     ok,corners = cv2.findChessboardCorners(gray,(x_nums,y_nums),)
#     #print(ok)
#     if ok:
#         #获取更精确的角点位置
#         exact_corners = cv2.cornerSubPix(gray,corners,(11,11),(-1,-1),criteria)
 
#         #获取外参
#         _,rvec, tvec, inliers = cv2.solvePnPRansac(world_point, exact_corners, mtx, dist)
#         print(rvec)
#         print(tvec)
 
#         imgpts, jac = cv2.projectPoints(axis, rvec, tvec, mtx, dist)
    
#         #可视化角点
#         img = draw(image, corners, imgpts)
#         cv2.imshow('img', img)
 
 
 
# if __name__ == '__main__':
#     calibration_photo(photo_path)
#     cv2.waitKey()
#     cv2.destroyAllWindows()


# 标定图像文件夹路径
images_folder = os.path.join(script_dir, '..', 'config', 'images')

# 读取所有图片
image_files = [f for f in os.listdir(images_folder) if f.endswith(('.jpg', '.png'))]

# 初始化变量用于存储累加的旋转向量和平移向量
total_rvec = np.zeros((3, 1))
total_tvec = np.zeros((3, 1))

# 遍历所有图片
for image_file in image_files:
    photo_path = os.path.join(images_folder, image_file)
    
    # 设置要标定的角点个数
    x_nums = 8
    y_nums = 9

    # 设置(生成)标定图在世界坐标中的坐标
    world_point = np.zeros((x_nums * y_nums, 3), np.float32)
    world_point[:, :2] = np.mgrid[:x_nums, :y_nums].T.reshape(-1, 2)

    # 设置世界坐标的坐标
    axis = np.float32([[3, 0, 0], [0, 3, 0], [0, 0, -3]]).reshape(-1, 3)

    # 设置角点查找限制
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)

    image = cv2.imread(photo_path)
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

    # 查找角点
    ok, corners = cv2.findChessboardCorners(gray, (x_nums, y_nums),)

    if ok:
        # 获取更精确的角点位置
        exact_corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)

        # 获取外参
        _, rvec, tvec, inliers = cv2.solvePnPRansac(world_point, exact_corners, mtx, dist)

        # 累加旋转向量和平移向量
        total_rvec += rvec
        total_tvec += tvec

# 计算平均旋转向量和平移向量
average_rvec = total_rvec / len(image_files)
average_tvec = total_tvec / len(image_files)

print("Average Rotation Vector:")
print(average_rvec)
print("\nAverage Translation Vector:")
print(average_tvec)

average_rotation_matrix = cv2.Rodrigues(average_rvec)[0]
print("Average Rotation Matrix:")
print(average_rotation_matrix)
average_tvec_matrix = cv2.Rodrigues(average_tvec)[0]
print("Average Transform Matrix:")
print(average_tvec_matrix)

# # 可视化平均结果
# axis_pts, _ = cv2.projectPoints(axis, average_rvec, average_tvec, mtx, dist)
# image = draw(image, corners, axis_pts)
# cv2.imshow('Average Result', image)
# cv2.waitKey(0)
# cv2.destroyAllWindows()

camera_x_axis = np.array([1, 0, 0])  # 相机坐标系 x 轴
camera_y_axis = np.array([0, 1, 0])  # 相机坐标系 y 轴
camera_z_axis = np.array([0, 0, 1])  # 相机坐标系 z 轴

# 定义车辆坐标系的轴
vehicle_x_axis = np.array([1, 0, 0])  # 车辆坐标系 x 轴
vehicle_y_axis = np.array([0, -1, 0])  # 车辆坐标系 y 轴
vehicle_z_axis = np.array([0, 0, -1])  # 车辆坐标系 z 轴

# 构建旋转矩阵
rotation_matrix = np.column_stack((camera_x_axis, camera_y_axis, camera_z_axis)).dot(
    np.column_stack((vehicle_x_axis, vehicle_y_axis, vehicle_z_axis)).T
)

print("Rotation Matrix:")
print(rotation_matrix)
