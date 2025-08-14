'''
Author: CYUN && cyun@tju.enu.cn
Date: 2024-09-20 15:23:06
LastEditors: CYUN && cyun@tju.enu.cn
LastEditTime: 2024-09-20 15:26:59
FilePath: /undefined/home/nvidia/clamp_forklift_ws/camera.py
Description: 

Copyright (c) 2024 by Tianjin University, All Rights Reserved. 
'''
# coding:utf-8
import cv2
import sys
num = 0
cap = cv2.VideoCapture(0)

fps=cap.get(cv2.CAP_PROP_FPS) #获取帧率
width=int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)) #一定要转int 否则是浮点数
height=int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
size=(width,height) #大小

fourcc = cv2.VideoWriter_fourcc('m','p','4','v')

while True:
    ret,frame = cap.read()
    if ret == True:
        frame = cv2.flip(frame, 1)

        cv2.imshow("video", frame)
        k = cv2.waitKey(1)
        if k == ord('s'):
            out = cv2.VideoWriter("/home/cyun/xinjiang/sensor_test" + str(num) + ".mp4", fourcc, fps, size)
            num = num + 1
            print("Sucess%s!" % str(num))
        elif k == ord('q'):
            print("Exit!")
            break
cap.release()
out.release()
cv2.destroyAllWindows()
