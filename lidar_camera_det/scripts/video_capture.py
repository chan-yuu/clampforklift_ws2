#!/usr/bin/env python
#coding=utf-8
import cv2
import time
import os

# 创建保存帧的目录
save_dir = "/home/nvidia/sencloud/frames"
if not os.path.exists(save_dir):
    os.makedirs(save_dir)

# 打开摄像头
cap = cv2.VideoCapture(0)

# 获取帧率和帧大小
fps = cap.get(cv2.CAP_PROP_FPS)
width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
size = (width, height)

num = 0

# 检查摄像头是否打开
if not cap.isOpened():
    print("Error: Could not open video stream.")
    sys.exit()

# 循环抓取帧，每2秒抓取一帧并保存
while True:
    ret, frame = cap.read()

    if ret:
        # 显示当前帧
        cv2.imshow("video", frame)

        # 生成文件名并保存帧
        frame_name = os.path.join(save_dir, f"frame_{num}.png")
        cv2.imwrite(frame_name, frame)
        print(f"Saved: {frame_name}")

        num += 1
	 # 每隔2秒保存一帧
        time.sleep(2)  # 等待2秒
        # 检查按键是否为 'q'，按下 'q' 键退出
        if cv2.waitKey(1) & 0xFF == ord('q'):
            print("Exit!")
            break
    else:
        print("Error: Failed to capture frame.")
        break

# 释放摄像头并关闭窗口
cap.release()
cv2.destroyAllWindows()

