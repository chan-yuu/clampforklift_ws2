#!/usr/bin/env python
# coding=utf-8

import rospy
import cv2
import os
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import time

def main():
    rospy.init_node('camera_publisher', anonymous=True)
    pub = rospy.Publisher('/camera/color/image_raw', Image, queue_size=10)
    rate = rospy.Rate(30)  # 30 Hz

    # 打开摄像头
    cap = cv2.VideoCapture(0)

    # 检查摄像头是否打开
    if not cap.isOpened():
        rospy.logerr("Error: Could not open video stream.")
        return

    bridge = CvBridge()

    while not rospy.is_shutdown():
        ret, frame = cap.read()

        if ret:

            # 转换为 ROS 图像消息
            image_msg = bridge.cv2_to_imgmsg(frame, encoding="bgr8")
            pub.publish(image_msg)

            rate.sleep()  # 控制频率为 30 Hz

        else:
            rospy.logerr("Error: Failed to capture frame.")
            break

    # 释放摄像头
    cap.release()

if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass

