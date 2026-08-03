#!/usr/bin/env python3

import rospy
import cv2
import numpy as np
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError
from ultralytics import YOLO

class YOLOv8Detection:
    def __init__(self):
        # 初始化 ROS 节点
        rospy.init_node('yolov8_detection_node', anonymous=True)

        # 加载 YOLOv8 模型
        self.model = YOLO("yolov8s.pt")  # 使用 YOLOv8n 模型（你可以替换为其他版本，如 yolov8s.pt）

        # 初始化 OpenCV 和 ROS 图像桥接
        self.bridge = CvBridge()

        # 订阅摄像头图像
        self.image_sub = rospy.Subscriber("/camera/image_raw", Image, self.image_callback)

        # 发布检测结果
        self.detection_pub = rospy.Publisher("/detection/output", Image, queue_size=10)

    def image_callback(self, msg):
        try:
            # 将 ROS 图像消息转换为 OpenCV 图像
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")

            # 使用 YOLOv8 进行推理
            results = self.model(cv_image)  # 推理

            # 可视化检测结果
            annotated_frame = results[0].plot()  # 绘制检测框和标签

            # 将检测结果转换为 ROS 图像消息
            detection_msg = self.bridge.cv2_to_imgmsg(annotated_frame, encoding="bgr8")
            detection_msg.header = msg.header

            # 发布检测结果
            self.detection_pub.publish(detection_msg)
            rospy.loginfo("Detection result published.")

            # 显示检测结果（可选）
            cv2.imshow("YOLOv8 Detection", annotated_frame)
            cv2.waitKey(1)

        except CvBridgeError as e:
            rospy.logerr(f"CvBridge Error: {e}")

if __name__ == "__main__":
    try:
        yolov8_detection = YOLOv8Detection()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass