#!/usr/bin/env python3

import rospy
import cv2
import torch
import numpy as np
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError
from transformers import SegformerFeatureExtractor, SegformerForSemanticSegmentation

class SegFormerSegmentation:
    def __init__(self):
        rospy.init_node('segformer_segmentation_node', anonymous=True)

        # 加载 ADE20K 预训练的 SegFormer 模型
        self.feature_extractor = SegformerFeatureExtractor.from_pretrained("nvidia/segformer-b5-finetuned-ade-640-640")
        self.model = SegformerForSemanticSegmentation.from_pretrained("nvidia/segformer-b5-finetuned-ade-640-640")
        self.model.eval()

        # 颜色映射（基准颜色 + 类别索引偏移）
        self.base_color = np.array([0, 0, 255])  # 以蓝色为基准

        # OpenCV & ROS 图像桥接
        self.bridge = CvBridge()

        # 订阅摄像头图像
        self.image_sub = rospy.Subscriber("/camera/rgb/image_raw", Image, self.image_callback)

        # 发布分割结果
        self.segmentation_pub_gray = rospy.Publisher("/segmentation/output_gray", Image, queue_size=10)
        self.segmentation_pub_color = rospy.Publisher("/segmentation/output_color", Image, queue_size=10)
        
        rospy.spin()

    def image_callback(self, msg):
        try:
            # 读取 ROS 图像并转换为 PIL 格式
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            input_tensor = self.feature_extractor(images=cv_image, return_tensors="pt")

            # 运行语义分割（支持 GPU 加速）
            if torch.cuda.is_available():
                self.model.to("cuda")
                input_tensor = {k: v.to("cuda") for k, v in input_tensor.items()}

            with torch.no_grad():
                output = self.model(**input_tensor)
            output_predictions = output.logits.argmax(dim=1).cpu().numpy()[0]  # 语义类别 ID
            
            # 生成灰度图（类别 ID）
            segmentation_msg_gray = self.bridge.cv2_to_imgmsg(output_predictions.astype(np.uint8), encoding="mono8")
            
            segmentation_msg_gray.header = msg.header
            self.segmentation_pub_gray.publish(segmentation_msg_gray)

            # 生成彩色语义分割图
            segmentation_colored = self.generate_color_map(output_predictions)
            segmentation_colored = cv2.resize(segmentation_colored,(640,480))
            
            segmentation_msg_color = self.bridge.cv2_to_imgmsg(segmentation_colored, encoding="bgr8")
            segmentation_msg_color.header = msg.header
            self.segmentation_pub_color.publish(segmentation_msg_color)

        except CvBridgeError as e:
            rospy.logerr(f"CvBridge Error: {e}")

    def generate_color_map(self, segmentation):
        """
        生成基于类别索引的颜色映射
        """
        color_map = np.zeros((segmentation.shape[0], segmentation.shape[1], 3), dtype=np.uint8)

        for label in np.unique(segmentation):
            mask = segmentation == label
            r = (self.base_color[0] + label * 20) % 256
            g = (self.base_color[1] + label * 40) % 256
            b = (self.base_color[2] + label * 60) % 256
            color_map[mask] = [r, g, b]

        return color_map

if __name__ == "__main__":
    try:
        SegFormerSegmentation()
    except rospy.ROSInterruptException:
        pass
