#!/usr/bin/env python3
import rospy
import numpy as np
import cv2
from sensor_msgs.msg import Image, CameraInfo
from nav_msgs.msg import OccupancyGrid
from cv_bridge import CvBridge

class SemanticGridMap:
    def __init__(self):
        rospy.init_node('semantic_grid_map_node', anonymous=True)

        # 订阅灰度分割图像、深度图像、相机参数
        self.seg_sub = rospy.Subscriber("/segmentation/output_gray", Image, self.seg_callback)  # 订阅灰度分割图
        self.depth_sub = rospy.Subscriber("/camera/depth/image_raw", Image, self.depth_callback)
        self.cam_info_sub = rospy.Subscriber("/camera/camera_info", CameraInfo, self.camera_info_callback)

        # 发布 OccupancyGrid（路径规划用） & Image（可视化用）
        self.grid_pub = rospy.Publisher("/semantic_grid_map", OccupancyGrid, queue_size=1)
        self.image_pub = rospy.Publisher("/semantic_grid_image", Image, queue_size=1)  # 发布彩色栅格地图

        self.bridge = CvBridge()
        self.seg_image = None
        self.depth_image = None

        # 相机内参
        self.fx = self.fy = self.cx = self.cy = None

        # 栅格地图参数
        self.map_resolution = 0.05  # 5cm/格
        self.map_size = (200, 200)  # 10m x 10m

    def camera_info_callback(self, msg):
        """ 获取相机内参 """
        self.fx = msg.K[0]
        self.fy = msg.K[4]
        self.cx = msg.K[2]
        self.cy = msg.K[5]
        rospy.loginfo(f"Received Camera Info: fx={self.fx}, fy={self.fy}, cx={self.cx}, cy={self.cy}")

    def seg_callback(self, msg):
        """ 处理灰度分割图像 """
        self.seg_image = self.bridge.imgmsg_to_cv2(msg, "8UC1")  # 8位灰度图
    
    def depth_callback(self, msg):
        """ 处理深度图像，并生成语义栅格地图 """
        if self.fx is None:
            rospy.logwarn("Waiting for camera_info...")
            return

        self.depth_image = self.bridge.imgmsg_to_cv2(msg, "16UC1")  # 深度图（16位）
        
        # ** 确保分割图和深度图分辨率一致 **
        if self.seg_image is None:
            return
        if self.seg_image.shape[:2] != self.depth_image.shape[:2]:
            rospy.logwarn("Resizing segmentation map to match depth map")
            self.seg_image = cv2.resize(self.seg_image, (self.depth_image.shape[1], self.depth_image.shape[0]), interpolation=cv2.INTER_NEAREST)

        # ** 生成语义栅格地图（用于路径规划）**
        semantic_grid = self.generate_semantic_grid()

        # ** 生成彩色可视化地图（用于 RViz）**
        color_map = self.generate_color_map(semantic_grid)

        # ** 发布 ROS OccupancyGrid 消息 **
        grid_msg = self.create_occupancy_grid_msg(semantic_grid)
        self.grid_pub.publish(grid_msg)

        # ** 发布 ROS 彩色 Image 消息 **
        img_msg = self.bridge.cv2_to_imgmsg(color_map, encoding="bgr8")
        self.image_pub.publish(img_msg)

    def generate_semantic_grid(self):
        """ 生成语义栅格地图 """
        h, w = self.depth_image.shape
        grid_map = np.full(self.map_size, -1, dtype=np.int8)  # 初始化为 -1（未知区域）

        # ** 遍历深度图 **
        for v in range(h):
            for u in range(w):
                Z = self.depth_image[v, u] / 1000.0  # 深度转换为米
                if Z <= 0 or Z > 10.0:  # 过滤无效深度
                    continue

                X = (u - self.cx) * Z / self.fx
                Y = (v - self.cy) * Z / self.fy

                # ** 转换到栅格地图坐标 **
                grid_x = int((X + 5) / self.map_resolution)  # 5m 为中心
                grid_y = int((Y + 5) / self.map_resolution)

                if 0 <= grid_x < self.map_size[0] and 0 <= grid_y < self.map_size[1]:
                    # 获取灰度值（0-255）
                    gray_value = self.seg_image[v, u]
                    semantic_label = self.get_semantic_label(gray_value)

                    # 填充语义栅格地图
                    grid_map[grid_y, grid_x] = semantic_label

        return grid_map

    def get_semantic_label(self, gray_value):
        """ 解析灰度值，将其映射到不同的语义类别 """
        if gray_value < 50:  # 黑色（未知区域）
            return -1
        elif 50 <= gray_value < 100:  # 可行区域
            return 0
        elif 100 <= gray_value < 150:  # 低障碍物
            return 50
        elif 150 <= gray_value < 200:  # 高障碍物
            return 100
        else:  # 目标点
            return 75

    def generate_color_map(self, grid_map):
        """ 生成彩色可视化的语义栅格地图 """
        color_map = np.zeros((self.map_size[1], self.map_size[0], 3), dtype=np.uint8)

        for y in range(self.map_size[1]):
            for x in range(self.map_size[0]):
                value = grid_map[y, x]
                if value == -1:  # 未知
                    color_map[y, x] = [0, 0, 0]  # 黑色
                elif value == 0:  # 可通行区域
                    color_map[y, x] = [255, 255, 255]  # 白色
                elif value == 50:  # 低障碍物
                    color_map[y, x] = [255, 165, 0]  # 橙色
                elif value == 100:  # 高障碍物
                    color_map[y, x] = [255, 0, 0]  # 红色
                elif value == 75:  # 目标点
                    color_map[y, x] = [0, 255, 0]  # 绿色

        return color_map

if __name__ == "__main__":
    node = SemanticGridMap()
    rospy.spin()
