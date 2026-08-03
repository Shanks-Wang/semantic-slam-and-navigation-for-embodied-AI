import rospy
import numpy as np
import open3d as o3d
import cv2
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge

class RGBDReconstruction:
    def __init__(self):
        rospy.init_node("rgbd_reconstruction", anonymous=True)
        self.bridge = CvBridge()

        # 订阅 RGB 和深度图
        self.rgb_sub = rospy.Subscriber("/camera/rgb/image_raw", Image, self.rgb_callback)
        self.depth_sub = rospy.Subscriber("/camera/depth/image_raw", Image, self.depth_callback)
        self.cam_info_sub = rospy.Subscriber("/camera/camera_info", CameraInfo, self.camera_info_callback)

        self.global_pcd = o3d.geometry.PointCloud()
        self.fx = self.fy = self.cx = self.cy = None
        self.rgb_image = self.depth_image = None

    def camera_info_callback(self, msg):
        self.fx, self.fy = msg.K[0], msg.K[4]
        self.cx, self.cy = msg.K[2], msg.K[5]
        rospy.loginfo("Received Camera Info")

    def rgb_callback(self, msg):
        
        self.rgb_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")

    def depth_callback(self, msg):
        if self.fx is None or self.rgb_image is None:
            rospy.logwarn("Waiting for camera_info and RGB image...")
            return

        self.depth_image = self.bridge.imgmsg_to_cv2(msg, "16UC1")

        # 确保 RGB 与深度对齐
        if self.rgb_image.shape[:2] != self.depth_image.shape[:2]:
            self.rgb_image = cv2.resize(self.rgb_image, (self.depth_image.shape[1], self.depth_image.shape[0]), interpolation=cv2.INTER_NEAREST)

        self.update_global_map()

    def update_global_map(self):
        """ 处理 RGB-D 图像，并合并到全局 3D 地图 """
        h, w = self.depth_image.shape
        u, v = np.meshgrid(np.arange(w), np.arange(h))
        Z = self.depth_image / 1000.0
        valid_mask = (Z > 0) & (Z <= 5.0)

        X = (u[valid_mask] - self.cx) * Z[valid_mask] / self.fx
        Y = (v[valid_mask] - self.cy) * Z[valid_mask] / self.fy
        points = np.stack([X, Y, Z[valid_mask]], axis=-1)

        colors = self.rgb_image[valid_mask] / 255.0

        # 构建 Open3D 点云
        new_pcd = o3d.geometry.PointCloud()
        new_pcd.points = o3d.utility.Vector3dVector(points)
        new_pcd.colors = o3d.utility.Vector3dVector(colors)

        # 进行全局点云合并
        self.global_pcd += new_pcd
        self.global_pcd = self.global_pcd.voxel_down_sample(voxel_size=0.01)

        rospy.loginfo("Updated global 3D map with new frame")

        # 保存点云
        o3d.io.write_point_cloud("global_map.ply", self.global_pcd)

    def save_pointcloud(self):
        """ 保存全局点云 """
        o3d.io.write_point_cloud("global_map.ply", self.global_pcd)
        rospy.loginfo("Saved global 3D map")

if __name__ == "__main__":
    node = RGBDReconstruction()
    rospy.spin()
