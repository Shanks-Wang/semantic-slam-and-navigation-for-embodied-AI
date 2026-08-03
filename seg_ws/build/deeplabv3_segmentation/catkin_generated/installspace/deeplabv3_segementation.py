#!/usr/bin/env python3

import rospy
import numpy as np
import cv2
import open3d as o3d
import tf
from sensor_msgs.msg import Image, CameraInfo, PointCloud2
from nav_msgs.msg import OccupancyGrid
from tf.transformations import quaternion_matrix
from cv_bridge import CvBridge
import sensor_msgs.point_cloud2 as pc2

class GlobalSemanticPointCloud:
    def __init__(self):
        rospy.init_node('global_semantic_pointcloud_node', anonymous=True)

        self.seg_sub = rospy.Subscriber("/segmentation/output_color", Image, self.seg_callback)
        self.depth_sub = rospy.Subscriber("/camera/depth/image_raw", Image, self.depth_callback)
        self.cam_info_sub = rospy.Subscriber("/camera/camera_info", CameraInfo, self.camera_info_callback)

        self.tf_listener = tf.TransformListener()

        self.pc_pub = rospy.Publisher("/global_semantic_pointcloud", PointCloud2, queue_size=1)
        self.grid_pub = rospy.Publisher("/semantic_occupancy_grid", OccupancyGrid, queue_size=1)

        self.bridge = CvBridge()
        self.fx = self.fy = self.cx = self.cy = None
        self.seg_image = self.depth_image = None
        self.global_pcd = o3d.geometry.PointCloud()

    def camera_info_callback(self, msg):
        self.fx, self.fy = msg.K[0], msg.K[4]
        self.cx, self.cy = msg.K[2], msg.K[5]
        rospy.loginfo("Received Camera Info")

    def seg_callback(self, msg):
        self.seg_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")

    def depth_callback(self, msg):
        if self.fx is None:
            rospy.logwarn("Waiting for camera_info...")
            return

        self.depth_image = self.bridge.imgmsg_to_cv2(msg, "16UC1")
        if self.seg_image is None or self.seg_image.shape[:2] != self.depth_image.shape[:2]:
            self.seg_image = cv2.resize(self.seg_image, (self.depth_image.shape[1], self.depth_image.shape[0]), interpolation=cv2.INTER_NEAREST)
        
        self.update_global_pointcloud()
        self.create_semantic_grid_map()

    def update_global_pointcloud(self):
        h, w = self.depth_image.shape
        u, v = np.meshgrid(np.arange(w), np.arange(h))
        Z = self.depth_image / 1000.0
        valid_mask = (Z > 0) & (Z <= 5.0)

        X = (u[valid_mask] - self.cx) * Z[valid_mask] / self.fx
        Y = (v[valid_mask] - self.cy) * Z[valid_mask] / self.fy
        points = np.stack([X, Y, Z[valid_mask]], axis=-1)
        colors = self.seg_image[valid_mask] / 255.0

        try:
            (trans, rot) = self.tf_listener.lookupTransform('/odom', '/base_footprint', rospy.Time(0))
            transformation_matrix = quaternion_matrix(rot)
            transformation_matrix[:3, 3] = trans
        except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
            rospy.logwarn("Failed to get TF transform")
            return

        ones = np.ones((points.shape[0], 1))
        points_homogeneous = np.hstack((points, ones))
        transformed_points = points_homogeneous.dot(transformation_matrix.T)[:, :3]

        new_pcd = o3d.geometry.PointCloud()
        new_pcd.points = o3d.utility.Vector3dVector(transformed_points)
        new_pcd.colors = o3d.utility.Vector3dVector(colors)
        self.global_pcd += new_pcd
        self.global_pcd = self.global_pcd.voxel_down_sample(voxel_size=0.01)

        self.publish_global_pointcloud()

    def publish_global_pointcloud(self):
        header = rospy.Header()
        header.stamp = rospy.Time.now()
        header.frame_id = "map"

        points = np.asarray(self.global_pcd.points)
        colors = np.asarray(self.global_pcd.colors) * 255
        
        pointcloud = []
        for i in range(len(points)):
            x, y, z = points[i]
            r, g, b = colors[i].astype(int)
            rgb = (r << 16) | (g << 8) | b
            pointcloud.append([x, y, z, rgb])

        cloud_msg = pc2.create_cloud(header, [
            pc2.PointField('x', 0, pc2.PointField.FLOAT32, 1),
            pc2.PointField('y', 4, pc2.PointField.FLOAT32, 1),
            pc2.PointField('z', 8, pc2.PointField.FLOAT32, 1),
            pc2.PointField('rgb', 12, pc2.PointField.UINT32, 1)
        ], pointcloud)

        self.pc_pub.publish(cloud_msg)

    def create_semantic_grid_map(self, resolution=0.05, map_size=500):
        grid_map = np.zeros((map_size, map_size, 3), dtype=np.uint8)
        origin_x, origin_y = map_size // 2, map_size // 2

        points = np.asarray(self.global_pcd.points)
        colors = np.asarray(self.global_pcd.colors) * 255

        for i in range(len(points)):
            x, y, _ = points[i]
            r, g, b = colors[i]
            grid_x = int(origin_x + x / resolution)
            grid_y = int(origin_y - y / resolution)

            if 0 <= grid_x < map_size and 0 <= grid_y < map_size:
                grid_map[grid_y, grid_x] = (b, g, r)

        cv2.imwrite("semantic_map.png", grid_map)

        occupancy_msg = OccupancyGrid()
        occupancy_msg.header.stamp = rospy.Time.now()
        occupancy_msg.header.frame_id = "odom"
        occupancy_msg.info.resolution = resolution
        occupancy_msg.info.width = map_size
        occupancy_msg.info.height = map_size
        occupancy_msg.info.origin.position.x = -map_size // 2 * resolution
        occupancy_msg.info.origin.position.y = -map_size // 2 * resolution
        occupancy_msg.info.origin.orientation.w = 1.0

        gray_map = cv2.cvtColor(grid_map, cv2.COLOR_BGR2GRAY)
        occupancy_msg.data = [100 if pixel > 50 else 0 for pixel in gray_map.flatten()]

        self.grid_pub.publish(occupancy_msg)

if __name__ == "__main__":
    node = GlobalSemanticPointCloud()
    rospy.spin()