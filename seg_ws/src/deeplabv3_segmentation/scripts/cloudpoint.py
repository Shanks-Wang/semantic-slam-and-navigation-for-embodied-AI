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
from collections import defaultdict

class GlobalSemanticPointCloud:
    def __init__(self):
        rospy.init_node('global_semantic_pointcloud_node', anonymous=True)

        self.seg_sub = rospy.Subscriber("/segmentation/output_gray", Image, self.seg_callback)
        self.depth_sub = rospy.Subscriber("/camera/depth/image_raw", Image, self.depth_callback)
        self.cam_info_sub = rospy.Subscriber("/camera/depth/camera_info", CameraInfo, self.camera_info_callback)

        self.tf_listener = tf.TransformListener()

        self.pc_pub = rospy.Publisher("/global_semantic_pointcloud", PointCloud2, queue_size=1)
        self.grid_pub = rospy.Publisher("/semantic_occupancy_grid", OccupancyGrid, queue_size=1)

        self.bridge = CvBridge()
        self.fx = self.fy = self.cx = self.cy = None
        self.seg_image = self.depth_image = None
        self.global_pcd = o3d.geometry.PointCloud()
        self.semantic_map = defaultdict(lambda: np.zeros(151, dtype=int))  # ADE20K has 150 classes + background
        print("Semantic PointCloud Node Started")

    def camera_info_callback(self, msg):
        self.fx, self.fy = msg.K[0], msg.K[4]
        self.cx, self.cy = msg.K[2], msg.K[5]
        rospy.loginfo("Received Camera Info")

    def seg_callback(self, msg):
        self.seg_image = self.bridge.imgmsg_to_cv2(msg, "mono8")

    def depth_callback(self, msg):
        if self.fx is None or self.seg_image is None:
            rospy.logwarn("Waiting for camera_info or segmentation image...")
            return

        self.depth_image = self.bridge.imgmsg_to_cv2(msg, "32FC1")
        if self.seg_image.shape[:2] != self.depth_image.shape[:2]:
            self.seg_image = cv2.resize(self.seg_image, (640, 480), interpolation=cv2.INTER_NEAREST)

        self.update_global_pointcloud(msg.header.stamp)
        self.create_semantic_grid_map()

    def update_global_pointcloud(self, timestamp):
        h, w = 480, 640
        u, v = np.meshgrid(np.arange(w), np.arange(h), indexing='xy')

        Z = self.depth_image
        valid_mask = (Z >= 0.4) & (Z <= 8.0)

        X = (u - self.cx) * Z / self.fx
        Y = (v - self.cy) * Z / self.fy
        Z = Z[valid_mask]

        X, Y = X[valid_mask], Y[valid_mask]
        points = np.vstack((X, Y, Z)).T
        class_ids = self.seg_image[valid_mask]

        try:
            self.tf_listener.waitForTransform('/odom', '/support_depth', timestamp, rospy.Duration(0.1))
            (trans, rot) = self.tf_listener.lookupTransform('/odom', '/support_depth', timestamp)
            transformation_matrix = quaternion_matrix(rot)
            transformation_matrix[:3, 3] = trans
        except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
            rospy.logwarn("Failed to get TF transform at time %s", str(timestamp.to_sec()))
            return

        ones = np.ones((points.shape[0], 1))
        points_homogeneous = np.hstack((points, ones))
        transformed_points = (transformation_matrix @ points_homogeneous.T).T[:, :3]

        final_points = []
        final_colors = []

        for i in range(len(transformed_points)):
            key = tuple(np.round(transformed_points[i], decimals=2))  # 1cm precision hash
            ####
            class_id = class_ids[i]
            # if class_id == 0:
            #     continue  # 不计入背景类的投票
            # self.semantic_map[key][class_id] += 1
            self.semantic_map[key][class_id] += 1

            # 后处理时，降低 class_id=0 的票数权重
            adjusted_votes = self.semantic_map[key].copy()
            adjusted_votes[0] = int(adjusted_votes[0] * 0.25)  # 降低背景类影响

            majority_class = np.argmax(adjusted_votes)

            # self.semantic_map[key][class_ids[i]] += 1
            # majority_class = np.argmax(self.semantic_map[key])
            color = self.get_color_from_class_id(majority_class)
            final_points.append(transformed_points[i])
            final_colors.append(color / 255.0)

        new_pcd = o3d.geometry.PointCloud()
        new_pcd.points = o3d.utility.Vector3dVector(np.array(final_points))
        new_pcd.colors = o3d.utility.Vector3dVector(np.array(final_colors))
        self.global_pcd += new_pcd
        self.global_pcd = self.global_pcd.voxel_down_sample(voxel_size=0.1)

        self.publish_global_pointcloud()

    def get_color_from_class_id(self, class_id):
        r = (0 + class_id * 20) % 256
        g = (0 + class_id * 40) % 256
        b = (255 + class_id * 60) % 256
        return np.array([r, g, b])

    def publish_global_pointcloud(self):
        header = rospy.Header()
        header.stamp = rospy.Time.now()
        header.frame_id = "odom"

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
