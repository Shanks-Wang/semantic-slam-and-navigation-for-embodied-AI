#!/usr/bin/env python3

import rospy
import numpy as np
from collections import defaultdict
from sklearn.cluster import DBSCAN
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Header
from sensor_msgs.msg import PointCloud2
import sensor_msgs.point_cloud2 as pc2
import copy

class SemanticGoalNavigator:
    def __init__(self):
        rospy.init_node("semantic_goal_navigator")

        self.semantic_map = defaultdict(lambda: np.zeros(151, dtype=int))  # ADE20K 150类 + 背景
        self.frame_id = rospy.get_param("~frame_id", "odom")
        self.semantic_topic = rospy.get_param("~semantic_cloud_topic", "/global_semantic_pointcloud")
        self.output_goal_topic = rospy.get_param("~semantic_goal_output", "/semantic_goal_pose")

        # 从用户输入获取目标语义类别 ID
        self.target_class_id = int(input("Enter target semantic class ID (0~150): "))

        self.goal_pub = rospy.Publisher(self.output_goal_topic, PoseStamped, queue_size=1)
        rospy.Subscriber(self.semantic_topic, PointCloud2, self.semantic_cloud_callback)

        rospy.Timer(rospy.Duration(5.0), self.find_and_publish_goal)
        rospy.loginfo("SemanticGoalNavigator initialized with target class ID: %d", self.target_class_id)

    def semantic_cloud_callback(self, msg):
        temp_map = defaultdict(lambda: np.zeros(151, dtype=int))
        for p in pc2.read_points(msg, field_names=("x", "y", "z", "rgb"), skip_nans=True):
            x, y, z, rgb = p
            r = (int(rgb) >> 16) & 0xFF
            g = (int(rgb) >> 8) & 0xFF
            b = int(rgb) & 0xFF
            class_id = self.color_to_class_id(r, g, b)
            key = (round(x, 2), round(y, 2), round(z, 2))
            temp_map[key][class_id] += 1
        self.semantic_map = temp_map

    def color_to_class_id(self, r, g, b):
        # 与点云生成方法中 get_color_from_class_id 保持一致
        for cid in range(151):
            expected_r = (0 + cid * 20) % 256
            expected_g = (0 + cid * 40) % 256
            expected_b = (255 + cid * 60) % 256
            if abs(expected_r - r) < 10 and abs(expected_g - g) < 10 and abs(expected_b - b) < 10:
                return cid
        return 0  # 未识别颜色归为背景类

    def find_and_publish_goal(self, event):
        semantic_map_copy = copy.deepcopy(self.semantic_map)

        if not semantic_map_copy:
            rospy.logwarn("No semantic map available.")
            return

        points = [np.array(k) for k, v in semantic_map_copy.items() if np.argmax(v) == self.target_class_id]
        if not points:
            rospy.logwarn("No semantic points found for class_id %d", self.target_class_id)
            return

        # 聚类
        points_np = np.array(points)
        clustering = DBSCAN(eps=0.3, min_samples=10).fit(points_np)
        labels = clustering.labels_
        unique_labels = set(labels) - {-1}

        rospy.loginfo("Found %d candidate clusters.", len(unique_labels))
        if not unique_labels:
            return

        # 取最近目标（假设小车在 0,0）
        min_dist = float('inf')
        best_goal = None
        for label in unique_labels:
            cluster_points = points_np[labels == label]
            centroid = np.mean(cluster_points, axis=0)
            dist = np.linalg.norm(centroid[:2])
            nearby = self.find_navigable_nearby_point(centroid)
            if nearby is not None and dist < min_dist:
                min_dist = dist
                best_goal = nearby

        if best_goal is not None:
            self.publish_goal_pose(best_goal)
        else:
            rospy.logwarn("No navigable goal found near any target.")

    def find_navigable_nearby_point(self, center, radius=0.8, step=0.1):
        for r in np.arange(0.1, radius, step):
            for angle in np.linspace(0, 2*np.pi, 16):
                offset = np.array([r*np.cos(angle), r*np.sin(angle), 0])
                candidate = center + offset
                if self.is_navigable(candidate[0], candidate[1]):
                    return candidate
        return None

    def is_navigable(self, x, y):
        return True  # 默认通行

    def publish_goal_pose(self, pos):
        goal = PoseStamped()
        goal.header.frame_id = self.frame_id
        goal.header.stamp = rospy.Time.now()
        goal.pose.position.x = pos[0]
        goal.pose.position.y = pos[1]
        goal.pose.position.z = 0
        goal.pose.orientation.w = 1.0

        rospy.loginfo("Publishing goal pose: x=%.2f y=%.2f", pos[0], pos[1])
        self.goal_pub.publish(goal)

if __name__ == '__main__':
    try:
        nav = SemanticGoalNavigator()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass

# import rospy
# import numpy as np
# from collections import defaultdict
# from sklearn.cluster import DBSCAN
# from geometry_msgs.msg import PoseStamped
# from std_msgs.msg import Header
# from sensor_msgs.msg import PointCloud2
# import sensor_msgs.point_cloud2 as pc2
# import copy

# class SemanticGoalNavigator:
#     def __init__(self):
#         rospy.init_node("semantic_goal_navigator")

#         self.semantic_map = defaultdict(lambda: np.zeros(151, dtype=int))  # ADE20K 150类 + 背景
#         self.target_class_id = rospy.get_param("~target_class_id", 13)  # 默认追踪 person
#         self.frame_id = rospy.get_param("~frame_id", "odom")
#         self.semantic_topic = rospy.get_param("~semantic_cloud_topic", "/global_semantic_pointcloud")
#         self.output_goal_topic = rospy.get_param("~semantic_goal_output", "/semantic_goal_pose")

#         self.goal_pub = rospy.Publisher(self.output_goal_topic, PoseStamped, queue_size=1)
#         rospy.Subscriber(self.semantic_topic, PointCloud2, self.semantic_cloud_callback)

#         rospy.Timer(rospy.Duration(5.0), self.find_and_publish_goal)
#         rospy.loginfo("SemanticGoalNavigator initialized.")

#     def semantic_cloud_callback(self, msg):
#         temp_map = defaultdict(lambda: np.zeros(151, dtype=int))
#         for p in pc2.read_points(msg, field_names=("x", "y", "z", "rgb"), skip_nans=True):
#             x, y, z, rgb = p
#             r = (int(rgb) >> 16) & 0xFF
#             g = (int(rgb) >> 8) & 0xFF
#             b = int(rgb) & 0xFF
#             class_id = self.color_to_class_id(r, g, b)
#             key = (round(x, 2), round(y, 2), round(z, 2))
#             temp_map[key][class_id] += 1
#         self.semantic_map = temp_map

#     def color_to_class_id(self, r, g, b):
#         # 与点云生成方法中 get_color_from_class_id 保持一致
#         for cid in range(151):
#             expected_r = (0 + cid * 20) % 256
#             expected_g = (0 + cid * 40) % 256
#             expected_b = (255 + cid * 60) % 256
#             if abs(expected_r - r) < 10 and abs(expected_g - g) < 10 and abs(expected_b - b) < 10:
#                 return cid
#         return 0  # 未识别颜色归为背景类

#     def find_and_publish_goal(self, event):
#         semantic_map_copy = copy.deepcopy(self.semantic_map)

#         if not semantic_map_copy:
#             rospy.logwarn("No semantic map available.")
#             return

#         points = [np.array(k) for k, v in semantic_map_copy.items() if np.argmax(v) == self.target_class_id]
#         if not points:
#             rospy.logwarn("No semantic points found for class_id %d", self.target_class_id)
#             return

#         # 聚类
#         points_np = np.array(points)
#         clustering = DBSCAN(eps=0.3, min_samples=10).fit(points_np)
#         labels = clustering.labels_
#         unique_labels = set(labels) - {-1}

#         rospy.loginfo("Found %d candidate clusters.", len(unique_labels))
#         if not unique_labels:
#             return

#         # 取最近目标（假设小车在 0,0）
#         min_dist = float('inf')
#         best_goal = None
#         for label in unique_labels:
#             cluster_points = points_np[labels == label]
#             centroid = np.mean(cluster_points, axis=0)
#             dist = np.linalg.norm(centroid[:2])
#             nearby = self.find_navigable_nearby_point(centroid)
#             if nearby is not None and dist < min_dist:
#                 min_dist = dist
#                 best_goal = nearby

#         if best_goal is not None:
#             self.publish_goal_pose(best_goal)
#         else:
#             rospy.logwarn("No navigable goal found near any target.")

#     def find_navigable_nearby_point(self, center, radius=0.8, step=0.1):
#         for r in np.arange(0.1, radius, step):
#             for angle in np.linspace(0, 2*np.pi, 16):
#                 offset = np.array([r*np.cos(angle), r*np.sin(angle), 0])
#                 candidate = center + offset
#                 if self.is_navigable(candidate[0], candidate[1]):
#                     return candidate
#         return None

#     def is_navigable(self, x, y):
#         return True  # 默认通行

#     def publish_goal_pose(self, pos):
#         goal = PoseStamped()
#         goal.header.frame_id = self.frame_id
#         goal.header.stamp = rospy.Time.now()
#         goal.pose.position.x = pos[0]
#         goal.pose.position.y = pos[1]
#         goal.pose.position.z = 0
#         goal.pose.orientation.w = 1.0

#         rospy.loginfo("Publishing goal pose: x=%.2f y=%.2f", pos[0], pos[1])
#         self.goal_pub.publish(goal)

# if __name__ == '__main__':
#     try:
#         nav = SemanticGoalNavigator()
#         rospy.spin()
#     except rospy.ROSInterruptException:
#         pass
