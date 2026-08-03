#!/usr/bin/env python3

import rospy
from geometry_msgs.msg import PoseStamped

class SemanticGoalRelay:
    def __init__(self):
        rospy.init_node("semantic_goal_relay")

        self.input_topic = rospy.get_param("~input_topic", "/semantic_goal_pose")
        self.output_topic = rospy.get_param("~output_topic", "/move_base_simple/goal")

        self.goal_pub = rospy.Publisher(self.output_topic, PoseStamped, queue_size=1)
        rospy.Subscriber(self.input_topic, PoseStamped, self.relay_callback)

        rospy.loginfo("SemanticGoalRelay initialized. Relaying from %s to %s", self.input_topic, self.output_topic)

    def relay_callback(self, msg):
        rospy.loginfo("Relaying goal: x=%.2f y=%.2f", msg.pose.position.x, msg.pose.position.y)
        self.goal_pub.publish(msg)

if __name__ == '__main__':
    try:
        SemanticGoalRelay()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass