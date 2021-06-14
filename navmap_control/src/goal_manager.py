#! /usr/bin/env python

# This script was written for Python3
#
# Copyright 2021 The Johns Hopkins University
#   Applied Physics Laboratory.  All rights reserved.
#



# ROS imports
import rospy
from std_msgs.msg import Int32
from geometry_msgs.msg import PoseStamped

# Capra imports
from ugv_msgs.msg import Goal
from ugv_msgs.msg import Goals


################################################################################
# 1) Subscribes to landmark id & pose message
# 2) Retrieves landmark from rtabmap
# 3) Converts landmark or pose to goal message
# 4) Sends goal to capra
################################################################################
class GoalManager:


    # Initializer
    def __init__(self):

        # Init Node
        rospy.init_node('goal_manager', anonymous=True)

        # Parameters
        self.platform_name = rospy.get_param('~platform_name', "biped")
        landmark_id_topic = rospy.get_param('~landmark_id_topic', "landmark_id_topic")
        pose_topic = rospy.get_param('~pose_topic', "pose_topic")

        # Subscribers
        rospy.Subscriber(landmark_id_topic, Int32, self.landmark_id_callback)
        rospy.Subscriber(pose_topic, PoseStamped, self.pose_callback)

        # Publishers
        self.goals_publisher = rospy.Publisher("/goal_manager/goals", Goals, queue_size=1)

        # Other variables
        self.cnt = 0

        # spin
        rospy.spin()

    
    def landmark_id_callback(self, msg):
        
        print(msg)
        pass
    

    def pose_callback(self, msg):

        # Convert to goal message
        goal = Goal()
        goal.target_id = "manual_navmap" + str(self.cnt)
        self.cnt = self.cnt + 1
        goal.pose = msg
        goal.velocity = 0.0
        goal.pause_time = 1.0

        # Add to goals
        goals = Goals()
        goals.platform_name = self.platform_name
        execute_all_goals = False
        goals.goals.append(goal)

        # Publish goals  
        self.goals_publisher.publish(goals)


# main function
if __name__ == '__main__':
    try:
        gm = GoalManager()
    except rospy.ROSInterruptException:
        pass