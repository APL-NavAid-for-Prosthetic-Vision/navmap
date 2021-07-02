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

from rtabmap_ros.msg import Landmarks
from rtabmap_ros.msg import Landmark
from rtabmap_ros.srv import LandmarksQuery, LandmarksQueryRequest, LandmarksQueryResponse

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

        # Services
        try:
            rospy.wait_for_service('rtabmap/landmarks_available', timeout=1)
            self.insertLandmarkSrvClient = rospy.ServiceProxy("rtabmap/landmarks_available", LandmarksQuery)
            
        except:
            pass

        # Publishers
        self.goals_publisher = rospy.Publisher("/goal_manager/goals", Goals, queue_size=1)

        # Other variables
        self.cnt = 0

        # spin
        rospy.spin()

    
    def landmark_id_callback(self, msg):
        
        # Request rtabmap landmarks
        reqMsg = LandmarksQueryRequest()
        reqMsg.lookInDB = True
        reqMsg.maxRange = 100.0
        resMsg = self.insertLandmarkSrvClient(reqMsg)

        # For each landmark
        for i in range(len(resMsg.landmarks)):

            # If landmark has desired id
            if (resMsg.landmarks[i].landmarkId == msg.data):

                # Convert to a goal message
                goal = Goal()
                goal.target_id = "navmap" + str(self.cnt)
                self.cnt = self.cnt + 1
                goal.pose.pose.position.x = resMsg.landmarks[i].transform.translation.x
                goal.pose.pose.position.y = resMsg.landmarks[i].transform.translation.y
                goal.pose.pose.position.z = resMsg.landmarks[i].transform.translation.z
                goal.pose.pose.orientation.x = resMsg.landmarks[i].transform.rotation.x
                goal.pose.pose.orientation.y = resMsg.landmarks[i].transform.rotation.y
                goal.pose.pose.orientation.z = resMsg.landmarks[i].transform.rotation.z
                goal.pose.pose.orientation.w = resMsg.landmarks[i].transform.rotation.w
                goal.velocity = 0.0
                goal.pause_time = 1.0

                # Add to goals
                goals = Goals()
                goals.platform_name = self.platform_name
                execute_all_goals = False
                goals.goals.append(goal)

                # Publish goals
                self.goals_publisher.publish(goals)

                return

        # If desired landmark wasn't found, print warning
        print("Goal Manager: landmark_id " + msg.data + " not found in rtabmap")
    

    def pose_callback(self, msg):

        # Convert to goal message
        goal = Goal()
        goal.target_id = "navmap" + str(self.cnt)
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