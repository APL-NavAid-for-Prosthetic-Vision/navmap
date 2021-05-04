#!/usr/bin/env python
import numpy as np

# ROS Imports
import rospy
from geometry_msgs.msg import Vector3Stamped
from geometry_msgs.msg import PointStamped
from sensor_msgs.msg import Image
from nav_msgs.msg import Odometry
from tf import TransformListener
from cv_bridge import CvBridge


################################################################################
# T265 & D455 latency detector
################################################################################
class LatencyDetector:


    # Initializer
    def __init__(self):

        # Initialize Node
        rospy.init_node('latency_detector', anonymous=True)

        # Initialize Time
        self.time_is_init = False
        self.init_period = 5.0
        self.init_odom_vel = []
        self.vel_mean = None
        self.vel_std = None
        self.init_img_idx = []
        self.idx_mean = None
        self.idx_std = None
        self.got_t265 = False
        self.got_d455 = False

        # Subscriber
        rospy.Subscriber("/t265/odom/sample", Odometry, self.t265_callback)
        rospy.Subscriber("/d400/color/image_raw", Image, self.d455_callback)

        # Cv bridge
        self.bridge = CvBridge()

        # Spin
        rospy.spin()


    # Receive vector to convert to point
    def t265_callback(self, msg):

        if self.got_t265: return

        # Initialize Time
        if not self.time_is_init:
            self.init_time = rospy.get_time()
            self.time_is_init = True

        # Get current time
        cur_time = rospy.get_time() - self.init_time

        # Get baseline
        while cur_time < self.init_period:
            vel = np.sqrt(msg.twist.twist.angular.x**2 + msg.twist.twist.angular.y**2 + msg.twist.twist.angular.z**2)
            self.init_odom_vel.append(vel)
            return

        # Calculate mean and std of odom velocity
        if (self.vel_mean is None) or (self.vel_std is None):
            self.vel_mean = np.mean(self.init_odom_vel)
            self.vel_std = np.std(self.init_odom_vel)    
            print("T265 initialized")    

        # Detect motion event
        vel = np.sqrt(msg.twist.twist.angular.x**2 + msg.twist.twist.angular.y**2 + msg.twist.twist.angular.z**2)
        if vel > (self.vel_mean + (10 * self.vel_std)):
            self.got_t265 = True
            print("T265: " + str(msg.header.stamp.to_sec()))

    
    def d455_callback(self, msg):

        if self.got_d455: return

        # Initialize Time
        if not self.time_is_init :
            return

        # Get current time
        cur_time = rospy.get_time() - self.init_time

        # Get baseline
        while cur_time < self.init_period:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='mono8')
            idx = np.where(cv_image > 200)
            idx = [np.mean(idx[0]), np.mean(idx[1])]
            self.init_img_idx.append(idx)
            return

        if (self.idx_mean is None) or (self.idx_std is None):
            self.idx_mean = np.mean(self.init_img_idx, axis=0)
            self.idx_std = np.std(self.init_img_idx, axis=0)
            print ("D455 initialized")

        # Detect motion event
        cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='mono8')
        idx = np.where(cv_image > 200)
        idx = [np.mean(idx[0]), np.mean(idx[1])]

        if (abs(idx[0]-self.idx_mean[0]) > (10 * self.idx_std[0]) or 
            abs(idx[1]-self.idx_mean[1]) > (10 * self.idx_std[1])):
           print("D455: " + str(msg.header.stamp.to_sec()))
           self.got_d455 = True
        


# Main function
if __name__ == '__main__':
    try:
        ld = LatencyDetector()
    except rospy.ROSInterruptException:
        pass