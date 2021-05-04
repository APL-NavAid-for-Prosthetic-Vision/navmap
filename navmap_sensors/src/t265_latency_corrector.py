#!/usr/bin/env python
import numpy as np

# ROS Imports
import rospy
from nav_msgs.msg import Odometry


################################################################################
# T265 & D455 latency detector
################################################################################
class LatencyCorrector:


    # Initializer
    def __init__(self):

        # Initialize Node
        rospy.init_node('latency_detector', anonymous=True)

        # Parameter
        self.latency = rospy.get_param('~latency', 0.0)

        # Subscriber
        rospy.Subscriber("/t265/odom/sample", Odometry, self.t265_callback)

        # Publisher
        self.pub = rospy.Publisher('/t265/odom_fixed/sample', Odometry, queue_size=10)

        # Spin
        rospy.spin()


    # Receive vector to convert to point
    def t265_callback(self, msg):

        # Adjust timstamp
        if (self.latency < 0):
            time_correction = rospy.Time.from_sec(-self.latency)
            msg.header.stamp.nsecs = msg.header.stamp.nsecs + time_correction.nsecs
            msg.header.stamp.secs = msg.header.stamp.secs + time_correction.secs
        else:
            time_correction = rospy.Time.from_sec(self.latency)
            msg.header.stamp.nsecs = msg.header.stamp.nsecs - time_correction.nsecs
            msg.header.stamp.secs = msg.header.stamp.secs - time_correction.secs
        
        # Publish
        self.pub.publish(msg)


# Main function
if __name__ == '__main__':
    try:
        lc = LatencyCorrector()
    except rospy.ROSInterruptException:
        pass