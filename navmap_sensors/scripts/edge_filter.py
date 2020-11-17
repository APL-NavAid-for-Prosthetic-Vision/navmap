#!/usr/bin/env python3
"""
Purpose of the file: subscribe to a topic called /image_raw of type sensor_msgs/Image
Apply filter to the resulting image
"""
from __future__ import print_function
import cv2
import numpy as np
import rospy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError

class SubThenFilter:
    def __init__(self):
        self.sub = rospy.Subscriber("/d400/aligned_depth_to_color/image_rect", Image, self.image_callback, queue_size=1)
        self.pub = rospy.Publisher("/d400/aligned_depth_to_color/image_filtered", Image, queue_size=1)
        self.bridge = CvBridge()

    def image_callback(self, data):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(data,"16UC1")
            cv_image = np.nan_to_num(cv_image)
            cv_image_dx = cv2.Sobel(cv_image,cv2.CV_64F,1,0,ksize=5)
            cv_image_dy = cv2.Sobel(cv_image,cv2.CV_64F,0,1,ksize=5)
            grad_mag = np.sqrt(np.square(cv_image_dx) + np.square(cv_image_dx))
            cv_image[grad_mag > np.median(grad_mag)*2] = 0
        except CvBridgeError as e:
            print(e)

        try:
            # msg = self.bridge.cv2_to_imgmsg(grad_mag, "32FC1")
            msg = self.bridge.cv2_to_imgmsg(cv_image, "16UC1")
            data.data = msg.data
            self.pub.publish(data)
        except CvBridgeError as e:
            print(e)


if __name__ == "__main__":
    rospy.init_node("depth_filter", anonymous=True)
    sf = SubThenFilter()
    try:
        rospy.spin()
    except KeyboardInterrupt:
        print("shutting down")
cv2.destroyAllWindows()