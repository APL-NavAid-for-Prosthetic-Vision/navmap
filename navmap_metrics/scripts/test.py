"""
  Copyright 2023 The Johns Hopkins University /
  Applied Physics Laboratory LLC. All Rights Reserved.

  This is written for >= python 3.8

"""

#!/usr/bin/env python3

# Python Imports
import os

# ROS Imports
import rospy
#import rosbag


class NavmapPerformance():
  """
  """

  def __init__(self):
    """
    """
    rospy.init_node('navmap_metrics', anonymous=False)

    # ROS Params
    config_file = rospy.get_param('config_file_path', "")



    # load yaml config file



      
  def run_evaluation(self):
    """
    """


if __name__ == '__main__':
  evalHandler = NavmapPerformance()

  evalHandler.run_evaluation()