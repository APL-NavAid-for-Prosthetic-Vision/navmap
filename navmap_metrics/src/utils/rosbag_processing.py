"""
  Copyright 2023 The Johns Hopkins University /
  Applied Physics Laboratory LLC. All Rights Reserved.

  This is written for >= python 3.8

"""

# system
from typing import List, Dict, Any
from datetime import datetime

# ROS lib
import rosbag
import rospy

from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped

from rtabmap_ros.msg import Info, InputDataStats, MapManagerStats


#from std_msgs.msg import *

topic_to_msgType = {
  "/tf" : TFMessage,
  "/tf_static" : TFMessage,
  "rtabmap/info" : Info,
  "rtabmap/input_process_thread_stats" : InputDataStats,
  "rtabmap/map_manager_stats" : MapManagerStats,
  "/rtabmap/localization_pose" : PoseWithCovarianceStamped
}


def get_rosbag_data(rosbags_file_path:dict) -> Dict:
  """ 
  """
  rosbag_data = {}
  for bag_name in rosbags_file_path:
    # read ros bag
    rosbag_file_path = rosbags_file_path[bag_name]
    bag = rosbag.Bag(rosbag_file_path)
    
    msg_data = {}
    for topic, msg, timestamp in bag.read_messages():
      if topic not in msg_data:
        #print(f"adding topic = {topic}")
        msg_data[topic] = [[timestamp, msg]]
      else:
        # add data 
        data = [timestamp, msg]
        msg_data[topic].append(data)
    
    rosbag_data[bag_name] = msg_data
      
    # close the bag
    bag.close()
    
  return rosbag_data

    
def get_performance_data(rosbags_data:dict) -> any:
  """" """
  
  data_samples_sets = {}
  
  # iterate over all bags
  for bag_name in rosbags_data:
    rosbag_data = rosbags_data[bag_name]
    
    data_samples_topic = {}
    # loop over all topics in bag
    for topic_name in rosbag_data:
      # msg with list of recording msgs
      msgs = rosbag_data[topic_name]
      
      if len(msgs) == 0:
        print(f" topic: {topic_name} is empty...  sample = {len(msgs)}")
        continue
      
      #print(f" topic: {topic_name}; sample = {len(msg)}")
      
      # find associated topic to message type
      if topic_name not in topic_to_msgType.keys():
        print(f"ERROR topic: {topic_name} is not in conversion table!!!  sample = {len(msgs)}")
        continue
      
      # msg InputDataStats
      if topic_name == "rtabmap/input_process_thread_stats":
        data_samples = {}
        
        map_preprocessing_time = []
        start_time = msgs[0][0].to_sec()
        timestamp = []
        for msg in msgs:
          timestamp.append(msg[0].to_sec() - start_time)
          total_time_process_plus_overhead = msg[1].preprocessing_elapsed_time + msg[1].total_elapsed_time
          map_preprocessing_time.append(total_time_process_plus_overhead)
          
        
        # (Time x-axis, data y-axis, description (label))
        data_samples["map_preprocessing"] = (timestamp, map_preprocessing_time, "map_input_preprocessing")
        data_samples_topic[topic_name] = data_samples
  
      # Rtabmap processing ...
      elif topic_name == "rtabmap/info":
        data_samples = {}
        
        timestamp = []
        start_time = msgs[0][0].to_sec()
        rtabmap_processing_time = []
        for msg in msgs:
          timestamp.append(msg[0].to_sec() - start_time)
          rtabmap_time_total_name = "RtabmapROS/TimeTotal/ms"
          rtabmap_time_total_sec = 0
          
          statsKeys = msg[1].statsKeys
          statsValues = msg[1].statsValues

          data_dictionary = {statsKeys[i]: statsValues[i] for i in range(len(statsKeys))}
          
          if rtabmap_time_total_name in data_dictionary.keys():
            rtabmap_time_total_sec = data_dictionary[rtabmap_time_total_name]*(1/1000)  
          rtabmap_processing_time.append(rtabmap_time_total_sec)
          
        data_samples["rtabmap_processing"] = (timestamp, rtabmap_processing_time, "rtabmap_processing")
        data_samples_topic[topic_name] = data_samples
         
      # map manager processing ...
      elif topic_name == "rtabmap/map_manager_stats":
        data_samples = {}
        
        timestamp = []
        start_time = msgs[0][0].to_sec()
        map_manager_processing_time = []
        map_manager_gnd_heights = []
        for msg in msgs:
          timestamp.append(msg[0].to_sec() - start_time)
          mm_time = msg[1].map_manager_update_cache_time
          octomap_time = 0
          calculate_gnd_height = -10.0  # init value
          if msg[1].is_octomap_data:
            octomap_time = msg[1].octomap_update_time
            calculate_gnd_height = msg[1].octomap_gnd_height
            
          map_manager_total = mm_time + octomap_time
          map_manager_processing_time.append(map_manager_total)
          
          map_manager_gnd_heights.append(calculate_gnd_height)
        
        data_samples["map_manager_processing"] = (timestamp, map_manager_processing_time, "map_manager_processing")
        # ground height w.r.t the map's zero on the z-axis
        data_samples["estimated_gnd_height"] = (timestamp, map_manager_gnd_heights, "estimated_ground_height")
        data_samples_topic[topic_name] = data_samples
          
    data_samples_sets[bag_name] = data_samples_topic
  
  return data_samples_sets
  

        
      
      

    
    
    
    
    
    
  
  
