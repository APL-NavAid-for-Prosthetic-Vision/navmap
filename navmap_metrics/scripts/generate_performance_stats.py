"""
  Copyright 2023 The Johns Hopkins University /
  Applied Physics Laboratory LLC. All Rights Reserved.

  This is written for >= python 3.8

"""

#!/usr/bin/env python3

# Python Imports
import os
import yaml
import numpy as np

# visualization
import matplotlib.pyplot as plt
import matplotlib as mpl


# ROS Imports
import rospy

# local 
from utils.rosbag_processing import *

class NavmapPerformance():
  """
  """

  def __init__(self):
    """
    """
    rospy.init_node('navmap_metrics', anonymous=False)

    # ROS Params
    config_file = rospy.get_param('~config_file_path', "../config/config_test_eval.yaml")
    
    # load yaml config file
    with open(config_file, 'r') as file:
      self.config_params = yaml.safe_load(file)
      
    # pull all the rosbags name and file path
    rosbags_names = []
    self.rosbags_file_path = {}
    for rosbag_file in self.config_params["rosbags"]:
      rosbag_name = rosbag_file.split(".")[0]
      rosbags_names.append(rosbag_name)
      self.rosbags_file_path[rosbag_name] = os.path.join(self.config_params["rosbags_dir"], rosbag_file)
      
    # extract rosbag description
    self.rosbags_descriptions = {}
    if len(rosbags_names) != len(self.config_params["rosbags_test_description"]):
      rospy.logfatal("rosbags_test_description does not have the same as the number of rosbags")
      
    for idx, description_str in enumerate(self.config_params["rosbags_test_description"]):
      self.rosbags_descriptions[rosbags_names[idx]] = description_str
      
    
  def generate_performance_graphs(self):
    """ """
    
    rosbags_all_data = get_rosbag_data(self.rosbags_file_path)
    
    data_raw = get_performance_data(rosbags_all_data)
    
    # Create a new figure
    # Create a 1x2 grid of subplots
    fig_perf, axes = plt.subplots(nrows=4, ncols=1, figsize=(12, 9))
    
    # fig_perf.suptitle('Mapping Performance Comparison - Jetson AGX')
    title_name = str(self.config_params["graph_title"])
    fig_perf.suptitle(title_name, fontweight='bold', fontsize=20)
    fig_perf.supxlabel('Elapsed Time [secs]', fontsize=16) # x-axis
    fig_perf.supylabel('Loop Period [secs]', fontsize=16)  # y-axis
    
    axes[0].set_title('RTAB-Map single-thread', fontsize=18)
    axes[0].set_ylabel('a)', loc='top', rotation='horizontal', fontweight='bold', fontsize=16)
    # axes[0].set_ylabel('Y-axis time-elapsed [secs]')
    axes[0].yaxis.set_ticks(np.arange(0, 4, 1.0))
    
    axes[1].set_title('Preprocessing thread', fontsize=18)
    axes[1].set_ylabel('b)', loc='top', rotation='horizontal', fontweight='bold', fontsize=16)
    # axes[1].set_ylabel('Y-axis time-elapsed [secs]')
    axes[1].yaxis.set_ticks(np.arange(0, 0.38, 0.1))
    
    axes[2].set_title('RTAB-Map thread', fontsize=18)
    axes[2].set_ylabel('c)', loc='top', rotation='horizontal', fontweight='bold', fontsize=16)
    # axes[2].set_ylabel('Y-axis time-elapsed [secs]')
    #axes[2].yaxis.set_ticks(np.arange(0, 1.2, 0.3))
    
    axes[3].set_title('Map Manager thread', fontsize=18)
    axes[3].set_ylabel('d)', loc='top', rotation='horizontal', fontweight='bold',fontsize=16)
    # axes[3].set_ylabel('Y-axis time-elapsed [secs]')
    #axes[3].yaxis.set_ticks(np.arange(0, 4.5, 0.3))
    
    # Create another new figure 
    fig_gnd = plt.figure(figsize=(8,4))  
    plt.title('Map Manager - Ground Estimate')
    plt.xlabel('X-axis time [secs]')
    plt.ylabel('Y-axis reference height [meters]')
    
    # color table
    num_trial = len(data_raw.keys())
    if num_trial > 10:
      rospy.logfatal(f" Can only compare up to 10 trials per graph")
    colormap = mpl.colormaps["tab10"].colors
    cmap = np.array([[r,g,b] for r,g,b in colormap])
        
    # 
    bags_count = 0
    for bag_name, msg_data in data_raw.items():
      data_description = self.rosbags_descriptions[bag_name]
      color = (cmap[bags_count][0], cmap[bags_count][1], cmap[bags_count][2])
      
      for topic, graph_data in msg_data.items():
        # 
        if topic == "rtabmap/input_process_thread_stats":
          if "map_preprocessing" in graph_data:
            plt.figure(fig_perf)
            # data duple structure (Time x-axis, data y-axis, description (label))
            data = graph_data["map_preprocessing"]
            
            timestamps = data[0]
            y_values = data[1]
            
            # Plot on the sencond subplot
            axes[1].plot(timestamps, y_values, label=data_description, color=color)
        
        elif topic == "rtabmap/info":
          if "rtabmap_processing" in graph_data:
            plt.figure(fig_perf)
            # data duple structure (Time x-axis, data y-axis, description (label))
            data = graph_data["rtabmap_processing"]

            timestamps = data[0]
            y_values = data[1]
          
            # Plot on the subplot
            if bags_count == 0:
              # single-thread
              axes[0].plot(timestamps, y_values, linestyle="dashed", label=data_description, color=color)
            else:
              # multi-threaded
              axes[2].plot(timestamps, y_values, label=data_description, color=color)
        
        elif topic == "rtabmap/map_manager_stats":
          if "map_manager_processing" in graph_data:
            plt.figure(fig_perf)
            # data duple structure (Time x-axis, data y-axis, description (label))
            data = graph_data["map_manager_processing"]
            
            timestamps = data[0]
            y_values = data[1]
          
            # Plot on the subplot
            axes[3].plot(timestamps, y_values, label=data_description, color=color)
            
          if "estimated_gnd_height" in graph_data:
            plt.figure(fig_gnd)
            # data duple structure (Time x-axis, data y-axis, description (label))
            data = graph_data["estimated_gnd_height"]
            
            timestamps = data[0]
            y_values = data[1]
            plt.plot(timestamps, y_values, label=data_description, color=color)
      bags_count += 1
          
    plt.figure(fig_perf)
    # position at which legend to be added
    axes[0].legend(loc='upper left', fontsize=14)
    axes[1].legend(loc='upper left', fontsize=14)
    axes[2].legend(loc='upper left', fontsize=14)
    axes[3].legend(loc='upper left', fontsize=14)
    
    plt.tight_layout()  # Adjust spacing between subplots
    
    plt.figure(fig_gnd)
    plt.legend(loc='upper left')
    plt.tight_layout()  # Adjust spacing between subplots
    
    # display all figures
    plt.show()
    
    plt.close(fig_perf)
    plt.close(fig_gnd)
    


def main():
  """ """
  
  evalHandler = NavmapPerformance()
  
  evalHandler.generate_performance_graphs()



if __name__ == '__main__':
  main()

  