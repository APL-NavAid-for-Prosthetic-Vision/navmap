cmake_minimum_required(VERSION 2.8.3)
project(navmap_sensors)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  sensor_msgs
  cv_bridge
  image_proc
  realsense2_camera
)

###################################
## catkin specific configuration ##
###################################
## The catkin_package macro generates cmake config files for your package
## Declare things to be passed to dependent projects
## INCLUDE_DIRS: uncomment this if your package contains header files
## LIBRARIES: libraries you create in this project that dependent projects also need
## CATKIN_DEPENDS: catkin_packages dependent projects also need
## DEPENDS: system dependencies of this project that dependent projects also need
catkin_package(
#  INCLUDE_DIRS include
#  LIBRARIES object_geo_locator
#  DEPENDS system_lib
  CATKIN_DEPENDS 
    roscpp
    rospy
    sensor_msgs
    cv_bridge
    image_proc
    realsense2_camera
)
