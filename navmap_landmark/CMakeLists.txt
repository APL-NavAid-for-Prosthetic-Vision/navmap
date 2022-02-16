cmake_minimum_required(VERSION 2.8.3)
project(navmap_landmark)

find_package(OpenCV REQUIRED)

find_package(catkin REQUIRED COMPONENTS
  cv_bridge
  dynamic_reconfigure
  geometry_msgs
  image_transport
  roscpp
  rospy
  tf
  aruco
  aruco_msgs
  aruco_ros
  sensor_msgs
  visualization_msgs
  rtabmap_ros
)

generate_dynamic_reconfigure_options(
  cfg/ArucoThreshold.cfg
)

add_compile_options(-std=c++11)

#######################################
## Declare ROS messages and services ##
#######################################
## Generate services in the 'srv' folder
add_service_files(
  DIRECTORY srv
  FILES
  LandmarkExport.srv
  LandmarksList.srv
)
## Generate added messages and services with any dependencies listed here
generate_messages(
   DEPENDENCIES
   std_msgs
)

catkin_package(
  CATKIN_DEPENDS aruco_ros
)

include_directories(
  include
  SYSTEM
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)
add_library(aruco_ros_utils src/aruco_ros_utils.cpp )
target_link_libraries(aruco_ros_utils ${catkin_LIBRARIES})

add_executable(aruco_detect src/aruco_detect.cpp
                            src/aruco_ros_utils.cpp)
add_dependencies(aruco_detect ${PROJECT_NAME}_gencfg)
target_link_libraries(aruco_detect ${catkin_LIBRARIES} ${OpenCV_LIBRARIES})

add_executable(aruco_landmarks src/aruco_landmarks.cpp
                               src/navmap_landmarks.cpp
                               src/aruco_ros_utils.cpp)
add_dependencies(aruco_landmarks ${PROJECT_NAME}_gencfg)
target_link_libraries(aruco_landmarks ${catkin_LIBRARIES} ${OpenCV_LIBRARIES})

# add_executable(aruco_visual_processor 
#   src/aruco_visual_processor.cpp
#   src/navmap_landmarks.cpp
#   src/aruco_ros_utils.cpp
# )
# add_dependencies(aruco_visual_processor ${PROJECT_NAME}_gencfg)
# target_link_libraries(aruco_visual_processor ${catkin_LIBRARIES} ${OpenCV_LIBRARIES})
