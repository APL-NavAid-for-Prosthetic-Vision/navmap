cmake_minimum_required(VERSION 3.0.2)
project(navmap_metrics)

find_package(catkin REQUIRED COMPONENTS
  rospy
)
# Generate messages in the 'msg' folder
# add_message_files(
#   DIRECTORY msg
#   FILES
# )

## Generate services in the 'srv' folder
# add_service_files(
#   DIRECTORY srv
#   FILES
#     .srv
# )

# Generate added messages and services with any dependencies listed here
# generate_messages(
#   DEPENDENCIES
#     std_msgs
# )


catkin_package(
  CATKIN_DEPENDS 
    rospy 
)
catkin_python_setup()

# catkin_install_python(
#   PROGRAMS
#     scripts/.py
#   DESTINATION
#     ${CATKIN_PACKAGE_BIN_DESTINATION}
# )