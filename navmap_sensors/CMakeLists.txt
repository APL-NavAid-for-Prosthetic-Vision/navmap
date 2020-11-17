cmake_minimum_required(VERSION 2.8.3)
project(navmap_sensors)

find_package(catkin REQUIRED COMPONENTS)

catkin_package()

# Install files
install(DIRECTORY launch urdf
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
