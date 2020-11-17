cmake_minimum_required(VERSION 2.8.3)
project(navmap_core)

## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
find_package(catkin REQUIRED COMPONENTS
  roscpp
)


catkin_package(
  #CATKIN_DEPENDS 
  )


###########
## Build ##
###########

## Specify additional locations of header files
## Your package locations should be listed before other locations
#include_directories(
#    include
#    ${catkin_INCLUDE_DIRS}
#    )

#add_executable(navmap_node src/.cpp)
#target_link_libraries(navmap_node ${catkin_LIBRARIES})
