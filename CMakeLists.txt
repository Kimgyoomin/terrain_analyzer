cmake_minimum_required(VERSION 3.0.2)
project(terrain_analyzer)

## Compile as C++11, supported in ROS Kinetic and newer
add_compile_options(-std=c++14)

## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
find_package(catkin REQUIRED COMPONENTS
  roscpp
  grid_map_msgs
  grid_map_ros
  grid_map_cv
  # sensor_msgs
  dynamic_reconfigure
  # tf2_ros
  # grid_map_pcl
  # octomap_msgs
  # octomap_ros
)

## dynamic_reconfigure
generate_dynamic_reconfigure_options(
  cfg/Analyzer.cfg
)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES walkable_evaluator
  CATKIN_DEPENDS roscpp grid_map_ros grid_map_cv grid_map_msgs dynamic_reconfigure
#  DEPENDS system_lib
)

###########
## Build ##
###########

## Specify additional locations of header files
## Your package locations should be listed before other locations
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)


add_library(walkable_evaluator
  src/walkable_evaluator.cpp
)


add_dependencies(walkable_evaluator 
  ${catkin_EXPORTED_TARGETS} 
  ${PROJECT_NAME}_gencfg
)

target_link_libraries(walkable_evaluator ${catkin_LIBRARIES})

add_executable(elevation_analyzer_node 
  src/elevation_analyzer_node.cpp
)

add_dependencies(elevation_analyzer_node 
  ${catkin_EXPORTED_TARGETS} 
  ${PROJECT_NAME}_gencfg
)

target_link_libraries(elevation_analyzer_node
  walkable_evaluator 
  ${catkin_LIBRARIES}
)