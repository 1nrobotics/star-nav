cmake_minimum_required(VERSION 3.0.2)
project(exploration_manager)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS "-std=c++14")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -g")

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  nav_msgs
  visualization_msgs
  tf
)

find_package(Eigen3 REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES exploration_manager
  CATKIN_DEPENDS 
    roscpp 
    std_msgs 
    geometry_msgs
    nav_msgs
    visualization_msgs
    tf
  DEPENDS EIGEN3
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

## Waypoint Exploration Library
add_library(exploration_manager
  src/waypoint_exploration.cpp
)

target_link_libraries(exploration_manager
  ${catkin_LIBRARIES}
)

## Exploration Node
add_executable(exploration_node
  src/exploration_node.cpp
)

target_link_libraries(exploration_node
  exploration_manager
  ${catkin_LIBRARIES}
)

install(TARGETS exploration_node exploration_manager
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
