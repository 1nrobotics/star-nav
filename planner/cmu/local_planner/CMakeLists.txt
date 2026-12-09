cmake_minimum_required(VERSION 3.5)
project(local_planner)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# One source for ROS 1 and ROS 2 (star_nav_ros)
set(ROS_PACKAGES
  star_nav_ros
  std_msgs
  sensor_msgs
  geometry_msgs
  nav_msgs
  tf2
  pcl_conversions
)

if("$ENV{ROS_VERSION}" STREQUAL "2")
  find_package(ament_cmake REQUIRED)
  foreach(package ${ROS_PACKAGES})
    find_package(${package} REQUIRED)
  endforeach()
else()
  find_package(catkin REQUIRED COMPONENTS ${ROS_PACKAGES})
  catkin_package()
endif()

find_package(PCL REQUIRED)

add_executable(localPlanner src/localPlanner.cpp)
add_executable(pathFollower src/pathFollower.cpp)

foreach(target localPlanner pathFollower)
  target_include_directories(${target} PRIVATE ${PCL_INCLUDE_DIRS})
  target_link_libraries(${target} ${PCL_LIBRARIES})
  if("$ENV{ROS_VERSION}" STREQUAL "2")
    ament_target_dependencies(${target} ${ROS_PACKAGES})
  else()
    target_include_directories(${target} PRIVATE ${catkin_INCLUDE_DIRS})
    target_link_libraries(${target} ${catkin_LIBRARIES})
  endif()
endforeach()

if("$ENV{ROS_VERSION}" STREQUAL "2")
  install(TARGETS localPlanner pathFollower RUNTIME DESTINATION lib/${PROJECT_NAME})
  ament_package()
else()
  install(TARGETS localPlanner pathFollower
    RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
endif()
