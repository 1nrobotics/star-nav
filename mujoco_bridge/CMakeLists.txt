cmake_minimum_required(VERSION 3.5)
project(mujoco_bridge)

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
  nav_msgs
  rosgraph_msgs
  geometry_msgs
  trajectory_msgs
  quadrotor_msgs
  visualization_msgs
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

# libzmq (C API) via pkg-config; cppzmq is not required.
find_package(PkgConfig REQUIRED)
pkg_check_modules(ZMQ REQUIRED libzmq)

add_executable(mujoco_bridge_node src/mujoco_bridge_node.cpp)
target_include_directories(mujoco_bridge_node PRIVATE ${ZMQ_INCLUDE_DIRS})
target_link_libraries(mujoco_bridge_node ${ZMQ_LIBRARIES})
target_compile_options(mujoco_bridge_node PRIVATE -Wall -Wextra)

if("$ENV{ROS_VERSION}" STREQUAL "2")
  ament_target_dependencies(mujoco_bridge_node ${ROS_PACKAGES})
  install(TARGETS mujoco_bridge_node RUNTIME DESTINATION lib/${PROJECT_NAME})
  ament_package()
else()
  target_include_directories(mujoco_bridge_node PRIVATE ${catkin_INCLUDE_DIRS})
  target_link_libraries(mujoco_bridge_node ${catkin_LIBRARIES})
  add_dependencies(mujoco_bridge_node ${catkin_EXPORTED_TARGETS})
  install(TARGETS mujoco_bridge_node
    RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
endif()
