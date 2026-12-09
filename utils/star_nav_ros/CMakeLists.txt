cmake_minimum_required(VERSION 3.5)
project(star_nav_ros)

# Headers and nothing to compile: ros2/include under ROS 2, ros1/include
# under ROS 1 (the same names in both)
if("$ENV{ROS_VERSION}" STREQUAL "2")
  find_package(ament_cmake REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(builtin_interfaces REQUIRED)

  add_library(star_nav_ros INTERFACE)
  target_include_directories(star_nav_ros INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/ros2/include>
    $<INSTALL_INTERFACE:include>)
  target_compile_features(star_nav_ros INTERFACE cxx_std_17)
  ament_target_dependencies(star_nav_ros INTERFACE rclcpp builtin_interfaces)

  install(DIRECTORY ros2/include/ DESTINATION include)
  install(TARGETS star_nav_ros EXPORT export_star_nav_ros)

  ament_export_targets(export_star_nav_ros HAS_LIBRARY_TARGET)
  ament_export_dependencies(rclcpp builtin_interfaces)
  ament_package()
else()
  find_package(catkin REQUIRED COMPONENTS roscpp)
  catkin_package(
    INCLUDE_DIRS ros1/include
    CATKIN_DEPENDS roscpp)
  install(DIRECTORY ros1/include/ DESTINATION ${CATKIN_GLOBAL_INCLUDE_DESTINATION})
endif()
