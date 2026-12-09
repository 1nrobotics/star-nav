cmake_minimum_required(VERSION 3.5)
project(exploration_manager)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# One source for ROS 1 and ROS 2 (star_nav_ros)
set(ROS_PACKAGES
  star_nav_ros
  std_msgs
  geometry_msgs
  nav_msgs
  visualization_msgs
)

find_package(Eigen3 REQUIRED)

if("$ENV{ROS_VERSION}" STREQUAL "2")
  find_package(ament_cmake REQUIRED)
  foreach(package ${ROS_PACKAGES})
    find_package(${package} REQUIRED)
  endforeach()
else()
  find_package(catkin REQUIRED COMPONENTS ${ROS_PACKAGES})
  catkin_package(
    INCLUDE_DIRS include
    LIBRARIES exploration_manager
    CATKIN_DEPENDS ${ROS_PACKAGES}
    DEPENDS EIGEN3
  )
endif()

add_library(exploration_manager
  src/waypoint_exploration.cpp
)
add_executable(exploration_node
  src/exploration_node.cpp
)
target_link_libraries(exploration_node exploration_manager)

foreach(target exploration_manager exploration_node)
  target_include_directories(${target} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    ${EIGEN3_INCLUDE_DIRS})
  target_compile_options(${target} PRIVATE -Wall)
  if("$ENV{ROS_VERSION}" STREQUAL "2")
    ament_target_dependencies(${target} ${ROS_PACKAGES})
  else()
    target_include_directories(${target} PUBLIC ${catkin_INCLUDE_DIRS})
    target_link_libraries(${target} ${catkin_LIBRARIES})
  endif()
endforeach()

if("$ENV{ROS_VERSION}" STREQUAL "2")
  install(TARGETS exploration_manager
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib)
  install(TARGETS exploration_node RUNTIME DESTINATION lib/${PROJECT_NAME})
  ament_package()
else()
  install(TARGETS exploration_node exploration_manager
    ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
    LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
    RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
  )
endif()
