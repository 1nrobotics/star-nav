CMAKE_MINIMUM_REQUIRED(VERSION 3.5)
PROJECT(local_sensing_node)

SET(CMAKE_BUILD_TYPE Release) # Release, RelWithDebInfo
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# One source for ROS 1 and ROS 2 (star_nav_ros). The clouds are converted
# with pcl_conversions: the node used nothing else of pcl_ros
set(ROS_PACKAGES
  star_nav_ros
  sensor_msgs
  nav_msgs
  pcl_conversions
)

find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)

if("$ENV{ROS_VERSION}" STREQUAL "2")
  find_package(ament_cmake REQUIRED)
  foreach(package ${ROS_PACKAGES})
    find_package(${package} REQUIRED)
  endforeach()
else()
  find_package(catkin REQUIRED COMPONENTS ${ROS_PACKAGES})

  catkin_package(
      CATKIN_DEPENDS ${ROS_PACKAGES}
  )
endif()

add_executable(
  pcl_render_node
  src/pointcloud_render_node.cpp
)
target_include_directories( pcl_render_node SYSTEM PUBLIC
  ${EIGEN3_INCLUDE_DIR}
  ${EIGEN3_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)
target_link_libraries( pcl_render_node
  ${PCL_LIBRARIES}
)

if("$ENV{ROS_VERSION}" STREQUAL "2")
  ament_target_dependencies(pcl_render_node ${ROS_PACKAGES})

  install(TARGETS pcl_render_node
    RUNTIME DESTINATION lib/${PROJECT_NAME}
  )
  ament_package()
else()
  target_include_directories(pcl_render_node SYSTEM PUBLIC ${catkin_INCLUDE_DIRS})
  target_link_libraries(pcl_render_node ${catkin_LIBRARIES})

  install(TARGETS pcl_render_node
    RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
  )
endif()
