cmake_minimum_required(VERSION 3.5)
project(map_generator)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -g")

# One source for ROS 1 and ROS 2 (star_nav_ros)
set(ROS_PACKAGES
  star_nav_ros
  std_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
  pcl_conversions
)

find_package(PCL REQUIRED)
find_package(Eigen3 REQUIRED)

if("$ENV{ROS_VERSION}" STREQUAL "2")
  find_package(ament_cmake REQUIRED)
  foreach(package ${ROS_PACKAGES})
    find_package(${package} REQUIRED)
  endforeach()
else()
  find_package(catkin REQUIRED COMPONENTS ${ROS_PACKAGES})

  catkin_package()
endif()

add_executable (random_forest src/random_forest_sensing.cpp )
target_include_directories(random_forest SYSTEM PUBLIC
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS}
)
target_link_libraries(random_forest
  ${PCL_LIBRARIES})

if("$ENV{ROS_VERSION}" STREQUAL "2")
  ament_target_dependencies(random_forest ${ROS_PACKAGES})

  install(TARGETS random_forest
    RUNTIME DESTINATION lib/${PROJECT_NAME}
  )
  ament_package()
else()
  target_include_directories(random_forest SYSTEM PUBLIC ${catkin_INCLUDE_DIRS})
  target_link_libraries(random_forest
    ${catkin_LIBRARIES})

  install(TARGETS random_forest
    RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
  )
endif()
