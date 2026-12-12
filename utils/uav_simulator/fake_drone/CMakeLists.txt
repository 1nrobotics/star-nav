cmake_minimum_required(VERSION 3.5)
project(poscmd_2_odom)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -g")

# One source for ROS 1 and ROS 2 (star_nav_ros)
set(ROS_PACKAGES
  star_nav_ros
  nav_msgs
  quadrotor_msgs
)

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

add_executable (poscmd_2_odom src/poscmd_2_odom.cpp )
target_include_directories(poscmd_2_odom SYSTEM PUBLIC
  ${EIGEN3_INCLUDE_DIR}
)

if("$ENV{ROS_VERSION}" STREQUAL "2")
  ament_target_dependencies(poscmd_2_odom ${ROS_PACKAGES})

  install(TARGETS poscmd_2_odom
    RUNTIME DESTINATION lib/${PROJECT_NAME}
  )
  ament_package()
else()
  target_include_directories(poscmd_2_odom SYSTEM PUBLIC ${catkin_INCLUDE_DIRS})
  target_link_libraries(poscmd_2_odom
    ${catkin_LIBRARIES})
  # The messages of quadrotor_msgs are made first
  add_dependencies(poscmd_2_odom ${catkin_EXPORTED_TARGETS})

  install(TARGETS poscmd_2_odom
    RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
  )
endif()
