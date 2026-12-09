cmake_minimum_required(VERSION 3.5)
project(ego_planner)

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
  visualization_msgs
  quadrotor_msgs
  plan_env
  path_searching
  bspline_opt
  traj_utils
)

find_package(Eigen3 REQUIRED)
find_package(PCL 1.7 REQUIRED)

if("$ENV{ROS_VERSION}" STREQUAL "2")
  find_package(ament_cmake REQUIRED)
  foreach(package ${ROS_PACKAGES})
    find_package(${package} REQUIRED)
  endforeach()
else()
  find_package(catkin REQUIRED COMPONENTS ${ROS_PACKAGES})

  catkin_package(
   INCLUDE_DIRS include
   LIBRARIES ego_planner
   CATKIN_DEPENDS plan_env path_searching bspline_opt traj_utils
  )
endif()

add_executable(ego_planner_node
  src/ego_planner_node.cpp
  src/ego_replan_fsm.cpp
  src/planner_manager.cpp
  )

add_executable(traj_server src/traj_server.cpp)

foreach(target ego_planner_node traj_server)
  target_include_directories(${target} PUBLIC include)
  target_include_directories(${target} SYSTEM PUBLIC
    ${EIGEN3_INCLUDE_DIR}
    ${PCL_INCLUDE_DIRS}
    )
  if("$ENV{ROS_VERSION}" STREQUAL "2")
    ament_target_dependencies(${target} ${ROS_PACKAGES})
  else()
    target_include_directories(${target} SYSTEM PUBLIC ${catkin_INCLUDE_DIRS})
    target_link_libraries(${target} ${catkin_LIBRARIES})
    # The messages of traj_utils and quadrotor_msgs are made first
    add_dependencies(${target} ${catkin_EXPORTED_TARGETS})
  endif()
endforeach()

if("$ENV{ROS_VERSION}" STREQUAL "2")
  install(TARGETS ego_planner_node traj_server
    RUNTIME DESTINATION lib/${PROJECT_NAME}
  )
  # The launch files that star_nav_bringup includes with $(find ego_planner)
  install(DIRECTORY launch/
    DESTINATION share/${PROJECT_NAME}/launch
  )
  ament_package()
else()
  install(TARGETS ego_planner_node traj_server
    RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
  )

  install(DIRECTORY launch/
    DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
  )
endif()
