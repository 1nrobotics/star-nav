cmake_minimum_required(VERSION 3.5)
project(traj_utils)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -g")

# One source for ROS 1 and ROS 2 (star_nav_ros)
set(ROS_PACKAGES
  star_nav_ros
  std_msgs
  geometry_msgs
  visualization_msgs
)
set(MESSAGES
  Bspline.msg
  DataDisp.msg
  MultiBsplines.msg
)

find_package(Eigen3 REQUIRED)
find_package(PCL 1.7 REQUIRED)

if("$ENV{ROS_VERSION}" STREQUAL "2")
  find_package(ament_cmake REQUIRED)
  find_package(rosidl_default_generators REQUIRED)
  find_package(builtin_interfaces REQUIRED)
  foreach(package ${ROS_PACKAGES})
    find_package(${package} REQUIRED)
  endforeach()

  # msg/ is ROS 1's, and the one place the messages are written. ROS 2 has
  # no `time`: its messages are made from a copy that says
  # builtin_interfaces/Time
  set(ros2_messages)
  foreach(message ${MESSAGES})
    file(READ msg/${message} text)
    string(REGEX REPLACE "(^|\n)time " "\\1builtin_interfaces/Time " text "${text}")
    file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/ros2/msg/${message} "${text}")
    list(APPEND ros2_messages "${CMAKE_CURRENT_BINARY_DIR}/ros2:msg/${message}")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS msg/${message})
  endforeach()
  rosidl_generate_interfaces(${PROJECT_NAME}
    ${ros2_messages}
    DEPENDENCIES std_msgs geometry_msgs builtin_interfaces)

  # The messages have the package's name as their target
  set(library traj_utils_lib)
else()
  find_package(catkin REQUIRED COMPONENTS
    ${ROS_PACKAGES}
    message_generation
  )

  # Generate messages in the 'msg' folder
  add_message_files(
    FILES
    ${MESSAGES}
    )

  # Generate added messages and services with any dependencies listed here
  generate_messages(
    DEPENDENCIES
    std_msgs
    geometry_msgs
  )

  catkin_package(
   INCLUDE_DIRS include
   LIBRARIES traj_utils
   CATKIN_DEPENDS message_runtime
  )

  set(library traj_utils)
endif()

link_directories(${PCL_LIBRARY_DIRS})

add_library( ${library}
    src/planning_visualization.cpp
    src/polynomial_traj.cpp
    )
target_include_directories( ${library} SYSTEM PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    ${Eigen3_INCLUDE_DIRS}
    ${PCL_INCLUDE_DIRS}
    )

if("$ENV{ROS_VERSION}" STREQUAL "2")
  ament_target_dependencies(${library} ${ROS_PACKAGES})

  install(DIRECTORY include/ DESTINATION include)
  install(TARGETS ${library} EXPORT export_${library}
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib)
  ament_export_targets(export_${library} HAS_LIBRARY_TARGET)
  ament_export_dependencies(rosidl_default_runtime ${ROS_PACKAGES})
  ament_package()
else()
  target_include_directories(${library} SYSTEM PUBLIC ${catkin_INCLUDE_DIRS})
  target_link_libraries(${library} ${catkin_LIBRARIES})

  install(TARGETS ${library}
    LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  )
endif()
