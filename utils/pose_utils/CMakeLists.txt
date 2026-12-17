cmake_minimum_required(VERSION 3.5)
project(pose_utils)

add_compile_options(-std=c++11)

# No ROS in the sources: only the build differs between ROS 1 and ROS 2
if("$ENV{ROS_VERSION}" STREQUAL "2")
  find_package(ament_cmake REQUIRED)
else()
  find_package(catkin REQUIRED COMPONENTS
    roscpp
  )

  catkin_package(
    INCLUDE_DIRS include
    LIBRARIES pose_utils
  )
endif()

find_package(Armadillo REQUIRED)

add_library(pose_utils
   src/pose_utils.cpp)
target_include_directories(pose_utils PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    ${ARMADILLO_INCLUDE_DIRS}
    )
target_link_libraries(pose_utils
   ${ARMADILLO_LIBRARIES})

if("$ENV{ROS_VERSION}" STREQUAL "2")
  install(DIRECTORY include/ DESTINATION include)
  install(TARGETS pose_utils EXPORT export_pose_utils
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib)
  ament_export_targets(export_pose_utils HAS_LIBRARY_TARGET)
  ament_export_dependencies(Armadillo)
  ament_package()
else()
  target_include_directories(pose_utils PUBLIC ${catkin_INCLUDE_DIRS})

  install(TARGETS pose_utils
    LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  )
endif()
