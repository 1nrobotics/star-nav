cmake_minimum_required(VERSION 3.5)
project(path_searching)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -g")

# One source for ROS 1 and ROS 2 (star_nav_ros)
set(ROS_PACKAGES
  star_nav_ros
  plan_env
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
   LIBRARIES path_searching
   CATKIN_DEPENDS plan_env
  )
endif()

add_library( path_searching
    src/dyn_a_star.cpp
    )
target_include_directories( path_searching SYSTEM PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    ${Eigen3_INCLUDE_DIRS}
    ${PCL_INCLUDE_DIRS}
    )

if("$ENV{ROS_VERSION}" STREQUAL "2")
  ament_target_dependencies(path_searching ${ROS_PACKAGES})

  install(DIRECTORY include/ DESTINATION include)
  install(TARGETS path_searching EXPORT export_path_searching
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib)
  ament_export_targets(export_path_searching HAS_LIBRARY_TARGET)
  ament_export_dependencies(${ROS_PACKAGES})
  ament_package()
else()
  target_include_directories(path_searching SYSTEM PUBLIC ${catkin_INCLUDE_DIRS})
  target_link_libraries( path_searching
      ${catkin_LIBRARIES}
      )

  install(TARGETS path_searching
    LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  )
endif()
