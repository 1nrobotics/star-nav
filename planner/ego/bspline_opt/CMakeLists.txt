cmake_minimum_required(VERSION 3.5)
project(bspline_opt)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -g")

# One source for ROS 1 and ROS 2 (star_nav_ros)
set(ROS_PACKAGES
  star_nav_ros
  plan_env
  traj_utils
  path_searching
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
   LIBRARIES bspline_opt
   CATKIN_DEPENDS plan_env
  )
endif()

add_library( bspline_opt
    src/uniform_bspline.cpp
    src/bspline_optimizer.cpp
    src/gradient_descent_optimizer.cpp
    )
target_include_directories( bspline_opt SYSTEM PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    ${Eigen3_INCLUDE_DIRS}
    ${PCL_INCLUDE_DIRS}
    )

if("$ENV{ROS_VERSION}" STREQUAL "2")
  ament_target_dependencies(bspline_opt ${ROS_PACKAGES})

  install(DIRECTORY include/ DESTINATION include)
  install(TARGETS bspline_opt EXPORT export_bspline_opt
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib)
  ament_export_targets(export_bspline_opt HAS_LIBRARY_TARGET)
  ament_export_dependencies(${ROS_PACKAGES})
  ament_package()
else()
  target_include_directories(bspline_opt SYSTEM PUBLIC ${catkin_INCLUDE_DIRS})
  target_link_libraries( bspline_opt
      ${catkin_LIBRARIES}
      )

  install(TARGETS bspline_opt
    LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  )
endif()
