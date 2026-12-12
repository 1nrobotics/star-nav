cmake_minimum_required(VERSION 3.5)
project(plan_env)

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
  cv_bridge
  message_filters
  pcl_conversions
)

find_package(OpenCV REQUIRED)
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
   LIBRARIES plan_env
   CATKIN_DEPENDS ${ROS_PACKAGES}
   DEPENDS OpenCV
  )
endif()

link_directories(${PCL_LIBRARY_DIRS})

add_library( plan_env
    src/grid_map.cpp
    src/raycast.cpp
    src/obj_predictor.cpp
    )
target_link_libraries( plan_env
    ${PCL_LIBRARIES}
    ${OpenCV_LIBS}
    )

add_executable(obj_generator
    src/obj_generator.cpp
)

foreach(target plan_env obj_generator)
  target_include_directories(${target} SYSTEM PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    ${Eigen3_INCLUDE_DIRS}
    ${PCL_INCLUDE_DIRS}
    ${OpenCV_INCLUDE_DIRS}
    )
  if("$ENV{ROS_VERSION}" STREQUAL "2")
    ament_target_dependencies(${target} ${ROS_PACKAGES})
  else()
    target_include_directories(${target} SYSTEM PUBLIC ${catkin_INCLUDE_DIRS})
    target_link_libraries(${target} ${catkin_LIBRARIES})
  endif()
endforeach()

if("$ENV{ROS_VERSION}" STREQUAL "2")
  install(DIRECTORY include/ DESTINATION include)
  install(TARGETS plan_env EXPORT export_plan_env
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib)
  install(TARGETS obj_generator RUNTIME DESTINATION lib/${PROJECT_NAME})
  ament_export_targets(export_plan_env HAS_LIBRARY_TARGET)
  ament_export_dependencies(${ROS_PACKAGES} OpenCV PCL)

  # The same two test files as under catkin below (colcon test)
  if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(${PROJECT_NAME}_test_raycast test/test_raycast.cpp)
    target_link_libraries(${PROJECT_NAME}_test_raycast ${PROJECT_NAME})
    ament_add_gtest(${PROJECT_NAME}_test_grid_map test/test_grid_map.cpp TIMEOUT 120)
    target_link_libraries(${PROJECT_NAME}_test_grid_map ${PROJECT_NAME})
  endif()
  ament_package()
else()
  install(TARGETS plan_env
    LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  )

  if(CATKIN_ENABLE_TESTING)
    catkin_add_gtest(${PROJECT_NAME}_test_raycast test/test_raycast.cpp)
    target_link_libraries(${PROJECT_NAME}_test_raycast ${PROJECT_NAME})

    # GridMap needs a ROS master: run with rostest.
    find_package(rostest REQUIRED)
    add_rostest_gtest(${PROJECT_NAME}_test_grid_map test/test_grid_map.test test/test_grid_map.cpp)
    target_link_libraries(${PROJECT_NAME}_test_grid_map ${PROJECT_NAME})
  endif()
endif()
