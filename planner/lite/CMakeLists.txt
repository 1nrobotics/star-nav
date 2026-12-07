cmake_minimum_required(VERSION 3.5)
project(star_nav_lite)

set(LITE_SCRIPTS
  scripts/lite_nav_node.py
  scripts/lite_goto.py
  scripts/lite_sim_bridge.py
)

# One package for both ROS versions: the Python is the same, the build is not
if("$ENV{ROS_VERSION}" STREQUAL "2")
  find_package(ament_cmake REQUIRED)
  find_package(ament_cmake_python REQUIRED)

  ament_python_install_package(${PROJECT_NAME})
  install(PROGRAMS ${LITE_SCRIPTS} DESTINATION lib/${PROJECT_NAME})
  install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

  ament_package()
else()
  find_package(catkin REQUIRED)

  catkin_python_setup()
  catkin_package()

  catkin_install_python(PROGRAMS ${LITE_SCRIPTS}
    DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
  install(DIRECTORY launch config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
endif()
