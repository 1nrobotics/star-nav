cmake_minimum_required(VERSION 3.5)
project(star_nav_console)

# One source for ROS 1 and ROS 2: the gateway meets ROS through the bus
# (star_nav_lite.rosio)
set(CONSOLE_MODULES scripts/console_camera.py scripts/console_core.py scripts/console_map.py
  scripts/console_rpc.py scripts/console_web.py)

if("$ENV{ROS_VERSION}" STREQUAL "2")
  find_package(ament_cmake REQUIRED)

  # launch/console.launch is the ROS 1 file; console.launch.py starts it
  # under ROS 2 (star_nav_ros.roslaunch)
  install(DIRECTORY launch proto web DESTINATION share/${PROJECT_NAME})
  install(PROGRAMS scripts/console_gateway.py DESTINATION lib/${PROJECT_NAME})
  install(FILES ${CONSOLE_MODULES} DESTINATION lib/${PROJECT_NAME})
  # test/*.test are rostest's files; star_nav_ros.rostest runs them under
  # ROS 2, the test being a program beside the node
  install(DIRECTORY test DESTINATION share/${PROJECT_NAME} FILES_MATCHING PATTERN "*.test")
  install(PROGRAMS test/console_smoke_test.py DESTINATION lib/${PROJECT_NAME})

  ament_package()
else()
  find_package(catkin REQUIRED)

  catkin_package()

  # The mission tests need a simulator and take minutes: they are run by name
  # (scripts/run_local_tests.sh), not by catkin_make run_tests.
  install(DIRECTORY launch proto web test
    DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
  )

  catkin_install_python(PROGRAMS scripts/console_gateway.py
    DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
  )
  # Imported by console_gateway.py
  install(FILES ${CONSOLE_MODULES}
    DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
  )
endif()
