cmake_minimum_required(VERSION 3.5)
project(star_nav_bringup)

set(BRINGUP_NODES
  scripts/planners/cmu/cmu_waypoint_router.py
  scripts/planners/cmu/cmu_turn_guard.py
  scripts/frontier_explorer.py
  scripts/goal_ahead.py
  scripts/replay_check.py
  scripts/fetch_mission.py
  scripts/trace_recorder.py
)
# Imported by the nodes above
set(BRINGUP_MODULES scripts/frontier_map.py scripts/nav_utils.py)

# One package for both ROS versions: the launch files and the Python are the
# same, the build is not
if("$ENV{ROS_VERSION}" STREQUAL "2")
  find_package(ament_cmake REQUIRED)

  # launch/*.launch are the ROS 1 files; each launch/*.launch.py starts one
  # of them under ROS 2 (star_nav_ros.roslaunch)
  install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
  install(PROGRAMS ${BRINGUP_NODES} scripts/mujoco_sim.sh DESTINATION lib/${PROJECT_NAME})
  install(FILES ${BRINGUP_MODULES} DESTINATION lib/${PROJECT_NAME})
  # test/*.test are rostest's files; star_nav_ros.rostest runs them under
  # ROS 2, the tests being programs beside the nodes
  install(DIRECTORY test DESTINATION share/${PROJECT_NAME} FILES_MATCHING PATTERN "*.test")
  install(PROGRAMS test/sim_smoke_test.py test/frontier_smoke_test.py
    test/fetch_smoke_test.py
    DESTINATION lib/${PROJECT_NAME})
  install(FILES test/mission_test.py test/map_accuracy.py DESTINATION lib/${PROJECT_NAME})
  # mujoco_sim.sh starts the simulator from the repository, which the
  # installed copy is not in
  file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/repository "${CMAKE_CURRENT_SOURCE_DIR}/..\n")
  install(FILES ${CMAKE_CURRENT_BINARY_DIR}/repository DESTINATION share/${PROJECT_NAME})

  ament_package()
else()
  find_package(catkin REQUIRED)

  catkin_package()

  install(DIRECTORY launch config test
    DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
  )

  catkin_install_python(PROGRAMS ${BRINGUP_NODES}
    DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
  )
  install(FILES ${BRINGUP_MODULES}
    DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
  )

  if(CATKIN_ENABLE_TESTING)
    find_package(rostest REQUIRED)
    add_rostest(test/sim_smoke.test)
  endif()
endif()
