cmake_minimum_required(VERSION 3.0.2)
project(star_nav_console)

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
install(FILES scripts/console_core.py scripts/console_map.py scripts/console_rpc.py
  scripts/console_web.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
