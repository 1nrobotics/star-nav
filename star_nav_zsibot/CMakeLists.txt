cmake_minimum_required(VERSION 3.5)
project(star_nav_zsibot)

set(ZSIBOT_SCRIPTS
  scripts/zsibot_driver_node.py
  scripts/zsibot_calibrate.py
  scripts/fetch_zsibot_sdk.sh
)

# zsibot_link: the one program with the vendor's SDK in it. The SDK is not
# part of this repository (scripts/fetch_zsibot_sdk.sh), and its library
# needs the C++ library of Ubuntu 22.04 or later: where either is missing,
# the package builds without the program and the driver says so when started.
if(DEFINED ENV{STAR_NAV_ZSIBOT_SDK_DIR})
  set(ZSIBOT_SDK_DIR "$ENV{STAR_NAV_ZSIBOT_SDK_DIR}")
else()
  set(ZSIBOT_SDK_DIR "$ENV{HOME}/.cache/star_nav/zsibot_sdk")
endif()
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
  set(ZSIBOT_LIBRARY "${ZSIBOT_SDK_DIR}/lib/aarch64/libzsibot.a")
else()
  set(ZSIBOT_LIBRARY "${ZSIBOT_SDK_DIR}/lib/x86_64/libzsibot.a")
endif()

set(ZSIBOT_LINK FALSE)
if(NOT EXISTS "${ZSIBOT_LIBRARY}" OR NOT EXISTS "${ZSIBOT_SDK_DIR}/include/zsibot_sdk/zsibot_api.h")
  message(WARNING "star_nav_zsibot: no SDK in ${ZSIBOT_SDK_DIR}: zsibot_link is not built. "
                  "Run scripts/fetch_zsibot_sdk.sh and build again.")
else()
  try_compile(ZSIBOT_LINK
    "${CMAKE_CURRENT_BINARY_DIR}/zsibot_link_check"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/zsibot_link.cpp"
    CMAKE_FLAGS "-DINCLUDE_DIRECTORIES=${ZSIBOT_SDK_DIR}/include"
    LINK_LIBRARIES "${ZSIBOT_LIBRARY}" pthread
    CXX_STANDARD 17
    CXX_STANDARD_REQUIRED ON
    OUTPUT_VARIABLE ZSIBOT_LINK_OUTPUT)
  if(NOT ZSIBOT_LINK)
    string(LENGTH "${ZSIBOT_LINK_OUTPUT}" ZSIBOT_LINK_LENGTH)
    if(ZSIBOT_LINK_LENGTH GREATER 1500)
      math(EXPR ZSIBOT_LINK_START "${ZSIBOT_LINK_LENGTH} - 1500")
      string(SUBSTRING "${ZSIBOT_LINK_OUTPUT}" ${ZSIBOT_LINK_START} -1 ZSIBOT_LINK_OUTPUT)
    endif()
    message(WARNING "star_nav_zsibot: zsibot_link does not build with this compiler and the "
                    "SDK's library, and is left out. The library needs Ubuntu 22.04 or later "
                    "(GCC 11, glibc 2.35). The end of the compiler's output:\n"
                    "${ZSIBOT_LINK_OUTPUT}")
  endif()
endif()

# One package for both ROS versions: the Python is the same, the build is not
if("$ENV{ROS_VERSION}" STREQUAL "2")
  find_package(ament_cmake REQUIRED)
  find_package(ament_cmake_python REQUIRED)

  ament_python_install_package(${PROJECT_NAME})
  install(PROGRAMS ${ZSIBOT_SCRIPTS} DESTINATION lib/${PROJECT_NAME})
  install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
  set(ZSIBOT_BIN_DESTINATION lib/${PROJECT_NAME})
else()
  find_package(catkin REQUIRED)

  catkin_python_setup()
  catkin_package()

  catkin_install_python(PROGRAMS scripts/zsibot_driver_node.py scripts/zsibot_calibrate.py
    DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
  install(PROGRAMS scripts/fetch_zsibot_sdk.sh DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
  install(DIRECTORY launch config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
  set(ZSIBOT_BIN_DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
endif()

if(ZSIBOT_LINK)
  add_executable(zsibot_link src/zsibot_link.cpp)
  set_target_properties(zsibot_link PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
  target_compile_options(zsibot_link PRIVATE -O2 -Wall -Wextra)
  target_include_directories(zsibot_link PRIVATE "${ZSIBOT_SDK_DIR}/include")
  target_link_libraries(zsibot_link "${ZSIBOT_LIBRARY}" pthread)
  install(TARGETS zsibot_link RUNTIME DESTINATION ${ZSIBOT_BIN_DESTINATION})
endif()

if("$ENV{ROS_VERSION}" STREQUAL "2")
  ament_package()
endif()
