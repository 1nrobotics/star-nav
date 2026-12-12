# The ROS 2 environment Star Nav is built and tested in on a computer that
# has no ROS 2 of its own (scripts/ros2/run.sh builds and uses this image,
# and builds it again when this file has changed).
# On Ubuntu 22.04 with ROS 2 Humble installed, the same packages by apt, and
# gRPC by pip for the console, are all that is needed, and no container.
#
#   docker build -t star-nav-ros2:humble scripts/ros2
#   docker build -t star-nav-ros2:jazzy --build-arg ROS_DISTRO=jazzy scripts/ros2
ARG ROS_DISTRO=humble
FROM ros:${ROS_DISTRO}-ros-base
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-${ROS_DISTRO}-pcl-conversions \
        ros-${ROS_DISTRO}-cv-bridge \
        ros-${ROS_DISTRO}-message-filters \
        ros-${ROS_DISTRO}-visualization-msgs \
        libpcl-dev libeigen3-dev libopencv-dev libarmadillo-dev libzmq3-dev \
        python3-zmq python3-numpy python3-yaml python3-opencv python3-pip \
    && rm -rf /var/lib/apt/lists/*
# The console's gRPC, from pip: Ubuntu 22.04's own (python3-grpcio 1.30.2)
# does not return from making a server or a channel
RUN PIP_BREAK_SYSTEM_PACKAGES=1 pip3 install --no-cache-dir \
        grpcio==1.62.2 grpcio-tools==1.62.2
# RViz (use_rviz:=true), and a display without a screen for its test
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-${ROS_DISTRO}-rviz2 xvfb \
    && rm -rf /var/lib/apt/lists/*
