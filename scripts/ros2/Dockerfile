# The ROS 2 environment Star Nav is built and tested in on a computer that
# has no ROS 2 of its own (scripts/ros2/run.sh builds and uses this image).
# On Ubuntu 22.04 with ROS 2 Humble installed, the same packages by apt are
# all that is needed, and no container.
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
        python3-zmq python3-numpy python3-yaml python3-opencv \
        python3-grpcio python3-grpc-tools python3-protobuf \
    && rm -rf /var/lib/apt/lists/*
