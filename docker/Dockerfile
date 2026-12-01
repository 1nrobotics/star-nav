# Star Nav: every simulation and every test of this repository in one image.
#
#   docker compose build
#   docker build -f docker/Dockerfile -t 1nrobotics/star-nav:local .   # the same
#
# The build context is the repository's root; what it leaves out is in
# Dockerfile.dockerignore, next to this file.
#
# ROS Noetic (Ubuntu 20.04, with its Python 3.8) and the MuJoCo simulator
# (with its own Python 3.12) are in the same image, so a launch file starts
# the simulator as it does on a host. The walking robots' models and policies,
# the Mid-360 beam table and the CMU planner's paths are downloaded while the
# image builds. The base image exists for amd64 and arm64.
ARG BASE_IMAGE=ros:noetic-ros-core-focal
FROM ${BASE_IMAGE}

LABEL org.opencontainers.image.title="Star Nav" \
      org.opencontainers.image.description="Star Nav navigation stack with its simulations: quadrotor, Lite3 quadruped, T1 humanoid" \
      org.opencontainers.image.source="https://github.com/1nrobotics/star-nav"

ENV DEBIAN_FRONTEND=noninteractive \
    DISABLE_ROS1_EOL_WARNINGS=1 \
    PYTHONUNBUFFERED=1

SHELL ["/bin/bash", "-eo", "pipefail", "-c"]

# - what the packages build with and run on (a package.xml that gains a
#   dependency needs it added here);
# - software OpenGL: the simulator's depth camera (OSMesa) and RViz;
# - a desktop that a browser opens, for RViz on a host of any kind: an X
#   server that is also a VNC server (TigerVNC), noVNC and a window manager;
# - ffmpeg: the simulator's --record.
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake pkg-config curl ca-certificates \
      python3-pip python3-numpy \
      libeigen3-dev libpcl-dev libarmadillo-dev libopencv-dev libzmq3-dev \
      qtbase5-dev libgtest-dev \
      ros-noetic-ros-base \
      ros-noetic-tf ros-noetic-tf2-ros ros-noetic-message-filters \
      ros-noetic-pcl-ros ros-noetic-pcl-conversions ros-noetic-cv-bridge \
      ros-noetic-cmake-modules ros-noetic-rviz \
      libosmesa6 libgl1-mesa-dri libgl1-mesa-glx \
      tigervnc-standalone-server novnc websockify openbox \
      ffmpeg \
    && rm -rf /var/lib/apt/lists/*

# Python 3.12 for the simulator (MuJoCo 4 needs 3.11 or newer).
ARG UV_VERSION=0.13.10
ENV UV_PYTHON_INSTALL_DIR=/opt/python
RUN pip3 install --no-cache-dir "uv==${UV_VERSION}" \
    && uv python install 3.12

# The simulator's environment and everything the simulations download, before
# the rest of the source: a change to the ROS packages keeps this layer.
WORKDIR /catkin_ws/src
COPY scripts/setup_mujoco_env.sh scripts/fetch_cmu_paths.sh scripts/
COPY mujoco_sim mujoco_sim
RUN PIP_NO_CACHE_DIR=1 PYTHON="$(uv python find 3.12)" \
      ./scripts/setup_mujoco_env.sh --lite3 --t1 --mid360 \
    && ./scripts/fetch_cmu_paths.sh

COPY . .

# src/CMakeLists.txt is a link to catkin's file; a checkout on Windows can
# turn it into a text file, so it is made again here.
WORKDIR /catkin_ws
ARG BUILD_JOBS=4
RUN source /opt/ros/noetic/setup.bash \
    && rm -f src/CMakeLists.txt \
    && catkin_init_workspace src \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -j"${BUILD_JOBS}"

# The page noVNC serves at /, the window manager's settings, and ROS in an
# interactive shell (docker compose exec <service> bash).
RUN cp src/docker/novnc.html /usr/share/novnc/index.html \
    && mkdir -p /root/.config/openbox \
    && cp src/docker/openbox.xml /root/.config/openbox/rc.xml \
    && echo "source /catkin_ws/devel/setup.bash" >> /root/.bashrc

# Rendering without a GPU; with one (--gpus all), MUJOCO_GL=egl is faster.
ENV MUJOCO_GL=osmesa

WORKDIR /catkin_ws/src
# 8080: the simulator's viewer. 6080: RViz (noVNC).
EXPOSE 8080 6080
ENTRYPOINT ["/catkin_ws/src/docker/entrypoint.sh"]
CMD ["bash"]
