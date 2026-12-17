#!/usr/bin/env python3
"""Star Nav's lite planner. The same file under ROS 1 and ROS 2:

    rosrun star_nav_lite lite_nav_node.py odom:=/Odometry cloud:=/cloud_registered
    ros2 run star_nav_lite lite_nav_node.py --ros-args -r odom:=/Odometry -r cloud:=/cloud_registered

See ../README.md and ../config/example.yaml.
"""

import os
import sys

# From the source tree without a build: the package is beside this folder
_SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if os.path.isfile(os.path.join(_SRC, "star_nav_lite", "__init__.py")):
    sys.path.insert(0, _SRC)

from star_nav_lite.node import main  # noqa: E402

if __name__ == "__main__":
    main()
