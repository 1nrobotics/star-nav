#!/usr/bin/env python3
"""Star Nav's driver for Zhishen's dog. The same file under ROS 1 and ROS 2:

    rosrun star_nav_zsibot zsibot_driver_node.py _profile:=/path/to/zsibot.yaml
    ros2 run star_nav_zsibot zsibot_driver_node.py --ros-args -p profile:=/path/to/zsibot.yaml

See ../README.md and ../config/zsibot.yaml.
"""

import os
import sys

# From the source tree without a build: the package is beside this folder,
# and the lite planner's (for its bus) in the same repository
_SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if os.path.isfile(os.path.join(_SRC, "star_nav_zsibot", "__init__.py")):
    sys.path.insert(0, _SRC)
    _LITE = os.path.join(os.path.dirname(_SRC), "planner", "lite")
    if os.path.isfile(os.path.join(_LITE, "star_nav_lite", "__init__.py")):
        sys.path.append(_LITE)

from star_nav_zsibot.node import main  # noqa: E402

if __name__ == "__main__":
    main()
