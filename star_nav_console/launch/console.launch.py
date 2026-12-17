"""console.launch under ROS 2: the same file, the same arguments.

    ros2 launch star_nav_console console.launch.py
"""

from star_nav_ros.roslaunch import description


def generate_launch_description():
    return description("star_nav_console", "launch/console.launch")
