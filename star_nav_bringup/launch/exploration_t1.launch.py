"""exploration_t1.launch under ROS 2: the same file, the same arguments.

    ros2 launch star_nav_bringup exploration_t1.launch.py planner:=lite
"""

from star_nav_ros.roslaunch import description


def generate_launch_description():
    return description("star_nav_bringup", "launch/exploration_t1.launch")
