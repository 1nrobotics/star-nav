"""exploration_sim.launch under ROS 2: the same file, the same arguments.

    ros2 launch star_nav_bringup exploration_sim.launch.py map_seed:=7
"""

from star_nav_ros.roslaunch import description


def generate_launch_description():
    return description("star_nav_bringup", "launch/exploration_sim.launch")
