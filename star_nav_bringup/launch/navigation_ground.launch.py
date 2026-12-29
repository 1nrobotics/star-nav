"""navigation_ground.launch under ROS 2: the same file, the same arguments.

    ros2 launch star_nav_bringup navigation_ground.launch.py planner:=lite
"""

from star_nav_ros.roslaunch import description


def generate_launch_description():
    return description("star_nav_bringup", "launch/navigation_ground.launch")
