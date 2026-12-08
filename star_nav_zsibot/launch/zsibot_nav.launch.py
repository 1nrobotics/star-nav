"""Zhishen's dog with Star Nav's lite planner, under ROS 2: the driver
(velocity commands to the robot through the vendor's SDK) and the planner.
Its ROS 1 twin is zsibot_nav.launch.

    ros2 launch star_nav_zsibot zsibot_nav.launch.py odom:=/Odometry cloud:=/cloud_registered frame:=camera_init driver_profile:=/path/to/zsibot.yaml

The lidar's driver and the SLAM that give "odom" and "cloud" are not started
here. Read ../README.md before the first start on the robot.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory("star_nav_zsibot")
    lite = get_package_share_directory("star_nav_lite")
    arguments = [
        # nav_msgs/Odometry and sensor_msgs/PointCloud2, both in "frame"
        ("odom", "/Odometry"),
        ("cloud", "/cloud_registered"),
        ("frame", "camera_init"),
        ("goal", "/move_base_simple/goal"),
        ("cmd_vel", "/cmd_vel"),
        ("cmd_manual", "/cmd_vel_manual"),
        # The planner's settings for this robot
        ("profile", os.path.join(share, "config", "zsl1_lite.yaml")),
        # The driver's: a copy of config/zsibot.yaml with the speeds measured
        # on the robot. Empty: defaults, with which the robot is not moved
        ("driver_profile", ""),
        ("robot_ip", "192.168.234.1"),
        # false: the driver alone
        ("planner", "true"),
        # true in a simulation that gives /clock: for the planner
        ("use_sim_time", "false"),
    ]
    arg = LaunchConfiguration
    planner_arguments = ("odom", "cloud", "frame", "goal", "cmd_vel", "cmd_manual", "profile",
                         "use_sim_time")
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=default) for name, default in arguments] + [
            Node(package="star_nav_zsibot", executable="zsibot_driver_node.py",
                 name="zsibot_driver", output="screen",
                 remappings=[("cmd_vel", arg("cmd_vel"))],
                 # Not use_sim_time: the driver's timeouts are this computer's
                 parameters=[{"profile": ParameterValue(arg("driver_profile"), value_type=str),
                              "robot_ip": ParameterValue(arg("robot_ip"), value_type=str)}]),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(lite, "launch", "lite_nav.launch.py")),
                launch_arguments=[(name, arg(name)) for name in planner_arguments],
                condition=IfCondition(arg("planner")))])
