"""Star Nav's lite planner on its own, under ROS 2: for a robot that gives
odometry and lidar scans in one frame (a lidar SLAM) and takes a velocity.
Its ROS 1 twin is lite_nav.launch.

    ros2 launch star_nav_lite lite_nav.launch.py odom:=/Odometry cloud:=/cloud_registered frame:=camera_init
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

ARGUMENTS = [
    # nav_msgs/Odometry and sensor_msgs/PointCloud2, both in "frame"
    ("odom", "odom"),
    ("cloud", "cloud"),
    ("frame", "world"),
    # geometry_msgs/PoseStamped in, geometry_msgs/TwistStamped out
    ("goal", "/move_base_simple/goal"),
    ("cmd_vel", "/cmd_vel"),
    # A person's command (TwistStamped): takes the planner's place
    ("cmd_manual", "/cmd_vel_manual"),
    # The robot's settings: a copy of config/example.yaml. Empty: defaults
    ("profile", ""),
    # true in a simulation that gives /clock (lite_sim_bridge.py)
    ("use_sim_time", "false"),
]


def generate_launch_description():
    arg = LaunchConfiguration
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=default) for name, default in ARGUMENTS] + [
            Node(package="star_nav_lite", executable="lite_nav_node.py", name="lite_nav",
                 output="screen",
                 remappings=[("odom", arg("odom")), ("cloud", arg("cloud")), ("goal", arg("goal")),
                             ("cmd_vel", arg("cmd_vel")), ("cmd_manual", arg("cmd_manual")),
                             ("manual_blocked", [arg("cmd_manual"), "/blocked"]),
                             ("route", "lite_nav/route")],
                 # As text, whatever they look like: a frame called "1", no
                 # profile
                 parameters=[{"profile": ParameterValue(arg("profile"), value_type=str),
                              "frame": ParameterValue(arg("frame"), value_type=str),
                              "use_sim_time": ParameterValue(arg("use_sim_time"),
                                                             value_type=bool)}])])
