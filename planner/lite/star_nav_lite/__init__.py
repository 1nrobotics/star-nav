"""Star Nav's lite planner: a goal, odometry and lidar scans in, a velocity
out, in one Python process that runs under ROS 1 and ROS 2.

grid, terrain and navigator are the planner itself and import no ROS;
rosio is the only place that does. See the package's README.md.
"""

__version__ = "0.1.0"
