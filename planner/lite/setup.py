# For catkin (ROS 1) only; under ROS 2 ament_cmake_python installs the package.
from catkin_pkg.python_setup import generate_distutils_setup
from setuptools import setup

setup(**generate_distutils_setup(packages=["star_nav_lite", "star_nav_lite.rosio"],
                                 package_dir={"": "."}))
