"""
Setup script for the origin_navigation ROS2 package.
"""

from setuptools import setup, find_packages
import os
from glob import glob

package_name = "origin_navigation"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        # Include launch files
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=[
        "setuptools",
        "numpy>=1.20.0",
        "scipy>=1.7.0",
    ],
    zip_safe=True,
    maintainer="Robotics Software Apprentice Candidate",
    maintainer_email="candidate@origin.com",
    description="Smooth trajectory generation and Pure Pursuit tracking for TurtleBot3",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "trajectory_node = origin_navigation.trajectory_node:main",
        ],
    },
    python_requires=">=3.8",
)
