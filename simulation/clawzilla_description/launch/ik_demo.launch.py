"""The tool follows a circle, joint angles from inverse kinematics:   ros2 launch clawzilla_description ik_demo.launch.py"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("clawzilla_description")
    with open(os.path.join(share, "urdf", "clawzilla.urdf")) as f:
        robot_description = f.read()
    return LaunchDescription([
        Node(package="robot_state_publisher", executable="robot_state_publisher", parameters=[{"robot_description": robot_description}]),
        Node(package="clawzilla_description", executable="ik_demo", output="screen"),
        Node(package="rviz2", executable="rviz2", arguments=["-d", os.path.join(share, "rviz", "clawzilla.rviz")], output="screen"),
    ])
