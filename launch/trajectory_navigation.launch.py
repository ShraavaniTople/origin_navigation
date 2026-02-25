"""
Launch file for Origin Navigation trajectory tracking node.

This demonstrates how to launch the node with custom parameters.

Usage:
    ros2 launch origin_navigation trajectory_navigation.launch.py
    ros2 launch origin_navigation trajectory_navigation.launch.py lookahead_distance:=0.5
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Generate launch description with configurable parameters."""

    # Declare launch arguments
    lookahead_distance_arg = DeclareLaunchArgument(
        'lookahead_distance',
        default_value='0.3',
        description='Pure Pursuit lookahead distance [meters]'
    )

    max_linear_velocity_arg = DeclareLaunchArgument(
        'max_linear_velocity',
        default_value='0.22',
        description='Maximum linear velocity [m/s]'
    )

    max_angular_velocity_arg = DeclareLaunchArgument(
        'max_angular_velocity',
        default_value='2.84',
        description='Maximum angular velocity [rad/s]'
    )

    max_acceleration_arg = DeclareLaunchArgument(
        'max_acceleration',
        default_value='0.1',
        description='Maximum linear acceleration [m/s²]'
    )

    goal_tolerance_arg = DeclareLaunchArgument(
        'goal_tolerance',
        default_value='0.1',
        description='Goal reached tolerance [meters]'
    )

    control_rate_arg = DeclareLaunchArgument(
        'control_rate',
        default_value='0.1',
        description='Control loop period [seconds] (10 Hz)'
    )

    # Create the trajectory navigation node
    trajectory_node = Node(
        package='origin_navigation',
        executable='trajectory_node',
        name='trajectory_navigation',
        output='screen',
        emulate_tty=True,
        parameters=[{
            'lookahead_distance': LaunchConfiguration('lookahead_distance'),
            'max_linear_velocity': LaunchConfiguration('max_linear_velocity'),
            'max_angular_velocity': LaunchConfiguration('max_angular_velocity'),
            'max_acceleration': LaunchConfiguration('max_acceleration'),
            'goal_tolerance': LaunchConfiguration('goal_tolerance'),
            'control_rate': LaunchConfiguration('control_rate'),
        }]
    )

    return LaunchDescription([
        lookahead_distance_arg,
        max_linear_velocity_arg,
        max_angular_velocity_arg,
        max_acceleration_arg,
        goal_tolerance_arg,
        control_rate_arg,
        trajectory_node,
    ])
