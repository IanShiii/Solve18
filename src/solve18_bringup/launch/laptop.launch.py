from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='foxglove_bridge',
            executable='foxglove_bridge'
        ),
        Node(
            package='solve18_solver',
            executable='solve18_solver',
        ),
        Node(
            package='solve18_visualization',
            executable='visualizer',
        ),
    ])
