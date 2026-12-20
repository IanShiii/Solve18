"""Publish the Solve18 description with the Raspberry Pi pin configuration."""

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro


def generate_launch_description():
    model = get_package_share_path('solve18_description') / 'urdf' / 'solve18.urdf.xacro'
    gpio = get_package_share_path('solve18_bringup') / 'config' / 'gpio.yaml'
    description = xacro.process(str(model), mappings={'gpio_config': str(gpio)})

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': ParameterValue(description, value_type=str)}],
        ),
    ])
