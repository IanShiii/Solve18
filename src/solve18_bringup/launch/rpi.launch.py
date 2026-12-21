from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro


def generate_launch_description():
    model = get_package_share_path('solve18_description') / 'urdf' / 'solve18.urdf.xacro'

    config = get_package_share_path('solve18_bringup') / 'config'
    gpio = config / 'gpio.yaml'
    ros2_controllers = config / 'ros2_controllers.yaml'

    description = xacro.process(str(model), mappings={
        'gpio_config': str(gpio),
        'hardware_plugin': 'solve18_hardware/Solve18Hardware',
    })

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': ParameterValue(description, value_type=str)}],
        ),
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            parameters=[ros2_controllers],
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=['solve18_controller']
        ),
        Node(
            package='solve18_orchestrator',
            executable='solve18_orchestrator',
        )
    ])
