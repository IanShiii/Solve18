from shlex import quote

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, IfElseSubstitution, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    model = get_package_share_path('solve18_description') / 'urdf' / 'solve18.urdf.xacro'

    config = get_package_share_path('solve18_bringup') / 'config'
    hardware_config = config / 'hardware.yaml'
    ros2_controllers = config / 'ros2_controllers.yaml'

    hardware_plugin = IfElseSubstitution(
        LaunchConfiguration('use_mock_hardware'),
        if_value='mock_components/GenericSystem',
        else_value='solve18_hardware/Solve18Hardware',
    )

    description = Command([
        'xacro ', quote(str(model)),
        ' hardware_config:=', quote(str(hardware_config)),
        ' hardware_plugin:=', hardware_plugin,
    ])

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_mock_hardware',
            default_value='false',
            choices=['true', 'false'],
            description='Whether to use mock hardware or real hardware'
        ),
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
        ),
        Node(
            package='v4l2_camera',
            executable='v4l2_camera_node',
            namespace='camera_1',
            parameters=[{
                'video_device': '/dev/video0'
            }],
        ),
        Node(
            package='v4l2_camera',
            executable='v4l2_camera_node',
            namespace='camera_2',
            parameters=[{
                'video_device': '/dev/video1'
            }],
        )
    ])
