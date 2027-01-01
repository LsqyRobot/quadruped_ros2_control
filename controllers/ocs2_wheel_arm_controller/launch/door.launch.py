"""Standalone local simulation. Only the wheel-arm controller owns commands."""

from pathlib import Path
from xml.sax.saxutils import escape

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def launch_stack(context):
    config = Path(get_package_share_directory('ocs2_wheel_arm_controller')) / 'config'
    scene = Path(LaunchConfiguration('scene').perform(context)).resolve(strict=True)
    template = (config / 'robot.urdf.in').read_text(encoding='utf-8')
    description = template.replace('@DOOR_SCENE@', escape(str(scene)))
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(description, value_type=str)}]),
        Node(package='controller_manager', executable='ros2_control_node',
             parameters=[str(config / 'door.yaml')],
             remappings=[('~/robot_description', '/robot_description')],
             on_exit=Shutdown(reason='simulator exited'), output='screen'),
        Node(package='controller_manager', executable='spawner', output='screen',
             arguments=['wheel_arm', 'joint_state_broadcaster', '--controller-manager-timeout', '30',
                        '--service-call-timeout', '30']),
    ]


def generate_launch_description():
    config = Path(get_package_share_directory('ocs2_wheel_arm_controller')) / 'config'
    return LaunchDescription([
        DeclareLaunchArgument('scene', default_value=str(config / 'door.xml')),
        OpaqueFunction(function=launch_stack),
    ])
