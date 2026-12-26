"""Thin wrapper: start simulator + controller stack via quadruped_bringup.

The selected controller is set by the package that owns this launch file, but
the actual launch logic lives in one shared place. Use `--show-args` to see the
full argument list (pkg_description, use_rviz, start_sim, ...).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'controller',
            default_value='ocs2_quadruped_controller',
            description='controller plugin selected by this wrapper package',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare('quadruped_bringup'),
                    'launch',
                    'mujoco.launch.py',
                ])
            ),
            launch_arguments={
                'controller': LaunchConfiguration('controller'),
            }.items(),
        ),
    ])
