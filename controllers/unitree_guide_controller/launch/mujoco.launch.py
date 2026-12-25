import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _default_use_rviz():
    """Default for use_rviz, allowing headless runs via USE_RVIZ=false."""
    value = os.environ.get('USE_RVIZ', 'true').strip().lower()
    return 'false' if value in ('0', 'false', 'no', 'off') else 'true'


def _default_control_executor():
    """Default controller_manager executor; CONTROL_EXECUTOR=multi selects the old mode."""
    value = os.environ.get('CONTROL_EXECUTOR', 'single').strip().lower()
    return 'multi' if value == 'multi' else 'single'


def launch_setup(context, *args, **kwargs):
    package_description = context.launch_configurations['pkg_description']
    control_executor = context.launch_configurations.get('control_executor', 'single').strip().lower()
    if control_executor not in ('single', 'multi'):
        raise RuntimeError(
            f"control_executor must be 'single' or 'multi', got {control_executor!r}")
    pkg_path = os.path.join(get_package_share_directory(package_description))

    xacro_file = os.path.join(pkg_path, 'xacro', 'robot.xacro')
    robot_description = xacro.process_file(xacro_file).toxml()

    robot_controllers = PathJoinSubstitution(
        [
            FindPackageShare(package_description),
            "config",
            "robot_control.yaml",
        ]
    )

    rviz_config_file = os.path.join(get_package_share_directory(package_description), "config", "visualize_urdf.rviz")

    # Humble launch arguments are strings; IfCondition evaluates 'true'/'1'/'false'/'0'.
    # `use_rviz:=false` (or USE_RVIZ=false in the environment) skips RViz for headless runs.
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz_ocs2',
        output='screen',
        arguments=["-d", rviz_config_file],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[
            {
                'publish_frequency': 20.0,
                'use_tf_static': True,
                'robot_description': robot_description,
                'ignore_timestamp': True
            }
        ],
    )

    # v0.0.2: repository-local controller_manager runner (single-threaded default).
    # It is a copy of controller_manager 2.54.4's ros2_control_node with an
    # --executor single|multi option; the real-time update thread is unchanged.
    controller_manager = Node(
        package="unitree_guide_controller",
        executable="quadruped_control_node",
        arguments=["--executor", control_executor],
        parameters=[robot_controllers],
        remappings=[
            ("~/robot_description", "/robot_description"),
        ],
        output="both",
    )

    joint_state_publisher = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster",
                   "--controller-manager", "/controller_manager"],
    )

    imu_sensor_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["imu_sensor_broadcaster",
                   "--controller-manager", "/controller_manager"],
    )

    unitree_guide_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["unitree_guide_controller", "--controller-manager", "/controller_manager"],
    )

    return [
        rviz,
        robot_state_publisher,
        controller_manager,
        joint_state_publisher,
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=joint_state_publisher,
                on_exit=[imu_sensor_broadcaster],
            )
        ),
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=imu_sensor_broadcaster,
                on_exit=[unitree_guide_controller],
            )
        ),
    ]


def generate_launch_description():
    pkg_description = DeclareLaunchArgument(
        'pkg_description',
        default_value='go2_description',
        description='package for robot description'
    )

    use_rviz = DeclareLaunchArgument(
        'use_rviz',
        default_value=_default_use_rviz(),
        description='Start RViz (use_rviz:=false or USE_RVIZ=false for headless runs)'
    )

    control_executor = DeclareLaunchArgument(
        'control_executor',
        default_value=_default_control_executor(),
        description='Controller manager executor: single (default) or multi (CONTROL_EXECUTOR env override)'
    )

    return LaunchDescription([
        pkg_description,
        use_rviz,
        control_executor,
        OpaqueFunction(function=launch_setup),
    ])
