"""One-command MuJoCo + ros2_control bringup for the Go2 plugins.

The controller package's thin mujoco.launch.py wrapper selects ``controller``;
this shared launch starts the external unitree_mujoco simulator (unless
``start_sim:=false``), the robot description, optional RViz, controller_manager
and the selected controller plugin + the two standard broadcasters.

Examples:
  ros2 launch unitree_guide_controller mujoco.launch.py pkg_description:=go2_description
  ros2 launch rl_quadruped_controller mujoco.launch.py pkg_description:=go2_description use_rviz:=false
  ros2 launch unitree_guide_controller mujoco.launch.py start_sim:=false  # existing simulator
"""
import os

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.logging import get_logger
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


def _is_true(value: str) -> bool:
    return value.strip().lower() in ('1', 'true', 'yes', 'on')


def _resolve_simulator():
    deps_root = os.environ.get('QUADRUPED_DEPS_ROOT', os.path.expanduser('~/quadruped_deps'))
    sim_dir = os.path.join(deps_root, 'unitree_mujoco', 'simulate')
    sim_bin = os.path.join(sim_dir, 'build', 'unitree_mujoco')
    return sim_dir, sim_bin


def launch_setup(context, *args, **kwargs):
    pkg_description = context.launch_configurations['pkg_description']
    controller = context.launch_configurations['controller'].strip()
    use_rviz = context.launch_configurations.get('use_rviz', 'true')
    start_sim = context.launch_configurations.get('start_sim', 'true')
    control_executor = context.launch_configurations.get('control_executor', 'single').strip().lower()
    use_sim_time = _is_true(context.launch_configurations.get('use_sim_time', 'false'))
    if control_executor not in ('single', 'multi'):
        raise RuntimeError(
            f"control_executor must be 'single' or 'multi', got {control_executor!r}")
    if not controller:
        raise RuntimeError('controller launch argument must not be empty')

    pkg_path = get_package_share_directory(pkg_description)
    xacro_file = os.path.join(pkg_path, 'xacro', 'robot.xacro')
    robot_description = xacro.process_file(xacro_file).toxml()
    robot_controllers = PathJoinSubstitution(
        [FindPackageShare(pkg_description), 'config', 'robot_control.yaml']
    )

    if controller == 'ocs2_quadruped_controller':
        rviz_config_file = os.path.join(
            get_package_share_directory('ocs2_quadruped_controller'),
            'config', 'visualize_ocs2.rviz')
    else:
        rviz_config_file = os.path.join(
            pkg_path, 'config', 'visualize_urdf.rviz')

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(use_rviz),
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
                'ignore_timestamp': True,
                'use_sim_time': use_sim_time,
            }
        ],
    )

    # Guide uses the local single-threaded controller_manager runner added in
    # v0.0.2; OCS2/RL keep the stock controller_manager ros2_control_node.
    if controller == 'unitree_guide_controller':
        controller_manager = Node(
            package='unitree_guide_controller',
            executable='quadruped_control_node',
            arguments=['--executor', control_executor],
            parameters=[robot_controllers, {'use_sim_time': use_sim_time}],
            remappings=[('~/robot_description', '/robot_description')],
            output='both',
        )
    else:
        controller_manager = Node(
            package='controller_manager',
            executable='ros2_control_node',
            parameters=[robot_controllers, {'use_sim_time': use_sim_time}],
            remappings=[('~/robot_description', '/robot_description')],
            output='both',
        )

    joint_state_publisher = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
    )

    imu_sensor_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['imu_sensor_broadcaster', '--controller-manager', '/controller_manager'],
    )

    selected_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[controller, '--controller-manager', '/controller_manager'],
    )

    stack = [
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
                on_exit=[selected_controller],
            )
        ),
        rviz,
    ]

    actions = []
    if _is_true(start_sim):
        sim_robot = context.launch_configurations.get('sim_robot', 'go2').strip()
        sim_domain_id = context.launch_configurations.get('sim_domain_id', '1').strip()
        sim_interface = context.launch_configurations.get('sim_interface', 'lo').strip()
        bridge_rate = context.launch_configurations.get('bridge_rate_hz', '500').strip()
        try:
            if int(bridge_rate) <= 0:
                raise ValueError
        except ValueError:
            raise RuntimeError(f'bridge_rate_hz must be a positive integer, got {bridge_rate!r}')
        # The stdlib imu_sensor_broadcaster follows controller_manager.update_rate;
        # the external LowState bridge follows bridge_rate_hz. Warn if a user
        # changes only one of them.
        try:
            with open(os.path.join(pkg_path, 'config', 'robot_control.yaml'),
                      encoding='utf-8') as control_file:
                control_cfg = yaml.safe_load(control_file)
            cm_rate = int(control_cfg['controller_manager']['ros__parameters']['update_rate'])
            if cm_rate != int(bridge_rate):
                get_logger('quadruped_bringup').warning(
                    'bridge_rate_hz=%s differs from controller_manager.update_rate=%d; '
                    'IMU/state topic rate follows controller_manager.update_rate while the '
                    'unitree_mujoco LowState bridge follows bridge_rate_hz.',
                    bridge_rate, cm_rate)
        except Exception as exc:  # malformed/partial config is reported by controller_manager
            get_logger('quadruped_bringup').warning(
                'Could not compare bridge_rate_hz with robot_control.yaml: %s', exc)

        sim_dir, sim_bin = _resolve_simulator()
        if not os.path.isfile(sim_bin) or not os.access(sim_bin, os.X_OK):
            raise RuntimeError(
                f'unitree_mujoco not found at {sim_bin}; run scripts/setup_env.sh '
                f'or pass start_sim:=false if a simulator is already running')
        sim_process = ExecuteProcess(
            cmd=[
                sim_bin,
                '-r', sim_robot,
                '-n', sim_interface,
                '-i', sim_domain_id,
                '--bridge_rate', bridge_rate,
            ],
            cwd=sim_dir,
            output='screen',
        )
        actions.append(sim_process)

        try:
            delay = float(context.launch_configurations.get('sim_startup_delay', '3.0'))
        except ValueError:
            raise RuntimeError('sim_startup_delay must be a number of seconds')
        if delay > 0.0:
            actions.append(TimerAction(period=delay, actions=stack))
        else:
            actions.extend(stack)
    else:
        actions.extend(stack)

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'pkg_description',
            default_value='go2_description',
            description='package for robot description',
        ),
        DeclareLaunchArgument(
            'controller',
            default_value='unitree_guide_controller',
            description='controller plugin name to spawn (unitree_guide_controller, ocs2_quadruped_controller, rl_quadruped_controller)',
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value=_default_use_rviz(),
            description='Start RViz (use_rviz:=false or USE_RVIZ=false for headless runs)',
        ),
        DeclareLaunchArgument(
            'control_executor',
            default_value=_default_control_executor(),
            description='Guide controller_manager executor: single (default) or multi',
        ),
        DeclareLaunchArgument(
            'start_sim',
            default_value='true',
            description='Start the external unitree_mujoco simulator as part of this launch (false = use an already running simulator)',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulated time from /clock instead of wall clock (MuJoCo default: false; Webots launch defaults true)',
        ),
        DeclareLaunchArgument(
            'sim_robot',
            default_value='go2',
            description='unitree_mujoco robot argument (-r); go2 is the validated default',
        ),
        DeclareLaunchArgument(
            'sim_domain_id',
            default_value='1',
            description='Unitree DDS domain id passed to unitree_mujoco (-i)',
        ),
        DeclareLaunchArgument(
            'sim_interface',
            default_value='lo',
            description='Unitree DDS network interface passed to unitree_mujoco (-n)',
        ),
        DeclareLaunchArgument(
            'bridge_rate_hz',
            default_value='500',
            description='unitree_mujoco LowState bridge rate in Hz; keep equal to controller_manager.update_rate (default 500)',
        ),
        DeclareLaunchArgument(
            'sim_startup_delay',
            default_value='3.0',
            description='Seconds to wait after launching the simulator before starting controller managers (default 3.0)',
        ),
        OpaqueFunction(function=launch_setup),
    ])
