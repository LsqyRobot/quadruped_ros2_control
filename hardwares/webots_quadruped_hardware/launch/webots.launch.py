"""Headless/GUI Webots bring-up for the Go2 ros2_control stack.

This launch runs Webots R2025a on the same machine (Linux/WSL2), attaches the
webots_ros2_driver external controller to the Go2 robot, and uses the
webots_ros2_control::Ros2Control plugin to host a controller_manager with our
webots_quadruped_hardware/WebotsGo2System hardware interface.

The URDF is generated from go2_description with WEBOTS=true (plugin
webots_quadruped_hardware/WebotsGo2System); the PROTO template receives the
absolute go2_description mesh directory at launch time. No ROS topics are used
between the controller and Webots: ros2_control runs in-process in the Webots
controller and talks to motors/sensors through the Webots C API.
"""
import os
import shutil
import tempfile

import xacro

from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _default_webots_bin():
    found = shutil.which('webots')
    if found:
        return found
    candidate = '/usr/local/webots/webots'
    return candidate if os.path.isfile(candidate) else 'webots'


def _prepare_runtime(pkg_description, runtime_dir, use_sim_time=True):
    """Write robot URDF + mesh-resolved PROTO + world into a runtime directory."""
    os.makedirs(runtime_dir, exist_ok=True)
    xacro_file = os.path.join(
        get_package_share_directory(pkg_description), 'xacro', 'robot.xacro')
    robot_description = xacro.process_file(xacro_file, mappings={'WEBOTS': 'true'}).toxml()
    if 'webots_ros2_control::Ros2Control' not in robot_description:
        raise RuntimeError(
            'WEBOTS=true xacro expand did not produce the webots_ros2_control plugin; '
            'rebuild/reinstall go2_description and check xacro/webots_control.xacro')
    urdf_path = os.path.join(runtime_dir, 'robot_description.urdf')
    with open(urdf_path, 'w', encoding='utf-8') as f:
        f.write(robot_description)

    go2_share = get_package_share_directory('go2_description')
    mesh_dir = os.path.join(go2_share, 'meshes')
    pkg_share = get_package_share_directory('webots_quadruped_hardware')
    with open(os.path.join(pkg_share, 'protos', 'Go2.proto.template'), encoding='utf-8') as f:
        proto = f.read()
    if '@GO2_MESH_DIR@' not in proto:
        raise RuntimeError('Go2.proto.template has no @GO2_MESH_DIR@ placeholder')
    proto = proto.replace('@GO2_MESH_DIR@', mesh_dir)
    with open(os.path.join(runtime_dir, 'Go2.proto'), 'w', encoding='utf-8') as f:
        f.write(proto)
    world_path = os.path.join(runtime_dir, 'go2_webots.wbt')
    shutil.copy2(
        os.path.join(pkg_share, 'worlds', 'go2_webots.wbt'),
        world_path)
    if use_sim_time:
        # webots_ros2_driver's Ros2Supervisor publishes /clock from Webots
        # simulation time. Our launch invokes Webots directly (IPC, not the
        # Windows/TCP WebotsLauncher), so append the supervisor robot here.
        with open(world_path, 'a', encoding='utf-8') as f:
            f.write('\nRobot {\n  name "Ros2Supervisor"\n  controller "<extern>"\n  supervisor TRUE\n}\n')
    return urdf_path, world_path


def launch_setup(context, *args, **kwargs):
    pkg_description = context.launch_configurations['pkg_description'].strip()
    controller = context.launch_configurations['controller'].strip()
    webots_bin = context.launch_configurations['webots_bin'].strip()
    mode = context.launch_configurations['mode'].strip()
    gui = context.launch_configurations['gui'].strip().lower() in ('1', 'true', 'yes', 'on')
    odometer_log = context.launch_configurations['odometer_log'].strip().lower() in ('1', 'true', 'yes', 'on')
    use_sim_time = context.launch_configurations['use_sim_time'].strip().lower() in ('1', 'true', 'yes', 'on')
    runtime_dir = context.launch_configurations['runtime_dir'].strip()

    urdf_path, world_path = _prepare_runtime(pkg_description, runtime_dir, use_sim_time)

    driver_share = get_package_share_directory('webots_ros2_driver')
    controller_entry = os.path.join(driver_share, 'scripts', 'webots-controller')
    driver_prefix = get_package_prefix('webots_ros2_driver')
    robot_control_yaml = os.path.join(
        get_package_share_directory(pkg_description), 'config', 'robot_control.yaml')

    webots_cmd = [
        webots_bin,
        '--batch',
        f'--mode={mode}',
        '--stdout',
        '--stderr',
    ]
    if not gui:
        webots_cmd.append('--no-rendering')
    webots_cmd.append(world_path)
    webots = ExecuteProcess(
        cmd=webots_cmd,
        cwd=runtime_dir,
        output='screen',
        additional_env={
            'WEBOTS_HOME': os.path.dirname(os.path.realpath(webots_bin)),
            'DISPLAY': os.environ.get('DISPLAY', ':0'),
        },
    )

    # Local Linux Webots: use IPC (Webots and the external controller are on the
    # same host). webots_ros2_driver's own helper assumes Windows Webots over TCP
    # on WSL, so this launch invokes webots-controller directly with --protocol=ipc.
    driver_cmd = [
        controller_entry,
        '--robot-name=go2',
        '--protocol=ipc',
        'ros2',
        '--ros-args',
        '-p', f'robot_description:={urdf_path}',
        '-p', f'use_sim_time:={str(use_sim_time).lower()}',
        '-p', 'set_robot_state_publisher:=false',
        '--params-file', robot_control_yaml,
    ]
    if odometer_log:
        # Opt-in debug trace from WebotsGo2System (world-frame GPS position/velocity).
        driver_cmd += ['--log-level', 'webots_quadruped_hardware:=debug']
    driver = ExecuteProcess(
        cmd=driver_cmd,
        output='screen',
        additional_env={'WEBOTS_HOME': driver_prefix},
    )

    # Standard Webots Ros2Supervisor: publishes /clock with Webots simulation
    # time. Needed when use_sim_time=true; it connects to the supervisor Robot
    # appended by _prepare_runtime using the same IPC port as the Go2 robot.
    supervisor = None
    if use_sim_time:
        supervisor = Node(
            package='webots_ros2_driver',
            executable='ros2_supervisor.py',
            namespace='Ros2Supervisor',
            remappings=[('/Ros2Supervisor/clock', '/clock')],
            output='screen',
            additional_env={
                'WEBOTS_CONTROLLER_URL': 'ipc://1234/Ros2Supervisor',
                'WEBOTS_HOME': driver_prefix,
            },
        )

    def spawner(controller_name):
        return Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                controller_name,
                '--controller-manager', '/controller_manager',
                # The Webots driver hosts controller_manager in-process. On WSL2,
                # FastDDS discovery can be slow after a stack restart; the default
                # 10 s service-call timeout made spawner give up before the manager
                # answered. Wait generously for the service and each switch.
                '--controller-manager-timeout', '120',
                '--service-call-timeout', '60',
                '--switch-timeout', '30',
            ],
            output='screen',
        )

    jsb = spawner('joint_state_broadcaster')
    imu = spawner('imu_sensor_broadcaster')
    selected = spawner(controller) if controller else None
    actions = [webots, driver]
    if supervisor is not None:
        actions.append(supervisor)
    actions.append(TimerAction(period=3.0, actions=[jsb]))
    actions.append(RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=jsb,
            on_exit=[imu],
        )))
    if selected is not None:
        actions.append(RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=imu,
                on_exit=[selected],
            )))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'pkg_description', default_value='go2_description',
            description='Robot description package with xacro/webots_control.xacro'),
        DeclareLaunchArgument(
            'controller', default_value='rl_quadruped_controller',
            description='Controller to spawn after the broadcasters (empty = none)'),
        DeclareLaunchArgument(
            'gui', default_value='false',
            description='Show the Webots GUI (true) or run --no-rendering (false, default)'),
        DeclareLaunchArgument(
            'mode', default_value='realtime',
            description='Webots simulation mode: realtime | fast | pause'),
        DeclareLaunchArgument(
            'odometer_log', default_value='false',
            description='Log Webots GPS base odometer at 1 Hz (debug, used by smoke)'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='Use Webots /clock simulation time via Ros2Supervisor (default true); false = wall clock'),
        DeclareLaunchArgument(
            'webots_bin', default_value=_default_webots_bin(),
            description='Path to the local Webots executable'),
        DeclareLaunchArgument(
            'runtime_dir', default_value='/tmp/quadruped_webots_go2',
            description='Single-instance directory for generated URDF/PROTO/world'),
        OpaqueFunction(function=launch_setup),
    ])
