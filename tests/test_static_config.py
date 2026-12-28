"""Static / contract tests for the Go2 MuJoCo ROS2 configuration.

These tests do not start a simulator; they validate the xacro model, hardware
interface declarations, controller configuration, launch arguments and the
installed MuJoCo SDK. Run through scripts/run_tests.sh so ROS2 Humble (xacro,
launch, the colcon workspace) is active.
"""
from __future__ import annotations

import ctypes
import os
import re
import subprocess
from pathlib import Path
from xml.etree import ElementTree as ET

import pytest
import xacro
import yaml

REPO_ROOT = Path(__file__).resolve().parents[1]
GO2_DIR = REPO_ROOT / 'descriptions' / 'unitree' / 'go2_description'
XACRO_FILE = GO2_DIR / 'xacro' / 'robot.xacro'
CONTROL_YAML = GO2_DIR / 'config' / 'robot_control.yaml'
HARDWARE_XML = REPO_ROOT / 'hardwares' / 'hardware_unitree_sdk2' / 'HardwareUnitree.xml'
WEBOTS_HARDWARE_XML = REPO_ROOT / 'hardwares' / 'webots_quadruped_hardware' / 'webots_quadruped_hardware.xml'
CONTROLLER_XML = REPO_ROOT / 'controllers' / 'unitree_guide_controller' / 'unitree_guide_controller.xml'
G1_DIR = REPO_ROOT / 'descriptions' / 'unitree' / 'g1_description'
G1_XACRO_FILE = G1_DIR / 'xacro' / 'robot.xacro'
G1_CONTROL_YAML = G1_DIR / 'config' / 'robot_control.yaml'

# v0.0.2 default joint/leg order: FL, FR, RL, RR (config/xacro/controller
# interface order; stock joint_state_broadcaster message order is not ordered).
JOINT_ORDER = ['FL_hip_joint', 'FL_thigh_joint', 'FL_calf_joint',
               'FR_hip_joint', 'FR_thigh_joint', 'FR_calf_joint',
               'RL_hip_joint', 'RL_thigh_joint', 'RL_calf_joint',
               'RR_hip_joint', 'RR_thigh_joint', 'RR_calf_joint']
FEET = ['FL_foot', 'FR_foot', 'RL_foot', 'RR_foot']
COMMAND_TYPES = ['effort', 'position', 'velocity', 'kp', 'kd']
STATE_TYPES = ['effort', 'position', 'velocity']
IMU_INTERFACES = ['orientation.w', 'orientation.x', 'orientation.y', 'orientation.z',
                  'angular_velocity.x', 'angular_velocity.y', 'angular_velocity.z',
                  'linear_acceleration.x', 'linear_acceleration.y', 'linear_acceleration.z']
EXPECTED_CONTROLLERS = {
    'joint_state_broadcaster': 'joint_state_broadcaster/JointStateBroadcaster',
    'imu_sensor_broadcaster': 'imu_sensor_broadcaster/IMUSensorBroadcaster',
    'unitree_guide_controller': 'unitree_guide_controller/UnitreeGuideController',
    'ocs2_quadruped_controller': 'ocs2_quadruped_controller/Ocs2QuadrupedController',
    'rl_quadruped_controller': 'rl_quadruped_controller/LeggedGymController',
}


def local(tag: str) -> str:
    return tag.rsplit('}', 1)[-1]


def child_by_tag(element, name: str):
    for child in element:
        if local(child.tag) == name:
            return child
    raise AssertionError(f'no <{name}> child in <{local(element.tag)}>')


def children_by_tag(element, name: str):
    return [child for child in element if local(child.tag) == name]


def text_of(parent, name: str) -> str:
    return (child_by_tag(parent, name).text or '').strip()


@pytest.fixture(scope='module')
def urdf_xml() -> str:
    return xacro.process_file(str(XACRO_FILE)).toxml()


@pytest.fixture(scope='module')
def urdf_root(urdf_xml: str):
    return ET.fromstring(urdf_xml)


@pytest.fixture(scope='module')
def ros2_control_block(urdf_root):
    blocks = children_by_tag(urdf_root, 'ros2_control')
    assert len(blocks) == 1, 'expected exactly one <ros2_control> block'
    return blocks[0]


@pytest.fixture(scope='module')
def control_cfg() -> dict:
    return yaml.safe_load(CONTROL_YAML.read_text(encoding='utf-8'))


def hardware_joint_interfaces(block):
    result = {}
    for joint in children_by_tag(block, 'joint'):
        result[joint.attrib['name']] = {
            'command': [i.attrib['name'] for i in children_by_tag(joint, 'command_interface')],
            'state': [i.attrib['name'] for i in children_by_tag(joint, 'state_interface')],
        }
    return result


def hardware_sensor_interfaces(block):
    return {
        sensor.attrib['name']: [i.attrib['name'] for i in children_by_tag(sensor, 'state_interface')]
        for sensor in children_by_tag(block, 'sensor')
    }


# ---------------------------------------------------------------------------
# URDF / xacro
# ---------------------------------------------------------------------------
def test_xacro_expands_to_go2_model(urdf_root):
    assert local(urdf_root.tag) == 'robot'
    assert urdf_root.attrib.get('name') == 'go2'

    joints = {j.attrib['name']: j for j in children_by_tag(urdf_root, 'joint')}
    links = {l.attrib['name'] for l in children_by_tag(urdf_root, 'link')}

    assert set(JOINT_ORDER) <= set(joints)
    assert all(joints[name].attrib['type'] == 'revolute' for name in JOINT_ORDER)
    assert set(FEET) <= links
    assert {'base', 'trunk', 'imu_link'} <= links
    # Every foot is attached with a fixed joint (the xacro names it *_foot_fixed).
    for leg in ('FL', 'FR', 'RL', 'RR'):
        assert joints[f'{leg}_foot_fixed'].attrib['type'] == 'fixed'


def test_hardware_block_declares_the_unitree_system(ros2_control_block):
    assert ros2_control_block.attrib['name'] == 'UnitreeSystem'
    assert ros2_control_block.attrib['type'] == 'system'
    hardware = child_by_tag(ros2_control_block, 'hardware')
    assert text_of(hardware, 'plugin') == 'hardware_unitree_sdk2/HardwareUnitree'


def test_urdf_hardware_joint_and_sensor_interfaces(ros2_control_block):
    joint_ifaces = hardware_joint_interfaces(ros2_control_block)
    assert list(joint_ifaces) == JOINT_ORDER
    for joint, ifaces in joint_ifaces.items():
        # The URDF lists position first while the controller config lists effort
        # first; both expose the same interface set.
        assert set(ifaces['command']) == set(COMMAND_TYPES), joint
        assert set(ifaces['state']) == set(STATE_TYPES), joint

    sensors = hardware_sensor_interfaces(ros2_control_block)
    assert sensors['imu_sensor'] == IMU_INTERFACES
    assert sensors['foot_force'] == ['FL', 'FR', 'RL', 'RR']
    assert sensors['odometer'] == ['position.x', 'position.y', 'position.z',
                                   'velocity.x', 'velocity.y', 'velocity.z']


# ---------------------------------------------------------------------------
# Controller manager / controller configuration
# ---------------------------------------------------------------------------
def test_controller_manager_configuration(control_cfg):
    params = control_cfg['controller_manager']['ros__parameters']
    # v0.0.3: all update rates are aligned at 500 Hz; this is also the IMU and
    # joint_state broadcaster publish rate and matches unitree_mujoco's bridge.
    assert params['update_rate'] == 500
    for name, expected_type in EXPECTED_CONTROLLERS.items():
        assert params[name]['type'] == expected_type, name

    rl = control_cfg['rl_quadruped_controller']['ros__parameters']
    assert rl['update_rate'] == 500
    assert rl['observation_rate_hz'] == 500.0
    assert rl['inference_rate_hz'] == 50.0
    assert rl['observation_queue_size'] == 100
    assert rl['inference_backend'] == 'onnx'
    assert rl['inference_model'] == ''
    assert rl['policy_models']['rl']['folder'] == 'walk_natural'
    assert rl['policy_models']['stand']['folder'] == 'stand_up'
    assert 'model_request_topic' not in rl

    # v0.0.4 model manifests: every shipped model declares a 12-joint order that
    # is a permutation of the robot `joints` (so action/obs indices are explicit).
    # v0.0.5: rqt page for manual stand_up / damping / RL (no gamepad).
    rqt_root = REPO_ROOT / 'commands' / 'rqt_rl_fsm_control'
    for rel in (
        'package.xml', 'plugin.xml', 'setup.py', 'README.md',
        'rqt_rl_fsm_control/fsm_control.py',
    ):
        assert (rqt_root / rel).is_file(), f'missing rqt control file: {rel}'
    assert '<rqt_gui plugin="${prefix}/plugin.xml"/>' in (rqt_root / 'package.xml').read_text()
    assert 'rqt_rl_fsm_control.fsm_control.RlFsmControl' in (rqt_root / 'plugin.xml').read_text()
    assert (REPO_ROOT / 'scripts' / 'run_rqt_control.sh').is_file()
    controller_src = (REPO_ROOT / 'controllers' / 'rl_quadruped_controller' / 'src' /
                      'RlQuadrupedController.cpp').read_text()
    assert '/rl_quadruped_controller/fsm_state' in controller_src
    assert '/rl_quadruped_controller/rl_phase' in controller_src
    # v0.0.6: 3-state FSM (PASSIVE / FIXEDDOWN / RL). stand_up is StateRL's
    # internal phase, requested through the StandUp action; no FIXEDSTAND state,
    # no StateFixedStand files in the RL controller.
    rl_root_early = REPO_ROOT / 'controllers' / 'rl_quadruped_controller'
    assert 'FSMStateName::FIXEDSTAND' not in controller_src
    assert not (rl_root_early / 'include' / 'rl_quadruped_controller' / 'FSM' / 'StateFixedStand.h').exists()
    assert not (rl_root_early / 'src' / 'FSM' / 'StateFixedStand.cpp').exists()
    assert (rl_root_early / 'src' / 'FSM' / 'StateRL.cpp').is_file()
    assert 'StateRL' in controller_src and 'StandUp action server' in controller_src
    assert '/rl_quadruped_controller/stand_up' in controller_src
    action_file = REPO_ROOT / 'commands' / 'control_input_msgs' / 'action' / 'StandUp.action'
    assert action_file.is_file()
    action_text = action_file.read_text()
    assert 'bool success' in action_text and 'string phase' in action_text
    assert 'action/StandUp.action' in (REPO_ROOT / 'commands' / 'control_input_msgs' / 'CMakeLists.txt').read_text()
    rqt_src = (rqt_root / 'rqt_rl_fsm_control' / 'fsm_control.py').read_text()
    assert 'from control_input_msgs.action import StandUp' in rqt_src
    assert 'ActionClient' in rqt_src and '/rl_quadruped_controller/stand_up' in rqt_src
    assert '/rl_quadruped_controller/rl_phase' in rqt_src

    # v0.0.5: assets are grouped by inference type under config/{onnx,pytorch,mnn}.
    config_root = GO2_DIR / 'config'
    for backend_dir in ('onnx', 'pytorch', 'mnn'):
        assert (config_root / backend_dir).is_dir(), backend_dir
    for model_id in ('walk_natural', 'himloco', 'legged_gym', 'robot_lab', 'stand_up'):
        manifest = yaml.safe_load(
            (config_root / 'onnx' / model_id / 'config.yaml').read_text())
        assert len(manifest['joint_order']) == 12, model_id
        assert sorted(manifest['joint_order']) == sorted(rl['joints']), model_id
        # ONNX is the default backend; every shipped model has an .onnx file.
        assert list((config_root / 'onnx' / model_id).glob('*.onnx')), model_id
        # TorchScript assets live in a separate pytorch/ directory.
        assert list((config_root / 'pytorch' / model_id).glob('*.pt')), model_id
    # Only himloco is converted to MNN for now.
    assert (config_root / 'mnn' / 'himloco' / 'himloco.mnn').is_file()

    # v0.0.5 getup stand_up deployment manifest: training-side type-major order,
    # controller per-leg FL,FR,RL,RR order, term-major 5x42 history and EMA.
    stand_up = yaml.safe_load(
        (config_root / 'onnx' / 'stand_up' / 'config.yaml').read_text())
    assert stand_up['controller_joint_order'] == rl['joints']
    assert stand_up['joint_order'] == [
        'FL_hip_joint', 'FR_hip_joint', 'RL_hip_joint', 'RR_hip_joint',
        'FL_thigh_joint', 'FR_thigh_joint', 'RL_thigh_joint', 'RR_thigh_joint',
        'FL_calf_joint', 'FR_calf_joint', 'RL_calf_joint', 'RR_calf_joint',
    ]
    assert stand_up['num_observations'] == 42
    assert stand_up['history_order'] == 'term'
    assert stand_up['observations_history'] == [4, 3, 2, 1, 0]
    assert stand_up['action_scale'] == 0.5
    assert stand_up['action_ema_alpha'] == 0.6
    assert stand_up['auto_stand_to_rl'] is True

    # v0.0.8 Go2 natural walk replaces himloco as the main `rl` slot.  It was
    # trained on Go2-Walk-Natural-Proprio (IsaacLab 3.1 / Newton MJWarp); the
    # walk task leaves joint_ordering at the Newton default (per-leg FL,FR,RL,RR
    # order), unlike getup which forces physx joint-type-major order.
    walk = yaml.safe_load(
        (config_root / 'onnx' / 'walk_natural' / 'config.yaml').read_text())
    assert walk['controller_joint_order'] == rl['joints']
    assert walk['joint_order'] == rl['joints']
    assert walk['num_observations'] == 45
    assert walk['observations'] == [
        'ang_vel', 'gravity_vec', 'commands', 'dof_pos', 'dof_vel', 'actions',
    ]
    assert walk['history_order'] == 'term'
    assert walk['observations_history'] == [4, 3, 2, 1, 0]
    assert walk['action_scale'] == 0.25
    assert walk['rl_kp'] == [25] * 12
    assert walk['rl_kd'] == [0.5] * 12
    assert walk['lin_vel_scale'] == 1.0
    assert walk['ang_vel_scale'] == 1.0
    assert walk['dof_pos_scale'] == 1.0
    assert walk['dof_vel_scale'] == 1.0
    assert walk['default_dof_pos'] == [
        0.1, 0.8, -1.5, -0.1, 0.8, -1.5,
        0.1, 0.8, -1.5, -0.1, 0.8, -1.5,
    ]

    # Fall recovery defaults: fall in RL locomotion -> PASSIVE damping ->
    # RL stand_up phase (slot 'stand') -> automatic RL locomotion.
    fall = rl['fall_recovery']
    assert fall['enabled'] is True
    assert fall['gravity_z_threshold'] == -0.5
    assert fall['hold_seconds'] == 0.4
    assert fall['damping_seconds'] == 0.6

    # RL package layout contract (v0.0.3 refactor): all headers belong under
    # include/rl_quadruped_controller (none under src/).
    rl_root = REPO_ROOT / 'controllers' / 'rl_quadruped_controller'
    src_headers = [str(p.relative_to(REPO_ROOT)) for p in (rl_root / 'src').rglob('*')
                   if p.suffix in ('.h', '.hpp')]
    assert not src_headers, f'headers must not live under src/: {src_headers}'
    include_root = rl_root / 'include' / 'rl_quadruped_controller'
    for rel in (
        'RlQuadrupedController.h',
        'FSM/PolicyState.h',
        'FSM/PolicyTransition.h',
        'FSM/StateRL.h',
        'model/PolicyModelConfig.h',
        'model/RLModelManager.h',
        'observation/ProprioceptiveObservation.h',
        'observation/ObservationQueue.h',
    ):
        assert (include_root / rel).is_file(), f'missing public header: {rel}'
    # v0.0.4 removed the legacy estimator/KDL stack.
    for rel in (
        'control/Estimator.h', 'control/LowPassFilter.h',
        'robot/QuadrupedRobot.h', 'robot/RobotLeg.h',
    ):
        assert not (include_root / rel).exists(), f'legacy header still present: {rel}'

    config_root = REPO_ROOT / 'descriptions/unitree/go2_description/config'
    for policy_file in (
        'onnx/walk_natural/walk_natural.onnx',
        'pytorch/walk_natural/walk_natural.pt',
    ):
        assert (config_root / policy_file).is_file(), f'missing walk_natural policy asset: {policy_file}'
    # himloco stays as a legacy/fallback asset used by backend tests; it is no
    # longer referenced by robot_control.yaml's `rl` slot.
    for policy_file in (
        'onnx/himloco/himloco.onnx',
        'pytorch/himloco/himloco.pt',
        'mnn/himloco/himloco.mnn',
    ):
        assert (config_root / policy_file).is_file(), f'missing himloco policy asset: {policy_file}'


def test_unitree_guide_controller_matches_the_hardware_contract(ros2_control_block, control_cfg):
    joints = hardware_joint_interfaces(ros2_control_block)
    sensors = hardware_sensor_interfaces(ros2_control_block)
    params = control_cfg['unitree_guide_controller']['ros__parameters']

    assert params['update_rate'] == 500
    assert params['joints'] == JOINT_ORDER
    assert params['command_interfaces'] == COMMAND_TYPES
    assert params['state_interfaces'] == STATE_TYPES
    assert params['feet_names'] == FEET
    assert params['imu_name'] == 'imu_sensor'
    assert params['base_name'] == 'base'
    assert params['imu_interfaces'] == IMU_INTERFACES

    for joint in JOINT_ORDER:
        for iface in params['command_interfaces']:
            assert iface in joints[joint]['command'], f'{joint}/{iface} not exported'
        for iface in params['state_interfaces']:
            assert iface in joints[joint]['state'], f'{joint}/{iface} not exported'
    for iface in params['imu_interfaces']:
        assert iface in sensors['imu_sensor'], f'imu_sensor/{iface} not exported'

    # down_pos is the FIXEDDOWN target for the 12 joints in controller joint order.
    assert len(params['down_pos']) == 12
    assert all(isinstance(v, (int, float)) for v in params['down_pos'])


def test_imu_broadcaster_configuration(control_cfg):
    params = control_cfg['imu_sensor_broadcaster']['ros__parameters']
    assert params['sensor_name'] == 'imu_sensor'
    assert params['frame_id'] == 'imu_link'


# ---------------------------------------------------------------------------
# Plugin XML
# ---------------------------------------------------------------------------
def test_plugin_descriptions():
    hw_root = ET.parse(HARDWARE_XML).getroot()
    assert local(hw_root.tag) == 'library'
    hw_classes = children_by_tag(hw_root, 'class')
    hw_by_name = {c.attrib['name']: c for c in hw_classes}
    assert set(hw_by_name) == {
        'hardware_unitree_sdk2/HardwareUnitree',
        'hardware_unitree_sdk2/HardwareUnitreeG1',
    }
    hw_class = hw_by_name['hardware_unitree_sdk2/HardwareUnitree']
    assert hw_class.attrib['type'] == 'HardwareUnitree'
    assert hw_class.attrib['base_class_type'] == 'hardware_interface::SystemInterface'
    g1_hw_class = hw_by_name['hardware_unitree_sdk2/HardwareUnitreeG1']
    assert g1_hw_class.attrib['type'] == 'HardwareUnitreeG1'
    assert g1_hw_class.attrib['base_class_type'] == 'hardware_interface::SystemInterface'

    ctrl_root = ET.parse(CONTROLLER_XML).getroot()
    ctrl_class = child_by_tag(ctrl_root, 'class')
    assert ctrl_class.attrib['name'] == 'unitree_guide_controller/UnitreeGuideController'
    assert ctrl_class.attrib['type'] == 'unitree_guide_controller::UnitreeGuideController'
    assert ctrl_class.attrib['base_class_type'] == 'controller_interface::ControllerInterface'

    # Webots hardware plugin: same contract as the MuJoCo hardware, but loaded by
    # webots_ros2_control's Ros2Control driver inside the Webots controller process.
    webots_root = ET.parse(WEBOTS_HARDWARE_XML).getroot()
    webots_class = child_by_tag(webots_root, 'class')
    assert webots_class.attrib['name'] == 'webots_quadruped_hardware/WebotsGo2System'
    assert webots_class.attrib['type'] == 'webots_quadruped_hardware::WebotsGo2System'
    assert webots_class.attrib['base_class_type'] == 'webots_ros2_control::Ros2ControlSystemInterface'

    webots_urdf = ET.fromstring(xacro.process_file(
        str(XACRO_FILE), mappings={'WEBOTS': 'true'}).toxml())
    webots_control = child_by_tag(webots_urdf, 'ros2_control')
    assert webots_control.attrib['name'] == 'WebotsGo2System'
    webots_hardware = child_by_tag(webots_control, 'hardware')
    assert text_of(webots_hardware, 'plugin') == 'webots_quadruped_hardware/WebotsGo2System'
    webots_plugins = children_by_tag(child_by_tag(webots_urdf, 'webots'), 'plugin')
    assert [p.attrib.get('type') for p in webots_plugins] == ['webots_ros2_control::Ros2Control']
    webots_joints = {j.attrib['name']: j for j in children_by_tag(webots_control, 'joint')}
    assert list(webots_joints) == JOINT_ORDER
    for name in JOINT_ORDER:
        assert {i.attrib['name'] for i in children_by_tag(webots_joints[name], 'command_interface')} == set(COMMAND_TYPES)
        assert {i.attrib['name'] for i in children_by_tag(webots_joints[name], 'state_interface')} == set(STATE_TYPES)
    webots_sensors = children_by_tag(webots_control, 'sensor')
    assert [s.attrib['name'] for s in webots_sensors] == ['imu_sensor', 'odometer']
    assert [i.attrib['name'] for i in children_by_tag(webots_sensors[0], 'state_interface')] == IMU_INTERFACES
    assert [i.attrib['name'] for i in children_by_tag(webots_sensors[1], 'state_interface')] == [
        'position.x', 'position.y', 'position.z', 'velocity.x', 'velocity.y', 'velocity.z']

    # The Webots robot base MUST be the physics body. The URDF->proto skeleton used
    # to put Physics on a child `trunk Solid` under a physics-less Robot root; Webots
    # then pins trunk to the static world ("no ancestor Solid has Physics"), so the
    # robot only wiggled its legs in place. Keep Physics/boundingObject on Robot and
    # keep devices/joints as direct children of that Robot body.
    webots_proto = (REPO_ROOT / 'hardwares' / 'webots_quadruped_hardware' / 'protos' / 'Go2.proto.template').read_text()
    assert '\n    physics Physics {' in webots_proto
    assert 'DEF trunk Solid {' not in webots_proto
    assert '      Gyro { name "imu_gyro" }' in webots_proto
    assert '      Accelerometer { name "imu_accel" }' in webots_proto
    assert '      GPS { name "odometer" }' in webots_proto

    webots_cpp = (REPO_ROOT / 'hardwares' / 'webots_quadruped_hardware' / 'src' / 'WebotsGo2System.cpp').read_text()
    for needle in ('#include <webots/gps.h>', 'odometerFieldIndex', 'wb_gps_get_values', 'updateOdometerStates', 'TEMP write'):
        if needle == 'TEMP write':
            assert needle not in webots_cpp, 'temporary debug log left in WebotsGo2System.cpp'
        else:
            assert needle in webots_cpp, f'WebotsGo2System.cpp missing: {needle}'

    webots_launch = (REPO_ROOT / 'hardwares' / 'webots_quadruped_hardware' / 'launch' / 'webots.launch.py').read_text()
    for needle in ('--service-call-timeout', '--switch-timeout', 'odometer_log', '--log-level', 'use_sim_time',
                   'Ros2Supervisor', 'ipc://1234/Ros2Supervisor', "/Ros2Supervisor/clock",
                   "'use_sim_time', default_value='true'", 'use_sim_time:={str(use_sim_time).lower()}'):
        assert needle in webots_launch, f'webots.launch.py missing: {needle}'

    # Time-base contract (v0.0.10): Webots defaults to /clock simulation time via
    # Ros2Supervisor; MuJoCo defaults to wall clock. Policy sampling and the
    # controller/action timers follow the controller timestamp, not steady_clock.
    mujoco_launch = (REPO_ROOT / 'libraries' / 'quadruped_bringup' / 'launch' / 'mujoco.launch.py').read_text()
    for needle in ("'use_sim_time'", "default_value='false'", "'use_sim_time': use_sim_time"):
        assert needle in mujoco_launch, f'mujoco.launch.py missing: {needle}'
    policy_state_cpp = (REPO_ROOT / 'controllers' / 'rl_quadruped_controller' / 'src' / 'FSM' / 'PolicyState.cpp').read_text()
    controller_cpp = (REPO_ROOT / 'controllers' / 'rl_quadruped_controller' / 'src' / 'RlQuadrupedController.cpp').read_text()
    for source, name in ((policy_state_cpp, 'PolicyState.cpp'), (controller_cpp, 'RlQuadrupedController.cpp')):
        assert 'steady_clock' not in source, f'{name} still schedules on wall clock'
    for needle in ('next_sample_time_', 'maybeLogStats(const rclcpp::Time& now)'):
        assert needle in policy_state_cpp, f'PolicyState.cpp missing controller-time sampling: {needle}'
    assert 'samplerLoop' not in policy_state_cpp, 'wall-clock sampler thread must stay removed'
    assert 'publishStandupFeedback(const rclcpp::Time& now)' in controller_cpp
    assert 'std::chrono::steady_clock' not in (REPO_ROOT / 'controllers' / 'rl_quadruped_controller' / 'include' / 'rl_quadruped_controller' / 'RlQuadrupedController.h').read_text()

    webots_smoke = (REPO_ROOT / 'scripts' / 'run_webots_smoke.sh').read_text()
    for needle in ('odometer_log:=true', 'webots_control_probe.py', 'WEBOTS_WALK_OK', '--walk-seconds 8.0',
                   'WEBOTS_USE_SIM_TIME', 'use_sim_time:=${WEBOTS_USE_SIM_TIME}'):
        assert needle in webots_smoke, f'run_webots_smoke.sh missing: {needle}'
    ps5_wrapper = (REPO_ROOT / 'scripts' / 'run_ps5_joystick.sh').read_text()
    assert 'use_sim_time:=${WEBOTS_USE_SIM_TIME}' in ps5_wrapper
    webots_probe = (REPO_ROOT / 'scripts' / 'tools' / 'webots_control_probe.py').read_text()
    for needle in ('/imu_sensor_broadcaster/imu', 'body_x', 'min_distance'):
        assert needle in webots_probe, f'webots_control_probe.py missing: {needle}'
    assert (REPO_ROOT / 'scripts' / 'run_webots.sh').is_file()

    # The Webots 3D Viewpoint used to point away from the origin (3D view showed
    # only the sky while the Go2 existed in the scene tree). Keep it aimed at the
    # robot and following 'go2' so it stays in view while walking.
    webots_world = (REPO_ROOT / 'hardwares' / 'webots_quadruped_hardware' / 'worlds' / 'go2_webots.wbt').read_text()
    assert 'orientation -0.15900199 0.06586078 0.98507905 2.36676820' in webots_world
    assert 'follow "go2"' in webots_world
    assert 'orientation 0.1 -0.97 -0.22 5.38' not in webots_world

    # The v0.0.10 README embeds the recorded Webots + PS5 control demo (GIF preview -> MP4).
    v010 = REPO_ROOT / 'docs' / 'validation' / 'v0.0.10'
    assert (v010 / 'webots_ps5_control_preview.gif').is_file()
    assert (v010 / 'webots_ps5_control_demo.mp4').is_file()
    assert 'docs/validation/v0.0.10/webots_ps5_control_preview.gif' in (REPO_ROOT / 'README.md').read_text()


G1_JOINT_NAMES = [
    'left_hip_pitch_joint', 'left_hip_roll_joint', 'left_hip_yaw_joint',
    'left_knee_joint', 'left_ankle_pitch_joint', 'left_ankle_roll_joint',
    'right_hip_pitch_joint', 'right_hip_roll_joint', 'right_hip_yaw_joint',
    'right_knee_joint', 'right_ankle_pitch_joint', 'right_ankle_roll_joint',
    'waist_yaw_joint', 'waist_roll_joint', 'waist_pitch_joint',
    'left_shoulder_pitch_joint', 'left_shoulder_roll_joint',
    'left_shoulder_yaw_joint', 'left_elbow_joint', 'left_wrist_roll_joint',
    'left_wrist_pitch_joint', 'left_wrist_yaw_joint',
    'right_shoulder_pitch_joint', 'right_shoulder_roll_joint',
    'right_shoulder_yaw_joint', 'right_elbow_joint', 'right_wrist_roll_joint',
    'right_wrist_pitch_joint', 'right_wrist_yaw_joint',
]


def test_g1_passive_description_contract():
    """G1 is a passive-only 29-DoF bringup: static description + config contract."""
    g1_root = ET.fromstring(xacro.process_file(str(G1_XACRO_FILE)).toxml())
    g1_controls = children_by_tag(g1_root, 'ros2_control')
    assert len(g1_controls) == 1
    g1_control = g1_controls[0]
    assert g1_control.attrib['name'] == 'G1System'
    g1_hardware = child_by_tag(g1_control, 'hardware')
    assert text_of(g1_hardware, 'plugin') == 'hardware_unitree_sdk2/HardwareUnitreeG1'
    assert [p.attrib['name'] for p in children_by_tag(g1_hardware, 'param')] == ['network_interface']

    g1_joints = children_by_tag(g1_control, 'joint')
    assert [j.attrib['name'] for j in g1_joints] == G1_JOINT_NAMES
    for joint in g1_joints:
        assert {i.attrib['name'] for i in children_by_tag(joint, 'command_interface')} == set(COMMAND_TYPES)
        assert {i.attrib['name'] for i in children_by_tag(joint, 'state_interface')} == set(STATE_TYPES)
    g1_sensors = children_by_tag(g1_control, 'sensor')
    assert [s.attrib['name'] for s in g1_sensors] == ['imu_sensor']
    assert [i.attrib['name'] for i in children_by_tag(g1_sensors[0], 'state_interface')] == IMU_INTERFACES

    # The 29 revolute URDF joints must match the exposed controller order.
    urdf_revolute = [j.attrib['name'] for j in children_by_tag(g1_root, 'joint')
                     if j.attrib.get('type') == 'revolute']
    assert urdf_revolute == G1_JOINT_NAMES

    cfg = yaml.safe_load(G1_CONTROL_YAML.read_text())
    params = cfg['rl_quadruped_controller']['ros__parameters']
    assert params['passive_only'] is True
    assert params['robot_pkg'] == 'g1_description'
    assert params['joints'] == G1_JOINT_NAMES
    assert 'policy_models' not in params
    assert 'stand_pos' not in params and 'down_pos' not in params
    assert params['imu_name'] == 'imu_sensor'
    assert params['imu_interfaces'] == IMU_INTERFACES
    cm = cfg['controller_manager']['ros__parameters']
    assert cm['joint_state_broadcaster']['type'] == 'joint_state_broadcaster/JointStateBroadcaster'
    assert cm['imu_sensor_broadcaster']['type'] == 'imu_sensor_broadcaster/IMUSensorBroadcaster'
    assert cm['rl_quadruped_controller']['type'] == 'rl_quadruped_controller/LeggedGymController'
    assert cfg['imu_sensor_broadcaster']['ros__parameters']['frame_id'] == 'pelvis'


def test_unified_control_input_contract():
    """`/control_input` = Header(stamp) + FSM command + standard body-frame Twist.

    vx=linear.x (forward), vy=linear.y (left), rz=angular.z (CCW/left); no legacy
    lx/ly/rx/ry fields or sign-flipping map remain in the active control path.
    """
    msg = (REPO_ROOT / 'commands' / 'control_input_msgs' / 'msg' / 'Inputs.msg').read_text()
    fields = [line.strip() for line in msg.splitlines()
              if line.strip() and not line.strip().startswith('#')]
    assert fields == [
        'std_msgs/Header header',
        'uint8 command',
        'geometry_msgs/Twist twist',
    ]
    assert not re.search(r'^\s*float32\s+(lx|ly|rx|ry)\b', msg, re.M)

    cmake = (REPO_ROOT / 'commands' / 'control_input_msgs' / 'CMakeLists.txt').read_text()
    pkg = (REPO_ROOT / 'commands' / 'control_input_msgs' / 'package.xml').read_text()
    for dep in ('std_msgs', 'geometry_msgs'):
        assert f'find_package({dep} REQUIRED)' in cmake
        assert f'<depend>{dep}</depend>' in pkg
    assert 'DEPENDENCIES action_msgs std_msgs geometry_msgs' in cmake

    # RL observation commands come straight from the body twist, with no axis flips.
    policy_src = (REPO_ROOT / 'controllers' / 'rl_quadruped_controller' / 'src' / 'FSM' / 'PolicyState.cpp').read_text()
    for expr in ('twist.linear.x', 'twist.linear.y', 'twist.angular.z'):
        assert expr in policy_src
    assert 'x=ly' not in policy_src
    assert '-ctrl_interfaces_.control_inputs_.lx' not in policy_src

    # Every producer fills the timestamp and publishes through the Twist fields.
    producer_files = [
        REPO_ROOT / 'commands/rqt_rl_fsm_control/rqt_rl_fsm_control/fsm_control.py',
        REPO_ROOT / 'commands/keyboard_input/src/KeyboardInput.cpp',
        REPO_ROOT / 'commands/joystick_input/src/JoystickInput.cpp',
        REPO_ROOT / 'commands/unitree_joystick_input/src/JoystickInput.cpp',
        REPO_ROOT / 'scripts/tools/rl_pipeline_probe.py',
        REPO_ROOT / 'scripts/tools/random_pose_standup_demo.py',
        REPO_ROOT / 'scripts/verify_mujoco_sim.py',
        REPO_ROOT / 'tests/harness.py',
    ]
    for path in producer_files:
        src = path.read_text()
        assert 'header.stamp' in src, f'{path.name}: missing header.stamp'
        assert 'header.frame_id' in src, f'{path.name}: missing header.frame_id'
        for legacy in ('msg.lx', 'msg.ly', 'msg.rx', 'inputs_.lx', 'inputs_.ly', 'inputs_.rx'):
            assert legacy not in src, f'{path.name}: legacy field {legacy} remains'
        assert 'twist' in src, f'{path.name}: missing twist fields'

    rqt = producer_files[0].read_text()
    for expr in ('msg.twist.linear.x', 'msg.twist.linear.y', 'msg.twist.angular.z'):
        assert expr in rqt
    assert '_vx' in rqt and '_vy' in rqt and '_rz' in rqt

    probe = (REPO_ROOT / 'scripts/tools/rl_pipeline_probe.py').read_text()
    assert 'send_for(6.0, 0, vx=0.5)' in probe
    assert 'send_for(6.0, 0, ly=' not in probe


def test_ps5_control_contract():
    """PS5 DualSense -> Windows HID bridge -> WSL UDP node -> unified /control_input.

    L2+Cross(X) is a state-aware stand/down toggle (PASSIVE/FIXEDDOWN -> StandUp Action;
    RL -> FIXEDDOWN command=2); sticks map to standard body vx/vy/rz.
    """
    node_path = REPO_ROOT / 'scripts' / 'tools' / 'ps5_control_node.py'
    bridge_path = REPO_ROOT / 'scripts' / 'ps5_bridge_windows.py'
    doc_path = REPO_ROOT / 'docs' / 'joystick' / 'ps5_joystick_contol.md'
    assert (REPO_ROOT / 'docs' / 'joystick' / 'README.md').is_file()
    assert node_path.is_file() and bridge_path.is_file() and doc_path.is_file()
    assert (REPO_ROOT / 'scripts' / 'run_ps5_control.sh').is_file()
    assert (REPO_ROOT / 'scripts' / 'run_ps5_bridge_windows.cmd').is_file()
    onecmd_path = REPO_ROOT / 'scripts' / 'run_ps5_joystick.sh'
    assert onecmd_path.is_file()
    onecmd = onecmd_path.read_text()
    for needle in ('--no-stack', '--no-bridge', '--rviz', '--webots', '--webots-gui', '--webots-headless',
                   'mujoco.launch.py', 'webots_quadruped_hardware webots.launch.py',
                   'StandUp action server ready', 'run_ps5_control.sh',
                   'ps5_bridge_windows.py', 'WSL_IP', 'cleanup'):
        assert needle in onecmd, f'run_ps5_joystick.sh missing: {needle}'
    doc = doc_path.read_text()
    assert 'run_ps5_joystick.sh' in doc and '--no-stack' in doc and '--no-bridge' in doc

    node = node_path.read_text()
    for needle in (
        "DEFAULT_UDP_PORT = 39876",
        "BUTTON_SQUARE = 0x10",
        "BUTTON_CROSS = 0x20",
        "BUTTON_CIRCLE = 0x40",
        "BUTTON_TRIANGLE = 0x80",
        "BUTTON_HIGH_L2 = 0x04",
        "StandUp.Goal()",
        "/rl_quadruped_controller/stand_up",
        "/control_input",
        "from std_msgs.msg import String",
        "/rl_quadruped_controller/fsm_state",
        "/rl_quadruped_controller/rl_phase",
        "DurabilityPolicy.TRANSIENT_LOCAL",
        "L2+X -> StandUp Action goal",
        "L2+X in RL%s -> FIXEDDOWN (command=2, down)",
        "if fsm_state in ('passive', 'fixed down'):",
        "elif fsm_state == 'rl':",
        "L2+O -> PASSIVE (command=1)",
        "L2+Square -> FIXEDDOWN (command=2)",
        "vx = ly * self.vx_max",
        "vy = -lx * self.vy_max",
        "rz = -rx * self.rz_max",
        "msg.twist.linear.x = float(vx)",
        "msg.twist.angular.z = float(rz)",
    ):
        assert needle in node, f'PS5 node missing: {needle}'

    bridge = bridge_path.read_text()
    for needle in (
        "setupapi",
        "HidD_GetPreparsedData",
        "default=0x054C",
        "default=0x0CE6",
        "data[0] != 0x01",
        "buttons_low = data[8]",
        "buttons_high = data[9]",
        "buttons_misc = data[10]",
        "Cross(X)",
        "default=39876",
    ):
        assert needle in bridge, f'PS5 bridge missing: {needle}'

    assert 'docs/joystick/ps5_joystick_contol.md' in (REPO_ROOT / 'commands' / 'README.md').read_text()
    assert 'docs/joystick/ps5_joystick_contol.md' in (REPO_ROOT / 'README.md').read_text()


# ---------------------------------------------------------------------------
# Launch arguments
# ---------------------------------------------------------------------------
def _show_launch_args(extra_env=None, package='unitree_guide_controller') -> str:
    env = os.environ.copy()
    env.pop('USE_RVIZ', None)
    env.pop('CONTROL_EXECUTOR', None)
    if extra_env:
        env.update(extra_env)
    proc = subprocess.run(
        ['ros2', 'launch', package, 'mujoco.launch.py', '--show-args'],
        cwd=str(REPO_ROOT), env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        text=True, timeout=30)
    assert proc.returncode == 0, proc.stdout
    return re.sub(r'\x1b\[[0-9;]*m', '', proc.stdout)


def _arg_default(show_args: str, name: str) -> str:
    match = re.search(
        rf"'{re.escape(name)}':.*?\(default: '([^']+)'\)", show_args, re.DOTALL)
    assert match, f'launch argument {name} not found in:\n{show_args}'
    return match.group(1)


def test_launch_arguments_default_to_rviz_and_go2():
    show = _show_launch_args()
    assert _arg_default(show, 'pkg_description') == 'go2_description'
    assert _arg_default(show, 'use_rviz') == 'true'
    assert _arg_default(show, 'control_executor') == 'single'
    assert _arg_default(show, 'controller') == 'unitree_guide_controller'
    # v0.0.3: one command starts simulator + controller; 500 Hz bridge default.
    assert _arg_default(show, 'start_sim') == 'true'
    assert _arg_default(show, 'bridge_rate_hz') == '500'
    # MuJoCo defaults to wall clock; Webots launch defaults to /clock sim time.
    assert _arg_default(show, 'use_sim_time') == 'false'

    # The RL wrapper is the same shared bringup, selecting its own plugin.
    show_rl = _show_launch_args(package='rl_quadruped_controller')
    assert _arg_default(show_rl, 'controller') == 'rl_quadruped_controller'
    assert _arg_default(show_rl, 'start_sim') == 'true'
    assert _arg_default(show_rl, 'bridge_rate_hz') == '500'
    assert _arg_default(show_rl, 'use_sim_time') == 'false'


@pytest.mark.parametrize('value', ['0', 'false', 'no', 'off', 'FALSE'])
def test_use_rviz_env_disables_rviz_default(value):
    show = _show_launch_args({'USE_RVIZ': value})
    assert _arg_default(show, 'use_rviz') == 'false'


def test_control_executor_env_override():
    show = _show_launch_args({'CONTROL_EXECUTOR': 'multi'})
    assert _arg_default(show, 'control_executor') == 'multi'


# ---------------------------------------------------------------------------
# Installed MuJoCo SDK / external configuration
# ---------------------------------------------------------------------------
def test_installed_mujoco_is_4_2_0():
    try:
        lib = ctypes.CDLL('libmujoco.so')
    except OSError as exc:
        pytest.fail(f'cannot load libmujoco.so from the active environment: {exc}')
    lib.mj_versionString.restype = ctypes.c_char_p
    version = lib.mj_versionString().decode()
    assert version == '4.2.0', f'expected MuJoCo 4.2.0, loaded {version}'


def test_unitree_mujoco_go2_config(control_cfg):
    deps = Path(os.environ.get('QUADRUPED_DEPS_ROOT', Path.home() / 'quadruped_deps'))
    cfg_path = deps / 'unitree_mujoco' / 'simulate' / 'config.yaml'
    if not cfg_path.exists():
        pytest.skip(f'{cfg_path} not present (run scripts/setup_env.sh first)')
    cfg = yaml.safe_load(cfg_path.read_text(encoding='utf-8'))
    assert cfg['robot'] == 'go2'
    assert cfg['robot_scene'] == 'scene.xml'
    assert cfg['domain_id'] == 1
    assert cfg['interface'] == 'lo'
    assert cfg['use_joystick'] == 0
    # v0.0.3: simulator LowState/IMU bridge rate is explicit and matches the
    # controller_manager update rate that drives imu_sensor_broadcaster.
    assert cfg['bridge_rate_hz'] == 500
    assert (cfg['bridge_rate_hz'] ==
            control_cfg['controller_manager']['ros__parameters']['update_rate'])


def test_unitree_mujoco_4_2_0_patch_is_applied():
    deps = Path(os.environ.get('QUADRUPED_DEPS_ROOT', Path.home() / 'quadruped_deps'))
    src = deps / 'unitree_mujoco'
    patch = REPO_ROOT / 'scripts' / 'patches' / 'unitree_mujoco_mujoco_4.2.0.patch'
    if not (src / '.git').exists():
        pytest.skip(f'{src} not present (run scripts/setup_env.sh first)')
    assert patch.exists() and patch.stat().st_size > 0
    proc = subprocess.run(
        ['git', '-C', str(src), 'apply', '--reverse', '--check', str(patch)],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    assert proc.returncode == 0, (
        'the 4.2.0 unitree_mujoco patch is not applied cleanly in '
        f'{src}:\n{proc.stdout}')

    bridge_patch = REPO_ROOT / 'scripts' / 'patches' / 'unitree_mujoco_bridge_rate.patch'
    assert bridge_patch.exists() and bridge_patch.stat().st_size > 0
    proc = subprocess.run(
        ['git', '-C', str(src), 'apply', '--reverse', '--check', str(bridge_patch)],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    assert proc.returncode == 0, (
        'the v0.0.3 unitree_mujoco bridge-rate patch is not applied cleanly in '
        f'{src}:\n{proc.stdout}')
