"""End-to-end pytest cases for the v0.0.2 Go2 MuJoCo stack.

These cases use a single session-scoped `stack` fixture (see conftest.py):
MuJoCo 4.2.0 + ros2_control + unitree_guide_controller, headless (no RViz),
on an isolated ROS2 domain chosen by scripts/run_tests.sh.

Coverage:
  * startup / MuJoCo 4.2.0 verification / interface liveness
  * PASSIVE -> FIXEDDOWN -> FIXEDSTAND
  * FREE STAND height/pitch/roll/yaw control
  * SWING TEST front-right leg control
  * BALANCE TEST body control
  * TROTTING forward / backward / both lateral directions / both yaw directions
  * recovery back to FIXEDSTAND after every mode
"""
from __future__ import annotations

import json
import math
import os
import subprocess
from pathlib import Path

import pytest
import yaml

from tests.harness import (JOINT_ORDER, MujocoStack, normalize_angle, quat_to_rpy)

pytestmark = pytest.mark.integration

REPO_ROOT = Path(__file__).resolve().parents[1]
GO2_CONFIG = REPO_ROOT / 'descriptions' / 'unitree' / 'go2_description' / 'config' / 'robot_control.yaml'
STAND_TARGETS = {'hip': 0.0, 'thigh': 0.67, 'calf': -1.30}


def _load_guide_params():
    cfg = yaml.safe_load(GO2_CONFIG.read_text(encoding='utf-8'))
    return cfg['unitree_guide_controller']['ros__parameters']


def _down_targets():
    params = _load_guide_params()
    return dict(zip(params['joints'], params['down_pos']))


def _assert_stand_posture(snap: dict, label: str = 'stand'):
    q = snap['q']
    problems = []
    for leg in ('FL', 'FR', 'RL', 'RR'):
        for suffix, target in (('hip', STAND_TARGETS['hip']),
                               ('thigh', STAND_TARGETS['thigh']),
                               ('calf', STAND_TARGETS['calf'])):
            name = f'{leg}_{suffix}_joint'
            actual = q.get(name, float('nan'))
            tolerance = 0.30
            if not math.isfinite(actual) or abs(actual - target) > tolerance:
                problems.append(f'{name}={actual:+.3f} target={target:+.2f}')
    assert not problems, f'{label}: posture outside tolerance: ' + ', '.join(problems)


def _assert_upright(snap: dict, label: str = 'pose', limit: float = 0.25):
    assert abs(snap['roll']) < limit and abs(snap['pitch']) < limit, (
        f'{label}: tilted roll={snap["roll"]:+.3f}, pitch={snap["pitch"]:+.3f}')


def _with_odom(stack: MujocoStack, seconds: float = 0.8):
    snap = stack.snapshot()
    snap['z'] = stack.odometry(seconds)[2]
    return snap


def _assert_stand(stack: MujocoStack, label: str = 'fixed stand'):
    snap = _with_odom(stack, 0.7)
    _assert_stand_posture(snap, label)
    _assert_upright(snap, label)
    assert snap['z'] > 0.30, f'{label}: base too low ({snap["z"]:.3f} m)'
    assert snap['avg_abs_qdot'] < 0.30, (
        f'{label}: joints still moving (mean |qdot|={snap["avg_abs_qdot"]:.3f})')
    return snap


def _body_displacement(p0, p1, yaw0: float):
    dx = p1[0] - p0[0]
    dy = p1[1] - p0[1]
    dxb = math.cos(yaw0) * dx + math.sin(yaw0) * dy
    dyb = -math.sin(yaw0) * dx + math.cos(yaw0) * dy
    return dxb, dyb


def _max_joint_delta(q0: dict, q1: dict, names=None):
    names = names or JOINT_ORDER
    return max(abs(q1[n] - q0[n]) for n in names)


# ---------------------------------------------------------------------------
# Startup and liveness
# ---------------------------------------------------------------------------
def test_01_startup_mujoco_4_2_0_and_ros_graph(stack: MujocoStack):
    sim_log = stack.sim_log.read_text(encoding='utf-8', errors='replace')
    ctrl_log = stack.ctrl_log.read_text(encoding='utf-8', errors='replace')

    assert 'MuJoCo version 4.2.0' in sim_log, 'simulator did not start with MuJoCo 4.2.0'
    assert 'MuJoCo version 3.3.3' not in sim_log
    assert 'Mujoco data is prepared' in sim_log
    assert stack.sim_proc.poll() is None, 'unitree_mujoco exited during startup'

    assert 'Received robot description file.' in ctrl_log
    assert 'network_interface: lo, domain: 1' in ctrl_log
    assert "Successful initialization of hardware 'UnitreeSystem'" in ctrl_log
    executor_class = ('SingleThreadedExecutor' if stack.control_executor == 'single'
                      else 'MultiThreadedExecutor')
    assert f'Controller manager executor: {stack.control_executor} ({executor_class})' in ctrl_log
    assert 'rviz2' not in ctrl_log, 'use_rviz:=false must not start RViz'
    assert 'UnitreeSystem' in stack.startup_hardware_text
    assert 'active' in stack.startup_hardware_text
    assert all(f'{name}' in stack.startup_controllers_text for name in
               ('joint_state_broadcaster', 'imu_sensor_broadcaster',
                'unitree_guide_controller'))
    assert stack.initial_state == 'passive'
    # The controller must receive joint interfaces in FL, FR, RL, RR order.
    # (stock joint_state_broadcaster publishes /joint_states from an
    # unordered_map, so message name order is not guaranteed; values are by name.)
    expected_order = ' '.join(JOINT_ORDER)
    assert f'Joint state interface order: {expected_order}' in ctrl_log
    assert f'Joint command interface order: {expected_order}' in ctrl_log

    # The live executable must actually be linked against libmujoco 4.2.0.
    deps = Path(os.environ.get('QUADRUPED_DEPS_ROOT', Path.home() / 'quadruped_deps'))
    sim_bin = deps / 'unitree_mujoco' / 'simulate' / 'build' / 'unitree_mujoco'
    assert sim_bin.exists(), f'missing simulator binary: {sim_bin}'
    ldd = subprocess.run(['ldd', str(sim_bin)], stdout=subprocess.PIPE,
                         stderr=subprocess.STDOUT, text=True, timeout=10)
    assert 'not found' not in ldd.stdout, ldd.stdout
    assert 'libmujoco.so.4.2.0' in ldd.stdout, ldd.stdout
    assert '/usr/local/lib/libmujoco' not in ldd.stdout, 'must not load stale /usr/local MuJoCo'

    # State topics are live and publish at the expected rate.
    stack.reset_stats()
    stack.send_for(1.0, 0)
    st = stack.stats()
    assert st['js_msgs'] > 20 and st['js_rate_hz'] > 20.0, st
    assert st['imu_msgs'] > 20 and st['imu_rate_hz'] > 20.0, st
    _assert_upright(_with_odom(stack, 0.5), 'startup-passive')


# ---------------------------------------------------------------------------
# PASSIVE -> FIXEDDOWN -> FIXEDSTAND
# ---------------------------------------------------------------------------
def test_02_passive_to_fixed_down_to_stand(stack: MujocoStack):
    stack.ensure_passive()
    assert stack.state() == 'passive'
    # Allow the unpowered robot to finish collapsing from FIXEDSTAND before
    # measuring the passive pose (ensure_passive returns on the state edge).
    stack.send_for(2.0, 0)
    passive_pose = _with_odom(stack, 0.7)
    assert passive_pose['z'] < 0.25, f'PASSIVE should be low; got {passive_pose["z"]:.3f} m'
    assert passive_pose['avg_abs_qdot'] < 0.30
    _assert_upright(passive_pose, 'passive')

    before = len(stack.transitions())
    stack.publish_until_state(2, 'fixed down')
    stack.send_for(2.5, 0)
    down = stack.snapshot()
    down_odom = stack.odometry(0.7)
    assert stack.state() == 'fixed down'
    down_targets = _down_targets()
    errors = {n: down['q'][n] - down_targets[n] for n in JOINT_ORDER}
    assert max(abs(v) for v in errors.values()) < 0.25, (
        'FIXEDDOWN posture not reached: ' + ', '.join(
            f'{n}={errors[n]:+.2f}' for n in JOINT_ORDER))
    assert down_odom[2] > 0.25 or down_odom[2] > passive_pose['z']

    stack.publish_until_state(2, 'fixed stand')
    stack.send_for(2.8, 0)
    stack.send_for(0.2, 0)
    assert stack.state() == 'fixed stand'
    stand = _assert_stand(stack)
    assert stand['z'] > passive_pose['z'] + 0.15, (
        f'stand height {stand["z"]:.3f} should exceed passive {passive_pose["z"]:.3f}')

    new_transitions = stack.transitions()[before:]
    assert new_transitions == [('passive', 'fixed down'), ('fixed down', 'fixed stand')], (
        f'unexpected transitions: {new_transitions}')
    assert 'FATAL' not in stack.log_text()


# ---------------------------------------------------------------------------
# FREE STAND
# ---------------------------------------------------------------------------
def test_03_free_stand_height_pitch_roll_yaw(stack: MujocoStack):
    stack.ensure_fixed_stand()
    _assert_stand(stack, 'pre-free-stand')
    stack.publish_until_state(3, 'free stand')
    stack.send_for(0.8, 0)
    assert stack.state() == 'free stand'

    base = _with_odom(stack, 0.7)
    _assert_upright(base, 'free-stand base')
    assert base['z'] > 0.30, base['z']

    # Height: positive vz (twist.linear.z) raises the body, negative lowers it.
    stack.send_for(1.2, 0, vz=0.3)
    z_up = stack.odometry(0.7)[2]
    stack.send_for(1.2, 0, vz=-0.3)
    z_down = stack.odometry(0.7)[2]
    assert z_up > base['z'] + 0.01, f'height up {z_up:.3f} vs {base["z"]:.3f}'
    assert z_down < z_up - 0.02, f'height down {z_down:.3f} vs up {z_up:.3f}'

    # Pitch: twist.angular.y drives body pitch (FreeStand debug target).
    stack.send_for(1.1, 0, pitch=0.35)
    plus = stack.snapshot()
    stack.send_for(1.1, 0, pitch=-0.35)
    minus = stack.snapshot()
    assert plus['pitch'] > base['pitch'] + 0.02, (plus['pitch'], base['pitch'])
    assert minus['pitch'] < base['pitch'] - 0.02, (minus['pitch'], base['pitch'])
    _assert_upright(plus, 'free pitch+')
    _assert_upright(minus, 'free pitch-')

    # Roll: twist.angular.x changes body roll (FreeStand debug target).
    stack.send_for(1.1, 0, roll=0.35)
    rolled = stack.snapshot()
    _assert_upright(rolled, 'free roll')
    assert abs(rolled['roll'] - base['roll']) > 0.03, (rolled['roll'], base['roll'])

    # Yaw: rz changes body yaw (positive = CCW/left).
    yaw_before = rolled['yaw']
    stack.send_for(1.2, 0, rz=0.35)
    yawed = stack.snapshot()
    dyaw = normalize_angle(yawed['yaw'] - yaw_before)
    assert abs(dyaw) > 0.03, f'free-stand yaw did not respond ({dyaw:+.3f} rad)'
    assert stack.state() == 'free stand'
    assert stack.odometry(0.5)[2] > 0.30, 'body should remain supported during free-stand inputs'

    stack.return_to_fixed_stand()
    assert stack.state() == 'fixed stand'
    _assert_stand(stack, 'post-free-stand')


# ---------------------------------------------------------------------------
# SWING TEST
# ---------------------------------------------------------------------------
def test_04_swing_test_front_right_leg(stack: MujocoStack):
    stack.ensure_fixed_stand()
    stack.publish_until_state(5, 'swing test')
    stack.send_for(0.8, 0)
    assert stack.state() == 'swing test'
    base = stack.snapshot()
    _assert_upright(base, 'swing base')

    # vx moves FR foot forward/back: FR thigh/calf should move, other legs stay put.
    stack.send_for(2.0, 0, vx=1.0)
    moved = stack.snapshot()
    _assert_upright(moved, 'swing vx')
    assert abs(moved['q']['FR_thigh_joint'] - base['q']['FR_thigh_joint']) > 0.08, (
        moved['q']['FR_thigh_joint'], base['q']['FR_thigh_joint'])
    other_legs = [n for n in JOINT_ORDER if not n.startswith('FR_')]
    assert _max_joint_delta(base['q'], moved['q'], other_legs) < 0.08, (
        'swing vx moved non-FR legs too')
    assert stack.state() == 'swing test'

    # vy moves the FR foot laterally: FR hip must change.
    prev = moved['q']
    stack.send_for(2.0, 0, vy=1.0)
    moved = stack.snapshot()
    assert abs(moved['q']['FR_hip_joint'] - prev['FR_hip_joint']) > 0.08, (
        moved['q']['FR_hip_joint'], prev['FR_hip_joint'])
    assert _max_joint_delta(prev, moved['q'], other_legs) < 0.08
    _assert_upright(moved, 'swing vy')

    # vz raises/lowers the FR foot: FR calf/thigh change from the previous pose.
    prev = moved['q']
    stack.send_for(2.0, 0, vz=1.0)
    moved = stack.snapshot()
    assert abs(moved['q']['FR_calf_joint'] - prev['FR_calf_joint']) > 0.10 or \
           abs(moved['q']['FR_thigh_joint'] - prev['FR_thigh_joint']) > 0.08, (
        moved['q']['FR_calf_joint'], prev['FR_calf_joint'])
    assert _max_joint_delta(prev, moved['q'], other_legs) < 0.08
    _assert_upright(moved, 'swing vz')
    assert stack.state() == 'swing test'

    stack.return_to_fixed_stand()
    assert stack.state() == 'fixed stand'
    _assert_stand(stack, 'post-swing-test')


# ---------------------------------------------------------------------------
# BALANCE TEST
# ---------------------------------------------------------------------------
def test_05_balance_test_body_control(stack: MujocoStack):
    stack.ensure_fixed_stand()
    stack.publish_until_state(6, 'balance test')
    stack.send_for(0.8, 0)
    assert stack.state() == 'balance test'
    base = _with_odom(stack, 0.6)
    _assert_upright(base, 'balance base')

    # Shift target body pose forward/back, then sideways, then height; the
    # balance controller must keep the robot upright and responsive.
    stack.send_for(1.2, 0, vx=0.6)
    fwd = stack.snapshot()
    _assert_upright(fwd, 'balance vx')
    assert _max_joint_delta(base['q'], fwd['q']) > 0.08, 'balance vx produced no joint response'
    assert stack.state() == 'balance test'

    stack.send_for(1.2, 0, vy=0.6)
    side = stack.snapshot()
    _assert_upright(side, 'balance vy')
    assert _max_joint_delta(fwd['q'], side['q']) > 0.06, 'balance vy produced no joint response'

    stack.send_for(1.2, 0, vz=0.6)
    height = stack.snapshot()
    _assert_upright(height, 'balance vz')
    assert _max_joint_delta(side['q'], height['q']) > 0.06, 'balance vz produced no joint response'

    z = stack.odometry(0.6)[2]
    assert z > 0.30, f'balance test should stay upright, z={z:.3f}'
    assert stack.state() == 'balance test'
    stack.return_to_fixed_stand()
    assert stack.state() == 'fixed stand'
    _assert_stand(stack, 'post-balance-test')


# ---------------------------------------------------------------------------
# TROTTING: forward / backward / lateral / yaw
# ---------------------------------------------------------------------------
def _start_trot(stack: MujocoStack):
    before = stack.odometry(0.7)
    snap0 = stack.snapshot()
    stack.publish_until_state(4, 'trotting')
    # Measure only the commanded gait, not the FIXEDSTAND -> TROTTING ramp.
    stack.reset_stats()
    return before, snap0


def _finish_trot(stack: MujocoStack, before, snap0, st, label: str):
    stack.send_for(0.8, 0)
    after = stack.odometry(0.8)
    snap = stack.snapshot()
    assert stack.state() == 'trotting'
    _assert_upright(snap, label)
    assert after[2] > 0.30, f'{label}: base height {after[2]:.3f} m'
    dxb, dyb = _body_displacement(before, after, snap0['yaw'])
    record = {
        'label': label,
        'before_xyz': list(before),
        'after_xyz': list(after),
        'dx_body': dxb,
        'dy_body': dyb,
        'yaw_start': snap0['yaw'],
        'yaw_end': snap['yaw'],
        'roll': snap['roll'],
        'pitch': snap['pitch'],
        'z': after[2],
        'avg_abs_qdot': st['avg_abs_qdot'],
        'avg_gyro_z': st['avg_gyro_z'],
    }
    with (stack.artifacts / 'measurements.jsonl').open('a', encoding='utf-8') as fh:
        fh.write(json.dumps(record) + '\n')
    stack.return_to_fixed_stand()
    assert stack.state() == 'fixed stand'
    _assert_stand(stack, label + ' -> fixed stand')
    return after, snap, dxb, dyb, st


def test_06_trotting_forward(stack: MujocoStack):
    # Start each direction from a pristine MuJoCo/controller state.
    stack.restart()
    stack.ensure_fixed_stand()
    before, snap0 = _start_trot(stack)
    stack.send_for(3.0, 0, vx=0.25)
    st = stack.stats()
    after, snap, dxb, dyb, st = _finish_trot(stack, before, snap0, st, 'trotting forward')
    assert st['avg_abs_qdot'] > 0.5, f'forward trot qdot mean={st["avg_abs_qdot"]:.3f}'
    assert dxb > 0.18, f'forward displacement dx_body={dxb:+.3f} m, dy={dyb:+.3f} m'
    assert abs(dyb) < 0.15, f'unexpected lateral drift in forward trot: dy={dyb:+.3f} m'


def test_07_trotting_backward(stack: MujocoStack):
    # Start each direction from a pristine MuJoCo/controller state.
    stack.restart()
    stack.ensure_fixed_stand()
    before, snap0 = _start_trot(stack)
    stack.send_for(3.0, 0, vx=-0.25)
    st = stack.stats()
    after, snap, dxb, dyb, st = _finish_trot(stack, before, snap0, st, 'trotting backward')
    assert st['avg_abs_qdot'] > 0.5, f'backward trot qdot mean={st["avg_abs_qdot"]:.3f}'
    assert dxb < -0.18, f'backward displacement dx_body={dxb:+.3f} m, dy={dyb:+.3f} m'


@pytest.mark.parametrize('vy, expected_sign', [(0.35, 1), (-0.35, -1)],
                         ids=['left', 'right'])
def test_08_trotting_lateral(stack: MujocoStack, vy, expected_sign):
    # Start each direction from a pristine MuJoCo/controller state.
    stack.restart()
    stack.ensure_fixed_stand()
    before, snap0 = _start_trot(stack)
    # Moderate lateral command: the v0.0.1 gait is sensitive to long/high-speed
    # lateral and yaw bursts, so the regression test stays in the verified safe
    # envelope while still covering both directions (see todo.md for the limit).
    stack.send_for(1.8, 0, vy=vy)
    st = stack.stats()
    after, snap, dxb, dyb, st = _finish_trot(stack, before, snap0, st, f'trotting lateral vy={vy}')
    assert st['avg_abs_qdot'] > 0.35, f'lateral trot qdot mean={st["avg_abs_qdot"]:.3f}'
    assert expected_sign * dyb > 0.10, (
        f'lateral vy={vy:+.2f} displacement: dx_body={dxb:+.3f}, dy_body={dyb:+.3f} m; '
        f'yaw {snap0["yaw"]:+.3f}->{snap["yaw"]:+.3f}, roll={snap["roll"]:+.3f}, '
        f'pitch={snap["pitch"]:+.3f}')
    assert abs(dxb) < 0.20, (
        f'unexpected forward drift in lateral trot: dx={dxb:+.3f} m, dy={dyb:+.3f}; '
        f'yaw {snap0["yaw"]:+.3f}->{snap["yaw"]:+.3f}, roll={snap["roll"]:+.3f}, '
        f'pitch={snap["pitch"]:+.3f}, before={before}, after={after}')


@pytest.mark.parametrize('rz, expected_sign', [(0.45, 1), (-0.45, -1)],
                         ids=['left', 'right'])
def test_09_trotting_yaw(stack: MujocoStack, rz, expected_sign):
    # Start each direction from a pristine MuJoCo/controller state.
    stack.restart()
    stack.ensure_fixed_stand()
    before, snap0 = _start_trot(stack)
    # |rz| must exceed ~0.4 to leave the gait dead-band (|d_yaw_cmd| > 0.20),
    # hence 0.45 is the smallest useful yaw command. Use a 1.2 s burst: long
    # yaw commands (2 s+) were unstable in some runs (tracked in todo.md).
    stack.send_for(1.2, 0, rz=rz)
    st = stack.stats()
    moving = stack.snapshot()
    dyaw = normalize_angle(moving['yaw'] - snap0['yaw'])
    after, snap, dxb, dyb, st = _finish_trot(stack, before, snap0, st, f'trotting yaw rz={rz}')
    # Mean yaw rate while the commanded turn is active must have the expected sign.
    assert expected_sign * st['avg_gyro_z'] > 0.02, (
        f'yaw rz={rz:+.2f}: mean gyro z={st["avg_gyro_z"]:+.3f} rad/s; '
        f'yaw {snap0["yaw"]:+.3f} -> {moving["yaw"]:+.3f} -> {snap["yaw"]:+.3f}')
    assert expected_sign * dyaw > 0.02, (
        f'yaw rz={rz:+.2f} did not turn in the expected direction: '
        f'{snap0["yaw"]:+.3f} -> {moving["yaw"]:+.3f} (delta {dyaw:+.3f} rad)')
    assert st['avg_abs_qdot'] > 0.4, f'yaw trot qdot mean={st["avg_abs_qdot"]:.3f}'
