"""Reusable harness for the v0.0.3 MuJoCo integration tests.

The harness owns:
  * the unitree_mujoco process (started via scripts/run_mujoco.sh)
  * the ROS2 control stack (started via scripts/run_control.sh use_rviz:=false)
  * a read-only rt/sportmodestate probe for base odometry
  * a small /control_input publisher + joint_state/IMU sampler

Use scripts/run_tests.sh (it sources ROS2 and selects an isolated ROS domain).
"""
from __future__ import annotations

import math
import os
import re
import shutil
import signal
import subprocess
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
ARTIFACT_DIR = REPO_ROOT / 'build' / 'test_v003'
EXPECTED_MUJOCO_VERSION = '4.2.0'
CONTROLLERS = (
    'joint_state_broadcaster',
    'imu_sensor_broadcaster',
    'unitree_guide_controller',
)
JOINT_ORDER = ['FL_hip_joint', 'FL_thigh_joint', 'FL_calf_joint',
               'FR_hip_joint', 'FR_thigh_joint', 'FR_calf_joint',
               'RL_hip_joint', 'RL_thigh_joint', 'RL_calf_joint',
               'RR_hip_joint', 'RR_thigh_joint', 'RR_calf_joint']
ANSI_RE = re.compile(r'\x1b\[[0-9;]*m')
ODOM_RE = re.compile(
    r'pos=\[([+-]?\d+(?:\.\d+)?),\s*([+-]?\d+(?:\.\d+)?),\s*([+-]?\d+(?:\.\d+)?)\]')
SWITCH_RE = re.compile(r'Switched from (.+?) to ([^\r\n]+)')


def strip_ansi(text: str) -> str:
    return ANSI_RE.sub('', text)


def tail(path: Path, lines: int = 30) -> str:
    try:
        return '\n'.join(path.read_text(encoding='utf-8', errors='replace').splitlines()[-lines:])
    except OSError:
        return ''


def wait_file_contains(path: Path, needles, timeout: float, proc=None) -> str:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        text = path.read_text(encoding='utf-8', errors='replace') if path.exists() else ''
        if all(n in text for n in needles):
            return text
        if proc is not None and proc.poll() is not None:
            raise RuntimeError(f'process exited early (rc={proc.returncode}); log tail:\n{tail(path)}')
        time.sleep(0.2)
    raise RuntimeError(f'timeout waiting for {needles}; log tail:\n{tail(path)}')


def stop_group(proc, sig, wait_seconds: float = 8.0) -> None:
    """Stop a process started with start_new_session=True, including children."""
    if proc is None:
        return
    if proc.poll() is None:
        try:
            os.killpg(proc.pid, sig)
        except ProcessLookupError:
            pass
        try:
            proc.wait(timeout=wait_seconds)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                pass
    try:
        os.killpg(proc.pid, 0)
    except (ProcessLookupError, PermissionError):
        return
    try:
        os.killpg(proc.pid, signal.SIGTERM)
        time.sleep(1.0)
        os.killpg(proc.pid, signal.SIGKILL)
    except (ProcessLookupError, PermissionError):
        pass


def controllers_list_text() -> str:
    try:
        proc = subprocess.run(
            ['ros2', 'control', 'list_controllers'],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=12)
    except subprocess.TimeoutExpired:
        return ''
    return strip_ansi(proc.stdout or '')


def controllers_active(text: str) -> bool:
    return all(
        re.search(rf'^\s*{re.escape(name)}\s+\S+\s+active\s*$', text, re.MULTILINE)
        for name in CONTROLLERS
    )


def build_probe() -> Path:
    src = REPO_ROOT / 'scripts' / 'tools' / 'sportmode_probe'
    build = ARTIFACT_DIR / 'sportmode_probe_build'
    log = ARTIFACT_DIR / 'probe_build.log'
    toolchain = REPO_ROOT / 'build' / 'conan' / 'conan_toolchain.cmake'
    cmake_args = ['cmake', '-S', str(src), '-B', str(build),
                  '-DCMAKE_BUILD_TYPE=Release']
    if toolchain.exists():
        cmake_args.append(f'-DCMAKE_TOOLCHAIN_FILE={toolchain}')
    else:
        sdk_prefix = os.environ.get('UNITREE_SDK2_PREFIX', '/opt/unitree_robotics')
        cmake_args.append(f'-DCMAKE_PREFIX_PATH={sdk_prefix}')
    cfg = subprocess.run(
        cmake_args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    bld = subprocess.run(
        ['cmake', '--build', str(build), '--target', 'sportmode_probe', '-j4'],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    log.write_text(cfg.stdout + '\n' + bld.stdout, encoding='utf-8')
    binary = build / 'sportmode_probe'
    if cfg.returncode != 0 or bld.returncode != 0 or not binary.exists():
        raise RuntimeError(f'could not build odometry probe; see {log}')
    return binary


def quat_to_rpy(q):
    roll = math.atan2(2.0 * (q.w * q.x + q.y * q.z),
                      1.0 - 2.0 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                     1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    return roll, pitch, yaw


def normalize_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


class MujocoStack:
    """Start/manage MuJoCo + ROS2 stack for one pytest session."""

    def __init__(self, artifacts: Path | None = None, control_executor: str = 'single'):
        if control_executor not in ('single', 'multi'):
            raise ValueError(f'control_executor must be single or multi, got {control_executor!r}')
        self.artifacts = Path(artifacts or ARTIFACT_DIR)
        self.control_executor = control_executor
        self.sim_log = self.artifacts / 'mujoco.log'
        self.ctrl_log = self.artifacts / 'control.log'
        self.sim_proc = None
        self.ctrl_proc = None
        self._sim_fh = None
        self._ctrl_fh = None
        self.probe: Path | None = None
        self.node = None
        self._rclpy = None
        self.js = None
        self.imu = None
        self.js_total = 0
        self.imu_total = 0
        self.initial_state = None
        self.startup_controllers_text = ''
        self.startup_hardware_text = ''
        self.mujoco_version_string = ''
        self.run_index = 0
        self._reset_stats()

    # ---------- lifecycle ----------
    def start(self, clean_artifacts: bool = True) -> 'MujocoStack':
        self._rclpy = __import__('rclpy', fromlist=['rclpy'])
        if os.environ.get('ROS_DISTRO') != 'humble':
            raise RuntimeError('ROS2 Humble is not active; run this through scripts/run_tests.sh')
        if not os.environ.get('DISPLAY'):
            raise RuntimeError('DISPLAY is not set; MuJoCo needs WSLg or another X server')
        stale = subprocess.run(['pgrep', '-x', 'unitree_mujoco'],
                               stdout=subprocess.PIPE, text=True)
        if stale.returncode == 0:
            raise RuntimeError(
                'another unitree_mujoco is already running (Unitree DDS domain 1 is fixed); '
                'stop it before running the integration tests.')
        if clean_artifacts:
            self.run_index = 0
            if self.artifacts.exists():
                shutil.rmtree(self.artifacts)
        self.run_index += 1
        self.artifacts.mkdir(parents=True, exist_ok=True)
        if self.run_index == 1:
            self.sim_log = self.artifacts / 'mujoco.log'
            self.ctrl_log = self.artifacts / 'control.log'
        else:
            # Keep the evidence of every stack incarnation when a test restarts
            # the simulator/controller (e.g. for an independent trot direction).
            self.sim_log = self.artifacts / f'mujoco_run{self.run_index}.log'
            self.ctrl_log = self.artifacts / f'control_run{self.run_index}.log'

        self.probe = build_probe()
        env = os.environ.copy()
        env['PYTHONUNBUFFERED'] = '1'

        self._sim_fh = self.sim_log.open('w', encoding='utf-8', errors='replace')
        self.sim_proc = subprocess.Popen(
            ['bash', str(REPO_ROOT / 'scripts' / 'run_mujoco.sh')],
            cwd=str(REPO_ROOT), env=env, stdin=subprocess.DEVNULL,
            stdout=self._sim_fh, stderr=subprocess.STDOUT, start_new_session=True)
        wait_file_contains(self.sim_log, [f'MuJoCo version {EXPECTED_MUJOCO_VERSION}',
                                          'Mujoco data is prepared'], 30, self.sim_proc)

        self._ctrl_fh = self.ctrl_log.open('w', encoding='utf-8', errors='replace')
        self.ctrl_proc = subprocess.Popen(
            ['bash', str(REPO_ROOT / 'scripts' / 'run_control.sh'), 'use_rviz:=false',
             'start_sim:=false', f'control_executor:={self.control_executor}'],
            cwd=str(REPO_ROOT), env=env, stdin=subprocess.DEVNULL,
            stdout=self._ctrl_fh, stderr=subprocess.STDOUT, start_new_session=True)

        deadline = time.monotonic() + 55
        status = ''
        while time.monotonic() < deadline:
            if self.ctrl_proc.poll() is not None:
                raise RuntimeError(f'ros2 launch exited early; log tail:\n{tail(self.ctrl_log)}')
            status = controllers_list_text()
            if controllers_active(status):
                break
            time.sleep(1.0)
        else:
            raise RuntimeError(f'controllers did not become active; last status:\n{status}\n'
                               f'log tail:\n{tail(self.ctrl_log)}')
        self.startup_controllers_text = status
        self.startup_hardware_text = strip_ansi(subprocess.run(
            ['ros2', 'control', 'list_hardware_components'],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=12).stdout or '')

        # start sampling
        from rclpy.node import Node
        from sensor_msgs.msg import Imu, JointState
        from control_input_msgs.msg import Inputs
        self._Inputs = Inputs
        self._rclpy.init()
        self.node = Node('v002_test_driver')
        self.pub = self.node.create_publisher(Inputs, '/control_input', 10)
        self.msg = Inputs()
        self.js = None
        self.imu = None
        self.js_total = 0
        self.imu_total = 0
        self._reset_stats()
        self.node.create_subscription(JointState, '/joint_states', self._on_js, 50)
        self.node.create_subscription(Imu, '/imu_sensor_broadcaster/imu', self._on_imu, 50)
        self._wait_for_topics(15)
        self.initial_state = self.state()
        return self

    def restart(self) -> 'MujocoStack':
        """Stop and relaunch MuJoCo + the controllers to get a clean physical state.

        Used by the trot-direction tests: the v0.0.1 gait controller can be
        sensitive to the exact state after previous movements, so each
        direction starts from a pristine simulator/controller session.
        Logs are kept per incarnation (mujoco_runN.log / control_runN.log).
        """
        self.stop()
        return self.start(clean_artifacts=False)

    def _wait_for_topics(self, timeout: float) -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self._spin(0.05)
            if self.js is not None and self.imu is not None:
                return
        raise RuntimeError('timeout waiting for /joint_states and /imu_sensor_broadcaster/imu')

    def stop(self) -> None:
        if self.node is not None:
            try:
                self.node.destroy_node()
            except Exception:
                pass
            self.node = None
        if self._rclpy is not None:
            try:
                if self._rclpy.ok():
                    self._rclpy.shutdown()
            except Exception:
                pass
        stop_group(self.ctrl_proc, signal.SIGINT, 10)
        stop_group(self.sim_proc, signal.SIGTERM, 6)
        for fh in (self._ctrl_fh, self._sim_fh):
            try:
                if fh is not None:
                    fh.close()
            except Exception:
                pass
        self._ctrl_fh = self._sim_fh = None

    # ---------- telemetry ----------
    def _on_js(self, msg) -> None:
        self.js = msg
        self.js_total += 1
        self._phase_js += 1
        vel = list(msg.velocity)
        if vel:
            self._qdot_acc += sum(abs(v) for v in vel) / len(vel)
            self._qdot_n += 1

    def _on_imu(self, msg) -> None:
        self.imu = msg
        self.imu_total += 1
        self._phase_imu += 1
        self._gyro_z_acc += msg.angular_velocity.z
        self._gyro_z_n += 1

    def _reset_stats(self) -> None:
        self._phase_js = 0
        self._phase_imu = 0
        self._qdot_acc = 0.0
        self._qdot_n = 0
        self._gyro_z_acc = 0.0
        self._gyro_z_n = 0
        self._phase_start = time.monotonic()

    def reset_stats(self) -> None:
        self._reset_stats()

    def stats(self) -> dict:
        elapsed = max(1e-6, time.monotonic() - self._phase_start)
        return {
            'elapsed': elapsed,
            'js_msgs': self._phase_js,
            'imu_msgs': self._phase_imu,
            'avg_abs_qdot': self._qdot_acc / self._qdot_n if self._qdot_n else 0.0,
            'avg_gyro_z': self._gyro_z_acc / self._gyro_z_n if self._gyro_z_n else 0.0,
            'js_rate_hz': self._phase_js / elapsed,
            'imu_rate_hz': self._phase_imu / elapsed,
        }

    def _spin(self, timeout: float = 0.02) -> None:
        if self.node is not None:
            self._rclpy.spin_once(self.node, timeout_sec=timeout)

    def _publish(self, command=0, vx=0.0, vy=0.0, vz=0.0, roll=0.0, pitch=0.0, rz=0.0) -> None:
        """Publish a unified Inputs message: Header(stamp) + command + body Twist.

        vx=forward, vy=left, vz=up, rz=yaw CCW/left. roll/pitch are only the
        guide FreeStand debug targets (twist.angular.x / angular.y).
        """
        self.msg.header.stamp = self.node.get_clock().now().to_msg()
        self.msg.header.frame_id = 'base'
        self.msg.command = command
        twist = self.msg.twist
        twist.linear.x = vx
        twist.linear.y = vy
        twist.linear.z = vz
        twist.angular.x = roll
        twist.angular.y = pitch
        twist.angular.z = rz
        self.pub.publish(self.msg)

    def send_for(self, seconds: float, command=0, vx=0.0, vy=0.0, vz=0.0,
                 roll=0.0, pitch=0.0, rz=0.0, rate: float = 50.0) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self._publish(command, vx, vy, vz, roll, pitch, rz)
            self._spin(0.005)
            time.sleep(1.0 / rate)

    def snapshot(self) -> dict:
        self._spin(0.01)
        q = dict(zip(self.js.name, self.js.position))
        qdot = list(self.js.velocity)
        roll, pitch, yaw = quat_to_rpy(self.imu.orientation)
        return {
            'q': q,
            'qdot': qdot,
            'avg_abs_qdot': sum(abs(v) for v in qdot) / max(1, len(qdot)),
            'roll': roll,
            'pitch': pitch,
            'yaw': yaw,
            'quat': self.imu.orientation,
            'gyro': self.imu.angular_velocity,
            'z': None,
        }

    def odometry(self, seconds: float = 0.8):
        assert self.probe is not None
        proc = subprocess.run([str(self.probe), str(seconds), '1', 'lo'],
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                              text=True, timeout=seconds + 10)
        matches = ODOM_RE.findall(proc.stdout)
        if proc.returncode != 0 or not matches:
            raise RuntimeError(f'odometry probe failed (rc={proc.returncode}):\n{proc.stdout}')
        return tuple(float(v) for v in matches[-1])

    # ---------- FSM helpers ----------
    def log_text(self) -> str:
        return self.ctrl_log.read_text(encoding='utf-8', errors='replace') if self.ctrl_log.exists() else ''

    def transitions(self):
        return [(m.group(1).strip(), m.group(2).strip()) for m in SWITCH_RE.finditer(self.log_text())]

    def state(self) -> str:
        tr = self.transitions()
        return tr[-1][1] if tr else 'passive'

    def wait_for_state(self, target: str, timeout: float = 8.0) -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self._spin(0.02)
            if self.state() == target:
                return
            time.sleep(0.02)
        raise AssertionError(f'timeout waiting for FSM state {target!r}; current={self.state()!r}; '
                             f'recent transitions={self.transitions()[-5:]}')

    def publish_until_state(self, command: int, target: str, timeout: float = 8.0) -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self._publish(command)
            self._spin(0.005)
            if self.state() == target:
                self.send_for(0.15, 0)
                return
            time.sleep(0.02)
        raise AssertionError(f'timeout publishing command={command} until state={target!r}; '
                             f'current={self.state()!r}; recent={self.transitions()[-5:]}')

    def ensure_passive(self, timeout: float = 8.0) -> None:
        if self.state() == 'passive':
            return
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self._publish(1)
            self._spin(0.005)
            if self.state() == 'passive':
                self.send_for(0.25, 0)
                return
            time.sleep(0.02)
        raise AssertionError(f'could not return to passive from {self.state()!r}')

    def ensure_fixed_stand(self, timeout: float = 15.0) -> None:
        if self.state() == 'fixed stand':
            self.send_for(0.2, 0)
            return
        self.ensure_passive()
        self.publish_until_state(2, 'fixed down', timeout=6)
        self.send_for(2.5, 0)                 # wait for the 1.8 s down ramp
        self.publish_until_state(2, 'fixed stand', timeout=6)
        self.send_for(2.8, 0)                 # wait for the 1.8 s stand ramp
        self.send_for(0.2, 0)

    def return_to_fixed_stand(self) -> None:
        if self.state() == 'fixed stand':
            return
        self.publish_until_state(2, 'fixed stand', timeout=8)
        self.send_for(2.8, 0)
        self.send_for(0.2, 0)
