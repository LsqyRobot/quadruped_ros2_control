#!/usr/bin/env python3
"""End-to-end v0.0.3 MuJoCo smoke test for the Go2 ROS2 control stack.

It starts unitree_mujoco and `unitree_guide_controller` headlessly, drives the
FSM from PASSIVE -> FIXEDDOWN -> FIXEDSTAND -> TROTTING -> FIXEDSTAND, and
checks the ROS2 topics, FSM transition log and (read-only) rt/sportmodestate
base odometry. Run through scripts/verify_mujoco_sim.sh so ROS2 Humble, the
workspace and the required environment are loaded.

This is intentionally an integration check, not a replacement for observing
the MuJoCo viewer. It never sends anything to the simulator except normal
control_input messages through the controller stack.
"""
import argparse
import json
import math
import os
import re
import shutil
import signal
import yaml
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
ANSI_RE = re.compile(r'\x1b\[[0-9;]*m')
EXPECTED_CONTROLLERS = (
    'joint_state_broadcaster',
    'imu_sensor_broadcaster',
    'unitree_guide_controller',
)


def log(message):
    print(f'[verify] {message}', flush=True)


def strip_ansi(text):
    return ANSI_RE.sub('', text)


def tail(path, lines=30):
    try:
        content = Path(path).read_text(encoding='utf-8', errors='replace').splitlines()
    except OSError:
        return ''
    return '\n'.join(content[-lines:])


def wait_for_text(path, needles, timeout, proc=None):
    """Wait until every needle is present in the file; fail early if proc dies."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        text = Path(path).read_text(encoding='utf-8', errors='replace') if Path(path).exists() else ''
        if all(n in text for n in needles):
            return text
        if proc is not None and proc.poll() is not None:
            raise RuntimeError(
                f'process exited early (rc={proc.returncode}) while waiting for {needles}; '
                f'log tail:\n{tail(path)}')
        time.sleep(0.25)
    raise RuntimeError(f'timeout waiting for {needles}; log tail:\n{tail(path)}')


def list_controllers_text():
    try:
        proc = subprocess.run(
            ['ros2', 'control', 'list_controllers'],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=12)
    except subprocess.TimeoutExpired:
        return ''
    return strip_ansi(proc.stdout or "")


def all_controllers_active(text):
    return all(
        re.search(rf'^\s*{re.escape(name)}\s+\S+\s+active\s*$', text, re.MULTILINE)
        for name in EXPECTED_CONTROLLERS
    )


def wait_for_controllers(ctrl_proc, ctrl_log, timeout=45):
    deadline = time.monotonic() + timeout
    last_text = ''
    while time.monotonic() < deadline:
        if ctrl_proc.poll() is not None:
            raise RuntimeError(f'ros2 launch exited early (rc={ctrl_proc.returncode}); '
                               f'log tail:\n{tail(ctrl_log)}')
        last_text = list_controllers_text()
        if all_controllers_active(last_text):
            return last_text
        time.sleep(1.0)
    raise RuntimeError(f'controllers did not become active in {timeout}s; '
                       f'last status:\n{last_text}\nlog tail:\n{tail(ctrl_log)}')


def stop_group(proc, sig, wait_seconds):
    """Send a signal to a process started with start_new_session=True."""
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
    # The session leader can exit before its children; make sure the group is gone.
    try:
        os.killpg(proc.pid, 0)
    except ProcessLookupError:
        return
    except PermissionError:
        return
    try:
        os.killpg(proc.pid, signal.SIGTERM)
        time.sleep(1.0)
        os.killpg(proc.pid, signal.SIGKILL)
    except (ProcessLookupError, PermissionError):
        pass


def build_odometry_probe(outdir):
    src = REPO_ROOT / 'scripts' / 'tools' / 'sportmode_probe'
    build = outdir / 'sportmode_probe_build'
    toolchain = REPO_ROOT / 'build' / 'conan' / 'conan_toolchain.cmake'
    log_path = outdir / 'probe_build.log'
    cmake_args = ['cmake', '-S', str(src), '-B', str(build),
                  '-DCMAKE_BUILD_TYPE=Release']
    if toolchain.exists():
        # v0.0.2 default: unitree_sdk2 comes from the Conan cache.
        cmake_args.append(f'-DCMAKE_TOOLCHAIN_FILE={toolchain}')
    else:
        # Legacy /opt fallback for a v0.0.1-style environment.
        sdk_prefix = os.environ.get('UNITREE_SDK2_PREFIX', '/opt/unitree_robotics')
        cmake_args.append(f'-DCMAKE_PREFIX_PATH={sdk_prefix}')
    cfg = subprocess.run(
        cmake_args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    bld = subprocess.run(
        ['cmake', '--build', str(build), '--target', 'sportmode_probe', '-j4'],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    log_path.write_text(cfg.stdout + '\n' + bld.stdout, encoding='utf-8')
    binary = build / 'sportmode_probe'
    if cfg.returncode != 0 or bld.returncode != 0 or not binary.exists():
        raise RuntimeError(f'could not build sportmode_probe; see {log_path}')
    return binary


ODOM_RE = re.compile(
    r'pos=\[([+-]?\d+(?:\.\d+)?),\s*([+-]?\d+(?:\.\d+)?),\s*([+-]?\d+(?:\.\d+)?)\]')


def read_odometry(binary, seconds=1.2):
    """Return (x, y, z) from the read-only rt/sportmodestate DDS subscriber."""
    proc = subprocess.run(
        [str(binary), str(seconds), '1', 'lo'],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=seconds + 10)
    matches = ODOM_RE.findall(proc.stdout)
    if proc.returncode != 0 or not matches:
        raise RuntimeError(f'sportmode_probe failed (rc={proc.returncode}):\n{proc.stdout}')
    x, y, z = matches[-1]
    return (float(x), float(y), float(z)), proc.stdout


def quat_to_roll_pitch(q):
    roll = math.atan2(2.0 * (q.w * q.x + q.y * q.z),
                      1.0 - 2.0 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))
    return roll, pitch


def joint_map(msg):
    return dict(zip(msg.name, msg.position))


class TeleopDriver:
    """Publishes /control_input at 50 Hz and samples broadcast states."""

    # The default stand_pos from UnitreeGuideController.h (Go2 config does not
    # override it): hip 0.0, thigh 0.67, calf -1.30 for every leg.
    STAND_TARGETS = (('hip', 0.0, 0.30), ('thigh', 0.67, 0.25), ('calf', -1.30, 0.25))

    def __init__(self):
        import rclpy
        from rclpy.node import Node
        from sensor_msgs.msg import Imu, JointState
        from control_input_msgs.msg import Inputs

        self._rclpy = rclpy
        self.Inputs = Inputs
        self.node = Node('v001_verify_driver')
        self.pub = self.node.create_publisher(Inputs, '/control_input', 10)
        self.js = None
        self.imu = None
        self.js_count = 0
        self.imu_count = 0
        self.qdot_accum = 0.0
        self.qdot_samples = 0
        self.msg = Inputs()
        self.node.create_subscription(JointState, '/joint_states', self.on_js, 50)
        self.node.create_subscription(Imu, '/imu_sensor_broadcaster/imu', self.on_imu, 50)

    def on_js(self, msg):
        self.js = msg
        self.js_count += 1
        vel = list(msg.velocity)
        if vel:
            self.qdot_accum += sum(abs(v) for v in vel) / len(vel)
            self.qdot_samples += 1

    def on_imu(self, msg):
        self.imu = msg
        self.imu_count += 1

    def spin_once(self, timeout_sec=0.02):
        self._rclpy.spin_once(self.node, timeout_sec=timeout_sec)

    def wait_for(self, predicate, timeout, what):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.spin_once()
            if predicate():
                return
        raise RuntimeError(f'timeout waiting for {what}')

    def send_for(self, seconds, command=0, vx=0.0, vy=0.0, vz=0.0, rz=0.0, rate=50.0):
        self.msg.header.frame_id = 'base'
        self.msg.command = command
        twist = self.msg.twist
        twist.linear.x = vx
        twist.linear.y = vy
        twist.linear.z = vz
        twist.angular.x = twist.angular.y = 0.0
        twist.angular.z = rz
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.msg.header.stamp = self.node.get_clock().now().to_msg()
            self.pub.publish(self.msg)
            self.spin_once(timeout_sec=0.005)
            time.sleep(1.0 / rate)

    def reset_qdot_stats(self):
        self.qdot_accum = 0.0
        self.qdot_samples = 0

    def recent_qdot(self):
        return self.qdot_accum / self.qdot_samples if self.qdot_samples else 0.0

    def stand_posture_ok(self):
        q = joint_map(self.js)
        errors = []
        for leg in ('FL', 'FR', 'RL', 'RR'):
            for suffix, target, tol in self.STAND_TARGETS:
                name = f'{leg}_{suffix}_joint'
                actual = q.get(name, float('nan'))
                if not math.isfinite(actual) or abs(actual - target) > tol:
                    errors.append(f'{name}={actual:+.3f} (target {target:+.2f} +/- {tol:.2f})')
        return not errors, ', '.join(errors) if errors else 'all 12 joints near stand_pos'

    def stand_upright_ok(self):
        if self.imu is None:
            return False, 'no IMU message'
        roll, pitch = quat_to_roll_pitch(self.imu.orientation)
        ok = abs(roll) < 0.20 and abs(pitch) < 0.20
        return ok, f'roll={roll:+.3f} rad pitch={pitch:+.3f} rad (|.| < 0.20)'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', default=str(REPO_ROOT / 'build' / 'verify_v003'),
                        help='directory for logs and summary.json')
    args = parser.parse_args()

    outdir = Path(args.output_dir).expanduser().resolve()
    if outdir in (Path('/'), REPO_ROOT, Path.home()) or outdir.parent == outdir:
        raise SystemExit(f'refusing to clean unsafe output directory: {outdir}')
    markers = ('summary.json', 'control.log', 'mujoco.log', 'probe_build.log')
    if (outdir.exists() and any(outdir.iterdir())
            and not any((outdir / marker).exists() for marker in markers)):
        raise SystemExit(f'refusing to clean unrelated directory (no verify markers): {outdir}')
    if outdir.exists():
        shutil.rmtree(outdir)
    outdir.mkdir(parents=True)
    sim_log = outdir / 'mujoco.log'
    ctrl_log = outdir / 'control.log'
    summary = {
        'started_at': datetime.now(timezone.utc).isoformat(),
        'repo': str(REPO_ROOT),
        'ros_distro': os.environ.get('ROS_DISTRO'),
        'ros_domain_id': os.environ.get('ROS_DOMAIN_ID'),
        'rmw_implementation': os.environ.get('RMW_IMPLEMENTATION'),
        'checks': {},
        'metrics': {},
    }
    checks = summary['checks']
    metrics = summary['metrics']
    fail_reasons = []
    sim_proc = ctrl_proc = None
    sim_fh = ctrl_fh = None
    driver = None
    exit_code = 1

    def check(name, ok, detail):
        checks[name] = {'ok': bool(ok), 'detail': detail}
        print(f'[{"PASS" if ok else "FAIL"}] {name}: {detail}', flush=True)
        if not ok:
            fail_reasons.append(f'{name}: {detail}')

    def check_no_stale_simulator():
        found = subprocess.run(['pgrep', '-x', 'unitree_mujoco'],
                               stdout=subprocess.PIPE, text=True)
        if found.returncode == 0:
            raise RuntimeError(
                'unitree_mujoco is already running; stop it before running this verification '
                'so the script can manage a clean simulator instance.')

    try:
        if not shutil.which('ros2'):
            raise RuntimeError('ros2 is not on PATH; source scripts/env.sh / use the .sh wrapper.')
        if not os.environ.get('DISPLAY'):
            raise RuntimeError('DISPLAY is not set; MuJoCo needs WSLg or another X server.')
        check_no_stale_simulator()

        log(f'building read-only odometry probe -> {outdir}')
        probe = build_odometry_probe(outdir)

        env = os.environ.copy()
        env['PYTHONUNBUFFERED'] = '1'

        log('starting unitree_mujoco (Go2, DDS domain 1, lo)')
        sim_fh = sim_log.open('w', encoding='utf-8', errors='replace')
        sim_proc = subprocess.Popen(
            ['bash', str(REPO_ROOT / 'scripts' / 'run_mujoco.sh')],
            cwd=str(REPO_ROOT), env=env, stdin=subprocess.DEVNULL,
            stdout=sim_fh, stderr=subprocess.STDOUT, start_new_session=True)
        wait_for_text(sim_log, ['MuJoCo version 4.2.0', 'Mujoco data is prepared'], 30, sim_proc)
        log('MuJoCo is ready')

        log('starting ROS2 controller stack headlessly (use_rviz:=false)')
        ctrl_fh = ctrl_log.open('w', encoding='utf-8', errors='replace')
        ctrl_proc = subprocess.Popen(
            ['bash', str(REPO_ROOT / 'scripts' / 'run_control.sh'), 'use_rviz:=false',
             'start_sim:=false'],
            cwd=str(REPO_ROOT), env=env, stdin=subprocess.DEVNULL,
            stdout=ctrl_fh, stderr=subprocess.STDOUT, start_new_session=True)
        status = wait_for_controllers(ctrl_proc, ctrl_log, timeout=50)
        log('all three controllers are active')

        ctrl_text = ctrl_log.read_text(encoding='utf-8', errors='replace')
        check('controller_manager loaded robot description',
              'Received robot description file.' in ctrl_text,
              'controller_manager logged "Received robot description file."')
        check('hardware interface initialized',
              'network_interface: lo, domain: 1' in ctrl_text and
              "Successful initialization of hardware 'UnitreeSystem'" in ctrl_text,
              'UnitreeSystem initialized with network_interface=lo, domain=1')
        check('all controllers active',
              all_controllers_active(status),
              'joint_state_broadcaster, imu_sensor_broadcaster, unitree_guide_controller')
        check('launch has no rviz process',
              'rviz2' not in ctrl_log.read_text(encoding='utf-8', errors='replace'),
              'use_rviz:=false starts only robot_state_publisher and the controller_manager runner (quadruped_control_node)')

        import rclpy
        rclpy.init()
        driver = TeleopDriver()
        driver.wait_for(lambda: driver.js is not None and driver.imu is not None,
                        timeout=15, what='first /joint_states and /imu_sensor_broadcaster/imu')
        check('ROS2 state topics publishing',
              True,
              f'joint_states messages={driver.js_count}, imu messages={driver.imu_count}')

        # Measure actual broadcast rates over a 2 s window with a tight spin loop.
        # (send_for() spins at ~50 Hz, which under-counts 500/1000 Hz topics.)
        control_cfg = yaml.safe_load(
            (REPO_ROOT / 'descriptions' / 'unitree' / 'go2_description' /
             'config' / 'robot_control.yaml').read_text(encoding='utf-8'))
        expected_rate = float(
            control_cfg['controller_manager']['ros__parameters']['update_rate'])
        js0, imu0, t0 = driver.js_count, driver.imu_count, time.monotonic()
        while time.monotonic() - t0 < 2.0:
            driver.spin_once(timeout_sec=0.001)
        dt = max(1e-6, time.monotonic() - t0)
        js_rate = (driver.js_count - js0) / dt
        imu_rate = (driver.imu_count - imu0) / dt
        metrics['joint_state_rate_hz'] = round(js_rate, 1)
        metrics['imu_rate_hz'] = round(imu_rate, 1)
        metrics['expected_state_rate_hz'] = expected_rate
        tolerance = max(10.0, expected_rate * 0.08)
        check('joint_states rate matches controller_manager.update_rate',
              abs(js_rate - expected_rate) <= tolerance,
              f'{js_rate:.1f} Hz (expected {expected_rate:.0f} ± {tolerance:.0f} Hz)')
        check('imu rate matches configured system rate',
              abs(imu_rate - expected_rate) <= tolerance,
              f'{imu_rate:.1f} Hz (expected {expected_rate:.0f} ± {tolerance:.0f} Hz)')

        # Fresh controller starts in PASSIVE. Make sure the state is reset.
        driver.send_for(0.7, command=1)
        driver.send_for(0.8, command=0)
        initial_pos, _ = read_odometry(probe, 1.2)
        metrics['initial_odom_xyz_m'] = [round(v, 3) for v in initial_pos]
        log(f'initial odometry (collapsed): {initial_pos}')

        # PASSIVE -> FIXEDDOWN -> FIXEDSTAND. Keep command 0 while waiting so
        # the FSM never sees a stale command=2 again after its timed window.
        driver.send_for(0.6, command=2)
        driver.send_for(2.5, command=0)
        driver.send_for(0.6, command=2)
        driver.send_for(2.8, command=0)
        driver.send_for(0.4, command=0)

        stand_pos, _ = read_odometry(probe, 1.2)
        metrics['stand_odom_xyz_m'] = [round(v, 3) for v in stand_pos]
        metrics['stand_qdot_mean'] = round(driver.recent_qdot(), 4)
        check('FSM reached fixed stand',
              'Switched from passive to fixed down' in ctrl_log.read_text(encoding='utf-8', errors='replace')
              and 'Switched from fixed down to fixed stand' in ctrl_log.read_text(encoding='utf-8', errors='replace'),
              'log contains passive -> fixed down -> fixed stand')
        posture_ok, posture_detail = driver.stand_posture_ok()
        check('Go2 stand posture', posture_ok, posture_detail)
        upright_ok, upright_detail = driver.stand_upright_ok()
        check('Go2 upright in stand', upright_ok, upright_detail)
        check('stand raises the base',
              stand_pos[2] > 0.30 and stand_pos[2] - initial_pos[2] > 0.15,
              f'z {initial_pos[2]:.3f} -> {stand_pos[2]:.3f} m; '
              f'x {initial_pos[0]:.3f} -> {stand_pos[0]:.3f} m')
        check('stand is steady',
              driver.recent_qdot() < 0.25,
              f'mean |joint velocity| = {driver.recent_qdot():.3f} rad/s (threshold < 0.25)')

        # FIXEDSTAND -> TROTTING, slow forward trot (~0.1 m/s) then stop.
        driver.send_for(0.6, command=4)
        driver.reset_qdot_stats()
        driver.send_for(3.0, command=0, vx=0.25)
        trot_qdot = driver.recent_qdot()
        trot_js_count = driver.js_count
        driver.send_for(0.8, command=0, vx=0.0)
        metrics['trot_qdot_mean'] = round(trot_qdot, 3)
        metrics['trot_joint_state_messages'] = trot_js_count
        final_pos, _ = read_odometry(probe, 1.2)
        metrics['post_trot_odom_xyz_m'] = [round(v, 3) for v in final_pos]
        tx = final_pos[0] - stand_pos[0]
        ty = final_pos[1] - stand_pos[1]
        displacement = math.hypot(tx, ty)
        metrics['trot_displacement_m'] = round(displacement, 3)
        metrics['trot_forward_dx_m'] = round(tx, 3)
        metrics['trot_lateral_dy_m'] = round(ty, 3)
        check('FSM entered trotting',
              'Switched from fixed stand to trotting' in ctrl_log.read_text(encoding='utf-8', errors='replace'),
              'log contains fixed stand -> trotting')
        check('trotting gait is moving',
              trot_qdot > 0.5,
              f'mean |joint velocity| during forward trot = {trot_qdot:.3f} rad/s (threshold > 0.5)')
        check('Go2 moved forward',
              displacement > 0.12 and tx > 0.08,
              f'base displacement {displacement:.3f} m (dx={tx:+.3f}, dy={ty:+.3f}; '
              f'threshold > 0.12 m, forward dx > 0.08 m)')
        check('trot height stable',
              final_pos[2] > 0.30,
              f'base z after trot = {final_pos[2]:.3f} m')

        # TROTTING -> FIXEDSTAND and settle again.
        driver.send_for(0.6, command=2)
        driver.send_for(2.8, command=0)
        driver.send_for(0.3, command=0)
        final_stand, _ = read_odometry(probe, 1.2)
        metrics['final_stand_odom_xyz_m'] = [round(v, 3) for v in final_stand]
        final_text = ctrl_log.read_text(encoding='utf-8', errors='replace')
        order_ok = True
        cursor = 0
        for phrase in ('Switched from passive to fixed down',
                       'Switched from fixed down to fixed stand',
                       'Switched from fixed stand to trotting',
                       'Switched from trotting to fixed stand'):
            idx = final_text.find(phrase, cursor)
            if idx < 0:
                order_ok = False
                break
            cursor = idx + len(phrase)
        check('FSM transition sequence',
              order_ok,
              'passive -> fixed down -> fixed stand -> trotting -> fixed stand (in log order)')
        posture_ok, posture_detail = driver.stand_posture_ok()
        check('Go2 back in stand posture', posture_ok, posture_detail)
        check('no fatal launch errors',
              not re.search(r'\bFATAL\b', strip_ansi(final_text)),
              'no FATAL entries in ros2 launch log')
        check('controller stack still alive',
              ctrl_proc.poll() is None and sim_proc.poll() is None,
              f'ros2 launch pid={ctrl_proc.pid}, unitree_mujoco pid={sim_proc.pid}')

        exit_code = 0 if not fail_reasons else 1
    except Exception as exc:  # noqa: BLE001 - report an actionable summary
        fail_reasons.append(str(exc))
        print(f'[FAIL] verification aborted: {exc}', flush=True)
        exit_code = 1
        summary['error'] = str(exc)
    finally:
        log('stopping ROS2 controller stack (SIGINT)')
        if driver is not None:
            try:
                driver.node.destroy_node()
            except Exception:
                pass
        stop_group(ctrl_proc, signal.SIGINT, 10)
        log('stopping unitree_mujoco (SIGTERM)')
        stop_group(sim_proc, signal.SIGTERM, 6)
        if ctrl_fh is not None:
            ctrl_fh.close()
        if sim_fh is not None:
            sim_fh.close()
        try:
            import rclpy
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass

    summary['finished_at'] = datetime.now(timezone.utc).isoformat()
    summary['ok'] = exit_code == 0 and not fail_reasons
    summary['failures'] = fail_reasons
    summary['log_files'] = {'mujoco': str(sim_log), 'control': str(ctrl_log)}
    (outdir / 'summary.json').write_text(json.dumps(summary, indent=2, ensure_ascii=False),
                                         encoding='utf-8')
    print()
    if summary['ok']:
        print(f'RESULT: PASS  ({len(checks)} checks)')
        print(f'Logs and summary: {outdir}')
    else:
        print(f'RESULT: FAIL  ({len(fail_reasons)} problem(s))')
        print(f'Logs and summary: {outdir}')
        for reason in fail_reasons:
            print(f'  - {reason}')
    sys.exit(exit_code)


if __name__ == '__main__':
    main()
