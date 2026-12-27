#!/usr/bin/env python3
"""One random-fall StandUp Action trial against rl_quadruped_controller (v0.0.6).

Workflow (all in one controller session):
  1. normal MuJoCo scene -> PASSIVE -> command 2 -> FIXEDDOWN -> 1.8 s dwell
     -> StandUp Action -> RL locomotion   (setup; proves controller healthy)
  2. write random-pose keyframe scene from gen_fallen_pose_scene.py, restart the
     MuJoCo scene while the controller stays in RL locomotion
  3. click the simulator GUI "Load key" button (default key index 0 = the
     random fallen pose; unitree_mujoco starts at qpos0, not at key 0)
  4. immediately call StandUp Action: RL locomotion -> PASSIVE damping 0.6 s
     -> RL stand_up (slot stand) -> automatic RL locomotion (slot rl)
  5. wait `--hold` seconds and check that no Fall detected occurred.

Run through scripts/run_random_pose_demo.sh (sources env.sh and sets a domain).
WSLg + xdotool are required (Load key click); see docs/validation/v0.0.6.
"""
import argparse
import json
import os
import signal
import subprocess
import time
from pathlib import Path

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from control_input_msgs.action import StandUp
from control_input_msgs.msg import Inputs
from geometry_msgs.msg import Twist

REPO = Path(__file__).resolve().parents[2]
DEFAULT_OUT = REPO / 'build' / 'random_pose_demo'
LOAD_KEY_CLICK = (75, 540)  # window-relative; MuJoCo Simulate client 1706x960 on WSLg


def stop_group(proc, sig=signal.SIGINT, timeout=10):
    if proc is None or proc.poll() is not None:
        return
    try:
        os.killpg(os.getpgid(proc.pid), sig)
    except ProcessLookupError:
        return
    try:
        proc.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
        except ProcessLookupError:
            pass
        proc.wait(timeout=5)


def wait_log(path, needles, timeout, proc=None, start=0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if proc is not None and proc.poll() is not None:
            raise RuntimeError(f'process exited early; tail:\n{path.read_text(errors="replace")[-2000:]}')
        text = path.read_text(errors='replace')[start:]
        if all(n in text for n in needles):
            return
        time.sleep(0.05)
    raise RuntimeError(f'timeout waiting for {needles}; tail:\n{path.read_text(errors="replace")[-2000:]}')


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--scene', required=True, help='scene.xml from gen_fallen_pose_scene.py')
    ap.add_argument('--out', default=str(DEFAULT_OUT), help='artifact directory')
    ap.add_argument('--hold', type=float, default=2.2, help='post-success hold seconds')
    ap.add_argument('--timeout', type=float, default=20.0, help='StandUp Action timeout for the random pose')
    ap.add_argument('--tag', default=None, help='label (default: pose dir name)')
    args = ap.parse_args()

    scene = Path(args.scene).resolve()
    if not scene.exists():
        raise SystemExit(f'scene not found: {scene}')
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    tag = args.tag or scene.parent.name
    ctrl_path = out / 'control.log'
    ctrl_path.write_text('')
    ctrl_log = ctrl_path.open('a')
    sim_log = None
    sim = ctrl = None
    node = None
    setup_ok = False
    metrics = {'tag': tag, 'scene': str(scene), 'hold_s': args.hold,
               'gate': {'stand_complete_gravity_z': -0.90, 'stand_complete_joint_error': 0.35,
                        'hold_seconds': 0.30, 'min_stand_up_phase_s': 1.8}}
    pose_file = scene.parent / 'pose.json'
    if pose_file.exists():
        metrics['pose'] = json.loads(pose_file.read_text())
    rclpy.init()
    try:
        subprocess.run(['pkill', '-x', 'unitree_mujoco'], check=False)
        time.sleep(1.0)
        subprocess.run(['rm', '-f', *map(str, Path('/dev/shm').glob('fastrtps_*'))], check=False)

        sim_log = (out / 'mujoco_setup.log').open('w')
        sim = subprocess.Popen(['bash', str(REPO / 'scripts/run_mujoco.sh')], cwd=str(REPO),
                               stdout=sim_log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                               start_new_session=True)
        wait_log(out / 'mujoco_setup.log', ['Mujoco data is prepared'], 30, sim)

        ctrl = subprocess.Popen(
            ['bash', '-lc',
             'source scripts/env.sh && exec ros2 launch rl_quadruped_controller '
             'mujoco.launch.py pkg_description:=go2_description use_rviz:=false start_sim:=false'],
            cwd=str(REPO), stdout=ctrl_log, stderr=subprocess.STDOUT,
            stdin=subprocess.DEVNULL, start_new_session=True)
        wait_log(ctrl_path, ['Loaded policy model', 'Configured and activated',
                             'Policy observation pipeline configured'], 90, ctrl)

        node = Node('random_pose_standup_demo')
        pub = node.create_publisher(Inputs, '/control_input', 10)
        msg = Inputs()

        def publish(cmd=0):
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.header.frame_id = 'base'
            msg.command = cmd
            msg.twist = Twist()
            pub.publish(msg)

        def send_for(seconds, cmd):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                publish(cmd)
                rclpy.spin_once(node, timeout_sec=0.01)
                time.sleep(0.02)

        def wait_transition(needle, timeout=10, cmd=0, start=0):
            end = time.monotonic() + timeout
            while time.monotonic() < end:
                publish(cmd)
                rclpy.spin_once(node, timeout_sec=0.01)
                time.sleep(0.02)
                if needle in ctrl_path.read_text(errors='replace')[start:]:
                    return
            raise RuntimeError(f'timeout waiting for transition: {needle}')

        def call_standup(timeout):
            ac = ActionClient(node, StandUp, '/rl_quadruped_controller/stand_up')
            if not ac.wait_for_server(timeout_sec=10):
                raise RuntimeError('StandUp action server not available')
            last = {}
            phases = []

            def on_fb(fb):
                f = fb.feedback
                last.update(gz=round(float(f.projected_gravity_z), 3),
                            err=round(float(f.joint_error), 3),
                            phase=f.phase, t=round(float(f.elapsed_sec), 2))
                p = (f.phase, f.fsm_state, round(f.elapsed_sec, 1))
                if not phases or phases[-1] != p:
                    phases.append(p)

            t0 = time.monotonic()
            gf = ac.send_goal_async(StandUp.Goal(), feedback_callback=on_fb)
            rclpy.spin_until_future_complete(node, gf, timeout_sec=10)
            gh = gf.result() if gf.done() else None
            if gh is None or not gh.accepted:
                return None, {'accepted': False}
            rf = gh.get_result_async()
            while not rf.done() and time.monotonic() - t0 < timeout:
                rclpy.spin_once(node, timeout_sec=0.05)
            if not rf.done():
                return None, {'timeout_s': timeout, 'last': last, 'phases': phases}
            w = rf.result()
            res = w.result
            return res, {'status': w.status, 'elapsed_s': round(time.monotonic() - t0, 2),
                         'last': last, 'phases': phases, 'success': bool(res.success),
                         'message': res.message}

        # ---- setup: fixed down -> StandUp -> RL locomotion ----
        print('[setup] PASSIVE -> FIXEDDOWN (command 2) -> dwell -> StandUp -> RL locomotion', flush=True)
        send_for(0.5, 2)
        wait_transition('Switched from passive to fixed down', timeout=10, cmd=2)
        send_for(2.2, 0)
        res, info = call_standup(30)
        if res is None or not res.success:
            raise RuntimeError(f'setup StandUp failed: {info}')
        wait_transition('RL phase stand_up -> locomotion', timeout=5, cmd=0)
        time.sleep(0.8)
        setup_ok = True
        metrics['setup_action'] = info

        # ---- swap the simulator scene while controller stays in RL locomotion ----
        stop_group(sim, signal.SIGTERM, 8)
        sim_log.close()
        time.sleep(0.6)
        sim_log = (out / 'mujoco_pose.log').open('w')
        sim = subprocess.Popen(['bash', str(REPO / 'scripts/run_mujoco.sh'), '-s', str(scene)],
                               cwd=str(REPO), stdout=sim_log, stderr=subprocess.STDOUT,
                               stdin=subprocess.DEVNULL, start_new_session=True)
        wait_log(out / 'mujoco_pose.log', ['Mujoco data is prepared'], 30, sim)

        # Load key 0 (our random fallen pose) in the simulator GUI; the default
        # scene qpos0 is still the standing pose, so this is a deliberate jump.
        wid = ''
        for _ in range(80):
            r = subprocess.run(['xdotool', 'search', '--name', 'MuJoCo :'],
                               capture_output=True, text=True)
            lines = [ln.strip() for ln in r.stdout.splitlines() if ln.strip()]
            if lines:
                wid = lines[-1]
                break
            time.sleep(0.05)
        if not wid:
            raise RuntimeError('MuJoCo window not found for Load key (is DISPLAY/WSLg available?)')
        subprocess.run(['xdotool', 'mousemove', '--window', wid, str(LOAD_KEY_CLICK[0]),
                        str(LOAD_KEY_CLICK[1])], check=False)
        time.sleep(0.1)
        subprocess.run(['xdotool', 'click', '1'], check=False)
        time.sleep(0.08)
        metrics['load_key'] = {'window': wid, 'click': list(LOAD_KEY_CLICK)}

        t_action = time.monotonic()
        res, info = call_standup(args.timeout)
        success = bool(res and res.success)
        metrics['action'] = info
        metrics['action_wall_s'] = round(time.monotonic() - t_action, 2)
        if success:
            time.sleep(args.hold)
        text = ctrl_path.read_text(errors='replace')
        metrics['success'] = success
        metrics['post_success_fall_detected'] = text.count('Fall detected')
        metrics['post_success_standup_stable'] = text.count('Stand-up stable')
        metrics['post_success_wait_s'] = args.hold
        metrics['control_log'] = str(ctrl_path)
        (out / 'metrics.json').write_text(json.dumps(metrics, indent=2) + '\n')
        if not success:
            print('[FAIL] StandUp Action failed or timed out; see', ctrl_path, flush=True)
            print(json.dumps(info, ensure_ascii=False), flush=True)
            return 1
        print(f'[OK] random pose recovered: Action {info["elapsed_s"]} s; '
              f'last gate gz={info["last"].get("gz")} err={info["last"].get("err")}; '
              f'post-success falls={metrics["post_success_fall_detected"]}; '
              f'hold {args.hold} s', flush=True)
        return 0
    except Exception as exc:
        metrics['error'] = repr(exc)
        try:
            (out / 'metrics.json').write_text(json.dumps(metrics, indent=2) + '\n')
        except Exception:
            pass
        print('[ERROR]', exc, flush=True)
        return 2
    finally:
        if node is not None:
            node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass
        stop_group(ctrl, signal.SIGINT, 12)
        stop_group(sim, signal.SIGTERM, 8)
        if sim_log is not None:
            sim_log.close()
        ctrl_log.close()
        subprocess.run(['pkill', '-x', 'unitree_mujoco'], check=False)
        if not setup_ok:
            print('[info] setup did not complete; see', ctrl_path, flush=True)


if __name__ == '__main__':
    raise SystemExit(main())
