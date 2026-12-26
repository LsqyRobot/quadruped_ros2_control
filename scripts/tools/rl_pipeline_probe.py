#!/usr/bin/env python3
"""RL observation/inference pipeline probe for v0.0.3.

Starts the external unitree_mujoco simulator + rl_quadruped_controller
(headless) and drives the FSM PASSIVE -> FIXEDDOWN -> FIXEDSTAND -> RL using
/control_input.  Captures the controller's periodic RL observation pipeline
stats (500 Hz updates, ~50 Hz sampled/inference, 100-frame queues).

Run through scripts/run_rl_pipeline_probe.sh (sources env.sh and sets ROS
domain 43).  Artifacts/logs land in build/rl_pipeline_probe/.
Use --switch-model <folder> (repeatable) to publish model requests on
/rl_quadruped_controller/model_request after entering RL.
"""
import os

os.environ.setdefault('ROS_DOMAIN_ID', '43')

import argparse
import signal
import subprocess
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from control_input_msgs.msg import Inputs
from std_msgs.msg import String

REPO = Path(__file__).resolve().parents[2]
OUT = Path(os.environ.get('RL_PROBE_ARTIFACTS', str(REPO / 'build' / 'rl_pipeline_probe')))
OUT.mkdir(parents=True, exist_ok=True)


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


def active_model_from_log(text):
    marker = "RL policy model active: id='"
    index = text.rfind(marker)
    if index < 0:
        return None
    start = index + len(marker)
    end = text.find("'", start)
    return text[start:end] if end >= 0 else None


def wait_log(path, needles, timeout, proc=None):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if proc is not None and proc.poll() is not None:
            raise RuntimeError(
                f'process exited early; log tail:\n{path.read_text(errors="replace")[-2000:]}')
        text = path.read_text(errors='replace')
        if all(n in text for n in needles):
            return
        time.sleep(0.1)
    raise RuntimeError(
        f'timeout waiting for {needles}; log tail:\n{path.read_text(errors="replace")[-2000:]}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--switch-model', action='append', default=[],
        help='model folder to request through /rl_quadruped_controller/model_request '
             'after entering RL; repeat the option for multiple switches')
    args = parser.parse_args()

    sim_log = (OUT / 'mujoco.log').open('w')
    ctrl_log = (OUT / 'control.log').open('w')
    sim = ctrl = None
    node = None
    rclpy.init()
    try:
        subprocess.run(['pkill', '-x', 'unitree_mujoco'], check=False)
        time.sleep(1)
        sim = subprocess.Popen(
            ['bash', str(REPO / 'scripts/run_mujoco.sh')], cwd=str(REPO),
            stdout=sim_log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
            start_new_session=True)
        wait_log(OUT / 'mujoco.log', ['Mujoco data is prepared'], 30, sim)

        ctrl = subprocess.Popen(
            ['bash', '-lc',
             'source scripts/env.sh && exec ros2 launch rl_quadruped_controller '
             'mujoco.launch.py pkg_description:=go2_description use_rviz:=false start_sim:=false'],
            cwd=str(REPO), stdout=ctrl_log, stderr=subprocess.STDOUT,
            stdin=subprocess.DEVNULL, start_new_session=True)
        wait_log(OUT / 'control.log',
                 ['Loaded RL model', 'Configured and activated', 'RL observation pipeline configured'],
                 30, ctrl)

        node = Node('rl_pipeline_probe')
        pub = node.create_publisher(Inputs, '/control_input', 10)
        model_pub = node.create_publisher(String, '/rl_quadruped_controller/model_request', 10)
        msg = Inputs()

        def send_for(seconds, cmd, ly=0.0):
            msg.command = cmd
            msg.lx = 0.0
            msg.ly = ly
            msg.rx = 0.0
            msg.ry = 0.0
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                pub.publish(msg)
                rclpy.spin_once(node, timeout_sec=0.01)
                time.sleep(0.02)

        def wait_transition(needle, timeout=10, cmd=0):
            end = time.monotonic() + timeout
            while time.monotonic() < end:
                msg.command = cmd
                msg.lx = 0.0
                msg.ly = 0.0
                msg.rx = 0.0
                msg.ry = 0.0
                pub.publish(msg)
                rclpy.spin_once(node, timeout_sec=0.01)
                time.sleep(0.02)
                if needle in (OUT / 'control.log').read_text(errors='replace'):
                    return
            raise RuntimeError(f'timeout waiting for transition {needle}')

        send_for(0.5, 2)
        wait_transition('Switched from passive to fixed down', timeout=8, cmd=2)
        send_for(2.2, 0)
        send_for(0.3, 2)
        wait_transition('Switched from fixed down to fixed stand', timeout=8, cmd=2)
        send_for(2.4, 0)
        send_for(0.3, 3)
        wait_transition('Switched from fixed stand to rl', timeout=8, cmd=3)

        # Stay in RL with a small forward command. With --switch-model, publish
        # the requested model folder on the model_request topic and wait for the
        # manager/StateRL switch log, then keep running with the new policy.
        if not args.switch_model:
            send_for(6.0, 0, ly=0.15)
        else:
            send_for(2.2, 0, ly=0.15)
            for target_model in args.switch_model:
                log_path = OUT / 'control.log'
                current_text = log_path.read_text(errors='replace')
                request = String()
                request.data = target_model
                if active_model_from_log(current_text) == target_model:
                    # Manager treats switching to the already-active model as a
                    # no-op; publish once and treat it as a successful request.
                    model_pub.publish(request)
                    rclpy.spin_once(node, timeout_sec=0.01)
                    time.sleep(0.2)
                    print(f'--- model {target_model} is already active (no-op switch) ---')
                    continue
                before = current_text.count('Switched RL policy model')
                deadline = time.monotonic() + 10.0
                switched = False
                while time.monotonic() < deadline:
                    model_pub.publish(request)
                    rclpy.spin_once(node, timeout_sec=0.01)
                    time.sleep(0.05)
                    current = log_path.read_text(errors='replace')
                    if current.count('Switched RL policy model') > before:
                        switched = True
                        break
                    if ('RL policy model switch failed' in current or
                            'policy model switch rejected' in current):
                        raise RuntimeError(
                            f'model switch to {target_model} failed; log tail:\n{current[-2000:]}')
                if not switched:
                    raise RuntimeError(
                        f'timeout waiting for model switch to {target_model}; '
                        f'log tail:\n{log_path.read_text(errors="replace")[-2000:]}')
                send_for(1.8, 0, ly=0.15)
        text = (OUT / 'control.log').read_text(errors='replace')
        lines = [line for line in text.splitlines()
                 if ('RL observation pipeline' in line or 'Switched from' in line
                     or 'RL inference failed' in line or 'Loaded RL model' in line
                     or "requested backend" in line or 'policy model' in line
                     or 'model switch' in line)]
        print('--- RL pipeline log lines ---')
        for line in lines:
            print(line)
    finally:
        if node is not None:
            node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass
        stop_group(ctrl, signal.SIGINT, 12)
        stop_group(sim, signal.SIGTERM, 8)
        sim_log.close()
        ctrl_log.close()
        subprocess.run(['pkill', '-x', 'unitree_mujoco'], check=False)


if __name__ == '__main__':
    main()
