#!/usr/bin/env python3
"""RL observation/inference pipeline probe for v0.0.3–v0.0.4.

Starts the external unitree_mujoco simulator + rl_quadruped_controller
(headless) and drives the FSM PASSIVE -> FIXEDDOWN -> FIXEDSTAND -> RL using
/control_input.  Captures the controller's periodic RL observation pipeline
stats (500 Hz updates, ~50 Hz sampled/inference, 100-frame queues).

Policy models are loaded once at controller startup from
robot_control.yaml's `policy_models` slots; the FSM state binds the `rl` slot.
Use robot_control.yaml's per-slot `inference_backend` (or a model manifest's
`inference_backend`) to load .pt/.onnx/.mnn.

Run through scripts/run_rl_pipeline_probe.sh (sources env.sh and sets ROS
domain 43).  Artifacts/logs land in build/rl_pipeline_probe/.
"""
import os

os.environ.setdefault('ROS_DOMAIN_ID', '43')

import signal
import subprocess
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from control_input_msgs.msg import Inputs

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
        # WSLg + FastRTPS discovery can occasionally take 20-30 s before the
        # controller_manager services become visible; allow ample headroom for
        # the demo/CI environment rather than flaking at 30 s.
        wait_log(OUT / 'control.log',
                 ['Loaded policy model', 'Configured and activated', 'Policy observation pipeline configured'],
                 90, ctrl)

        node = Node('rl_pipeline_probe')
        pub = node.create_publisher(Inputs, '/control_input', 10)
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

        # Stay in RL with a small forward command for 6 s so at least two stats
        # lines (2 s interval) are emitted.
        send_for(6.0, 0, ly=0.15)
        text = (OUT / 'control.log').read_text(errors='replace')
        lines = [line for line in text.splitlines()
                 if ('Policy observation pipeline' in line or 'Switched from' in line
                     or 'Policy inference failed' in line or 'Loaded policy model' in line
                     or 'configured slots' in line or 'policy models at startup' in line
                     or 'FSM fixed' in line)]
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
