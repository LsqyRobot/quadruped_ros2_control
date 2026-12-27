#!/usr/bin/env python3
"""RL observation/inference pipeline probe (v0.0.3–v0.0.6).

Starts the external unitree_mujoco simulator + rl_quadruped_controller
(headless), drives the 3-state FSM PASSIVE -> FIXEDDOWN, requests the
model-based getup through the StandUp action, waits for the automatic
stand_up -> locomotion phase switch, and captures the controller's periodic
RL observation pipeline stats (500 Hz updates, ~50 Hz sampled/inference,
100-frame queues).

v0.0.6 design: FSM = PASSIVE / FIXEDDOWN / RL (no FIXEDSTAND state).  RL is a
composite state with internal phases stand_up (policy slot `stand`) and
locomotion (policy slot `rl`, currently walk_natural; replaceable via
policy_models.rl.folder).  Stand-up is requested with:
  action: /rl_quadruped_controller/stand_up  (control_input_msgs/action/StandUp)
The action succeeds when stand_up is stable and the main motion model is active.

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
from rclpy.action import ActionClient
from rclpy.node import Node
from control_input_msgs.action import StandUp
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

        def publish(cmd=0, vx=0.0, vy=0.0, rz=0.0):
            # Unified Inputs: Header(stamp) + command + body-frame Twist (vx/vy/rz).
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.header.frame_id = 'base'
            msg.command = cmd
            msg.twist.linear.x = vx
            msg.twist.linear.y = vy
            msg.twist.linear.z = 0.0
            msg.twist.angular.x = 0.0
            msg.twist.angular.y = 0.0
            msg.twist.angular.z = rz
            pub.publish(msg)

        def send_for(seconds, cmd, vx=0.0, vy=0.0, rz=0.0):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                publish(cmd, vx, vy, rz)
                rclpy.spin_once(node, timeout_sec=0.01)
                time.sleep(0.02)

        def wait_transition(needle, timeout=10, cmd=0):
            end = time.monotonic() + timeout
            while time.monotonic() < end:
                publish(cmd)
                rclpy.spin_once(node, timeout_sec=0.01)
                time.sleep(0.02)
                if needle in (OUT / 'control.log').read_text(errors='replace'):
                    return
            raise RuntimeError(f'timeout waiting for transition {needle}')

        # PASSIVE -> FIXEDDOWN (legacy PD; command 2; enter clears command=0).
        send_for(0.5, 2)
        wait_transition('Switched from passive to fixed down', timeout=8, cmd=2)
        send_for(2.2, 0)  # let the 1.8 s FIXEDDOWN dwell finish before asking stand-up

        # Call the model-based getup through the StandUp action.  There is no
        # FIXEDSTAND state: the action starts RL in its stand_up phase and the
        # controller auto-switches to locomotion when the stand-up gate holds.
        action_client = ActionClient(node, StandUp, '/rl_quadruped_controller/stand_up')
        if not action_client.wait_for_server(timeout_sec=10):
            raise RuntimeError('StandUp action server /rl_quadruped_controller/stand_up not available')
        feedback_samples = []

        def on_feedback(feedback_msg):
            fb = feedback_msg.feedback
            item = (fb.phase, fb.fsm_state, round(fb.elapsed_sec, 2))
            if not feedback_samples or feedback_samples[-1] != item:
                feedback_samples.append(item)

        goal_future = action_client.send_goal_async(StandUp.Goal(), feedback_callback=on_feedback)
        rclpy.spin_until_future_complete(node, goal_future, timeout_sec=10)
        goal_handle = goal_future.result() if goal_future.done() else None
        if goal_handle is None or not goal_handle.accepted:
            raise RuntimeError('StandUp goal was not accepted')
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(node, result_future, timeout_sec=30)
        if not result_future.done():
            raise RuntimeError('StandUp action did not finish within 30 s')
        wrapped = result_future.result()
        stand_result = wrapped.result
        print(f'StandUp action: status={wrapped.status} success={stand_result.success} '
              f'message={stand_result.message!r}')
        if not stand_result.success:
            raise RuntimeError(f'StandUp action failed: {stand_result.message}')
        print('StandUp feedback phases:', feedback_samples)

        wait_transition('RL phase stand_up -> locomotion', timeout=5, cmd=0)

        # Stay in RL locomotion with a forward 0.5 m/s command for 6 s so at least
        # two stats lines (2 s interval) are emitted and the main policy actually
        # walks. (walk_natural barely moves at 0.15 m/s; verified displacement at
        # 0.5 m/s via rt/sportmodestate.)
        send_for(6.0, 0, vx=0.5)
        text = (OUT / 'control.log').read_text(errors='replace')
        assert 'Switched from fixed down to fixed stand' not in text, 'FIXEDSTAND state still present!'
        assert 'Switched from fixed stand' not in text, 'FIXEDSTAND state still present!'
        assert 'Stand-up stable' in text and 'StandUp action succeeded' in text
        lines = [line for line in text.splitlines()
                 if ('Policy observation pipeline' in line or 'Switched from' in line
                     or 'Policy inference failed' in line or 'Loaded policy model' in line
                     or 'configured slots' in line or 'policy models at startup' in line
                     or 'RL phase' in line or 'StandUp action' in line
                     or 'Stand-up stable' in line or 'Fall detected' in line
                     or 'FSM RL state' in line or 'FSM states' in line
                     or 'StandUp action server' in line or 'PASSIVE damping' in line)]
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
