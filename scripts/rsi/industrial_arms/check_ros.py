"""Two-process, localhost-only ROS smoke. Run after sourcing industrial_arm_env.sh."""

import copy
from pathlib import Path
import signal
import subprocess
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from motion import HOME


def client_test(robot, process):
    ns = '/industrial_arm/' + robot
    client = rclpy.create_node('industrial_smoke_' + robot)
    reports, joints, poses = [], [], []
    client.create_subscription(String, ns+'/status', lambda m: reports.append(m.data), 20)
    client.create_subscription(PoseStamped, ns+'/tool_pose', poses.append, 2)
    client.create_subscription(JointState, ns+'/joint_states', joints.append, 2)
    commands = client.create_publisher(String, ns+'/command', 1)
    goals = client.create_publisher(PoseStamped, ns+'/pose_goal', 1)
    angles = client.create_publisher(JointState, ns+'/joint_goal', 1)

    def wait(condition, timeout=6.):
        end = time.monotonic()+timeout
        while not condition():
            if process.poll() is not None or time.monotonic() > end:
                endpoints = [p.get_subscription_count() for p in (commands, goals, angles)]
                raise RuntimeError(f'ROS timeout for {robot}, received {reports}, {len(joints)} joints '
                                   f'and {len(poses)} poses, endpoints {endpoints}, {client.get_node_names()}')
            rclpy.spin_once(client, timeout_sec=.025)

    def send(pub, msg, expected):
        before = len(reports)
        pub.publish(msg)
        wait(lambda: any(s.startswith(expected) for s in reports[before:]))

    try:
        publishers = (commands, goals, angles)
        wait(lambda: len(joints) > 4 and poses and all(p.get_subscription_count() == 1 for p in publishers), 12.)
        goal = copy.deepcopy(poses[-1])
        goal.pose.position.y += .025
        goal.header.frame_id = 'unknown'
        send(goals, goal, 'rejected')
        goal.header.frame_id = 'base_link'
        send(goals, goal, 'accepted pose')
        wait(lambda: reports[-1] == 'completed')
        wait(lambda: abs(poses[-1].pose.position.y-goal.pose.position.y) < .0001)
        order = list(reversed(joints[-1].name))
        positions = np.deg2rad(HOME[robot]).copy()
        positions[0] += .08
        send(angles, JointState(name=order, position=positions[::-1].tolist()), 'accepted joint')
        wait(lambda: reports[-1] == 'completed')
        wait(lambda: np.max(np.abs(joints[-1].position-positions)) < .001)
        send(commands, String(data='home'), 'accepted joint')
        wait(lambda: reports[-1] == 'completed')
        send(commands, String(data='eight'), 'accepted eight')
        wait(lambda: max(np.abs(joints[-1].velocity)) > .05)
        send(commands, String(data='stop'), 'stopped')
        wait(lambda: max(np.abs(joints[-1].velocity)) < 1.e-4)
        print(robot, reports, 'PASS')
    finally:
        client.destroy_node()


def exercise(robot, client_delay):
    process = subprocess.Popen([sys.executable, str(Path(__file__).with_name('run.py')), '--ros', '--robot', robot])
    try:
        # Exercise both startup orders. Readiness is checked on actual traffic.
        time.sleep(client_delay)
        client_test(robot, process)
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            process.wait(timeout=8)
    if process.returncode:
        raise RuntimeError(f'ROS node exited with {process.returncode}')


if __name__ == '__main__':
    rclpy.init()
    try:
        for model, delay in zip(HOME, (0., 1.5)):
            exercise(model, delay)
    finally:
        rclpy.try_shutdown()
