"""Local ROS peers for the independent simulation and its interactive client."""

import contextlib
import fcntl
import os
import signal
import subprocess
import time

import rclpy
from control_msgs.msg import JointJog
from geometry_msgs.msg import Twist
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

from ocs2_wheel_arm_controller.action import OpenDoor
from ocs2_wheel_arm_controller.msg import WheelArmState
from model import ROOT

LAUNCH = ['ros2', 'launch', '-n', 'ocs2_wheel_arm_controller', 'door.launch.py']


@contextlib.contextmanager
def domain_lock():
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('source scripts/wheel_arm_env.sh first')
    # Builds in different directories still share the same ROS graph.
    path = ROOT / 'build/rsi' / ('wheel-arm-domain-' + str(int(os.environ['ROS_DOMAIN_ID'])) + '.lock')
    path.parent.mkdir(exist_ok=True, parents=True)
    with path.open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError('wheel-arm simulator already running in this domain') from None
        yield


def stop_process(process):
    """Signal only this launch group. Do not stop existing ROS processes or the daemon."""
    for sig, timeout in ((signal.SIGINT, 9.), (signal.SIGTERM, 4.), (signal.SIGKILL, 2.)):
        try:
            if sig == signal.SIGINT:
                process.send_signal(sig)  # launch -n forwards the interrupt exactly once
            else:
                os.killpg(process.pid, sig)
        except ProcessLookupError:
            break
        try:
            process.wait(timeout=timeout)
            break
        except subprocess.TimeoutExpired:
            continue
    process.wait(timeout=2.)


class Client(Node):
    def __init__(self):
        super().__init__('wheel_arm_client')
        self.state = None
        self.received = 0.
        self.ready_since = None
        self.states = self.create_subscription(WheelArmState, '/wheel_arm/state', self.on_state, 5)
        self.base = self.create_publisher(Twist, '/wheel_arm/cmd_vel', 1)
        self.jog = self.create_publisher(JointJog, '/wheel_arm/arm_jog', 1)
        self.action = ActionClient(self, OpenDoor, '/wheel_arm/open_door')
        self.process = None

    def on_state(self, msg):
        self.state = msg
        self.received = time.monotonic()

    def send(self, vx=0., wz=0., joint=None, velocity=0.):
        cmd = Twist()
        cmd.linear.x = float(vx)
        cmd.angular.z = float(wz)
        self.base.publish(cmd)
        jog = JointJog()
        jog.header.stamp = self.get_clock().now().to_msg()
        if joint:
            jog.joint_names = [joint]
            jog.velocities = [float(velocity)]
        self.jog.publish(jog)

    def wait(self, condition, seconds, event):
        end = time.monotonic() + seconds
        while not condition():
            if self.process and self.process.poll() is not None:
                raise RuntimeError(f'ROS launch exited during {event}')
            if time.monotonic() >= end:
                raise TimeoutError(f'timeout waiting for {event}')
            rclpy.spin_once(self, timeout_sec=.02)

    def result(self, future, timeout=5.):
        self.wait(future.done, timeout, 'ROS response')
        return future.result()

    def ready(self):
        # The simulator clock starts before DDS discovery. A first sample at
        # t=2 s says nothing about how long this client has seen the server.
        if (self.state is None or time.monotonic() - self.received > .20
                or not self.action.server_is_ready() or not self.base.get_subscription_count()
                or not self.jog.get_subscription_count()):
            self.ready_since = None
            return False
        if self.ready_since is None:
            self.ready_since = self.received, self.state.sim_time
        wall, sim = self.ready_since
        return self.received - wall >= .30 and self.state.sim_time - sim >= .30


@contextlib.contextmanager
def simulation(out, client_type=Client, scene=None):
    with domain_lock():
        out.mkdir(parents=True, exist_ok=True)
        with (out / 'launch.log').open('w') as log:
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
            node = client_type()
            try:
                command = LAUNCH if not scene else LAUNCH + ['scene:=' + str(scene)]
                node.process = subprocess.Popen(command, start_new_session=True,
                                                stdout=log, stderr=subprocess.STDOUT)
                print(f"ROS_DOMAIN_ID={os.environ['ROS_DOMAIN_ID']}  {out / 'launch.log'}", flush=True)
                node.wait(node.ready, 45., 'wheel_arm state, action and manual topics')
                yield node
            finally:
                if node.process:
                    stop_process(node.process)
                node.action.destroy()
                node.destroy_node()
                rclpy.try_shutdown()
