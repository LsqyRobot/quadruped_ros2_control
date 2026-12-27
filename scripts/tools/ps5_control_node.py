#!/usr/bin/env python3
"""WSL-side ROS2 node for the PS5 DualSense gamepad.

Receives compact UDP state packets from `scripts/ps5_bridge_windows.py`
(Windows raw HID reader) and turns them into the unified `/control_input`
message plus RL StandUp Action calls:

  left stick Y  -> vx (forward / backward)
  left stick X  -> vy (left / right; left stick left = +vy left)
  right stick X -> rz (right stick right = negative/clockwise; left = +CCW)
  L2 + Cross(X) -> shared stand/down key, state-dependent (subscribes fsm_state/rl_phase):
                   PASSIVE or FIXEDDOWN -> StandUp Action (/rl_quadruped_controller/stand_up)
                   RL (stand_up/locomotion) -> command=2 -> FIXEDDOWN (lie down; cancels goal)
  L2 + Circle(O) -> PASSIVE       (command=1, twist=0)
  L2 + Square    -> FIXEDDOWN     (command=2, twist=0; explicit down)
  L2 + Triangle  -> cancel an active StandUp Action (if any), twist=0
  sticks released / UDP timeout -> zero twist (deadman); command unchanged.

Run WSL side first (same ROS_DOMAIN_ID as the RL controller, default 0):
    bash scripts/run_ps5_control.sh
Then on Windows:
    python \\\\wsl.localhost\\Ubuntu-22.04\\home\\lsqy_robot\\quadruped_ros2_control\\scripts\\ps5_bridge_windows.py
or run scripts\\run_ps5_bridge_windows.cmd.

UDP port default 39876; WSL node binds 0.0.0.0 so the Windows bridge can reach
the WSL2 IP.  The bridge always sends raw normalized stick values:
lx/rx +right, ly/ry +up, l2/r2 0..1, and raw button masks.
"""
from __future__ import annotations

import argparse
import json
import math
import socket
import time

import rclpy
from control_input_msgs.action import StandUp
from control_input_msgs.msg import Inputs
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

DEFAULT_UDP_PORT = 39876

# DualSense report button bits (raw report bytes 8/9/10, see bridge docstring).
BUTTON_SQUARE = 0x10
BUTTON_CROSS = 0x20
BUTTON_CIRCLE = 0x40
BUTTON_TRIANGLE = 0x80
BUTTON_HIGH_L1 = 0x01
BUTTON_HIGH_R1 = 0x02
BUTTON_HIGH_L2 = 0x04
BUTTON_HIGH_R2 = 0x08
BUTTON_HIGH_CREATE = 0x10
BUTTON_HIGH_MENU = 0x20
BUTTON_HIGH_L3 = 0x40
BUTTON_HIGH_R3 = 0x80


def deadzone(value: float, threshold: float) -> float:
    """Radial-per-axis deadzone with rescaling to keep full range."""
    if threshold <= 0.0:
        return max(-1.0, min(1.0, value))
    value = max(-1.0, min(1.0, float(value)))
    if abs(value) <= threshold:
        return 0.0
    scaled = (abs(value) - threshold) / (1.0 - threshold)
    return math.copysign(min(1.0, scaled), value)


class Ps5ControlNode(Node):
    def __init__(self, args):
        super().__init__('ps5_control_node')
        self.args = args
        self.deadzone = float(args.deadzone)
        self.vx_max = float(args.vx_max)
        self.vy_max = float(args.vy_max)
        self.rz_max = float(args.rz_max)
        self.timeout = float(args.timeout)

        self.pub = self.create_publisher(Inputs, '/control_input', 10)
        self.action_client = ActionClient(self, StandUp, '/rl_quadruped_controller/stand_up')

        # Controller state feedback used for the state-dependent L2+X stand/down toggle.
        self._fsm_state = None       # 'passive' | 'fixed down' | 'rl'
        self._rl_phase = ''          # 'stand_up' | 'locomotion' | ''
        state_qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(String, '/rl_quadruped_controller/fsm_state', self._on_fsm_state, state_qos)
        self.create_subscription(String, '/rl_quadruped_controller/rl_phase', self._on_rl_phase, state_qos)

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(('0.0.0.0', int(args.port)))
        self.sock.setblocking(False)

        self._state = None
        self._last_rx = 0.0
        self._was_fresh = False
        self._prev_combos = set()
        self._command_pulse = 0
        self._pending_command = 0

        self._goal_handle = None
        self._stand_pending = False
        self._last_feedback_phase = None

        self.timer = self.create_timer(1.0 / float(args.rate), self._tick)
        self.get_logger().info(
            'PS5 node ready: UDP 0.0.0.0:%d -> /control_input (Header+command+Twist), StandUp Action'
            % int(args.port))
        self.get_logger().info(
            'Mapping: left stick= vx/vy, right stick X=rz; L2+X=StandUp when PASSIVE/FIXEDDOWN, '
            'FIXEDDOWN (down) when RL; L2+O=PASSIVE, L2+Square=FIXEDDOWN, L2+Triangle=cancel StandUp; '
            'deadzone=%.2f, max(vx,vy,rz)=(%.2f,%.2f,%.2f)'
            % (self.deadzone, self.vx_max, self.vy_max, self.rz_max))

    # ----------------------------------------------------------- state feedback
    def _on_fsm_state(self, msg):
        state = str(msg.data).strip()
        if state != self._fsm_state:
            self._fsm_state = state
            self.get_logger().info('fsm_state: %s' % state)

    def _on_rl_phase(self, msg):
        phase = str(msg.data).strip()
        if phase != self._rl_phase:
            self._rl_phase = phase
            if phase:
                self.get_logger().info('rl_phase: %s' % phase)

    # --------------------------------------------------------------- UDP input
    def _drain_udp(self):
        while True:
            try:
                data, _addr = self.sock.recvfrom(4096)
            except BlockingIOError:
                return
            except OSError:
                return
            try:
                state = json.loads(data.decode('utf-8'))
                state['lx'] = float(state.get('lx', 0.0))
                state['ly'] = float(state.get('ly', 0.0))
                state['rx'] = float(state.get('rx', 0.0))
                state['ry'] = float(state.get('ry', 0.0))
                state['l2'] = float(state.get('l2', 0.0))
                state['r2'] = float(state.get('r2', 0.0))
                for key in ('b', 'bh', 'bm', 'dpad'):
                    state[key] = int(state.get(key, 0))
            except Exception:  # malformed datagram: ignore
                continue
            if self._state is None:
                self.get_logger().info('PS5 bridge connected (UDP state received)')
            self._state = state
            self._last_rx = time.monotonic()

    # ------------------------------------------------------------- action calls
    def _request_stand_up(self):
        if self._stand_pending or self._goal_handle is not None:
            self.get_logger().info('L2+X ignored: StandUp goal already pending/active')
            return
        if not self.action_client.server_is_ready():
            self.get_logger().warn('L2+X: StandUp action server not ready (is the RL controller running?)')
            return
        self._stand_pending = True
        self.get_logger().info('L2+X -> StandUp Action goal')
        future = self.action_client.send_goal_async(StandUp.Goal(), feedback_callback=self._on_feedback)
        future.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, future):
        self._stand_pending = False
        try:
            goal_handle = future.result()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn('StandUp send_goal failed: %s' % exc)
            return
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().warn('StandUp goal rejected')
            return
        self._goal_handle = goal_handle
        self.get_logger().info('StandUp goal accepted; running stand_up -> locomotion')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._on_result)

    def _on_feedback(self, feedback_msg):
        fb = feedback_msg.feedback
        phase = getattr(fb, 'phase', '')
        if phase and phase != self._last_feedback_phase:
            self._last_feedback_phase = phase
            self.get_logger().info(
                'StandUp feedback: phase=%s fsm=%s elapsed=%.2f s gz=%.3f err=%.3f'
                % (phase, getattr(fb, 'fsm_state', '?'), getattr(fb, 'elapsed_sec', 0.0),
                   getattr(fb, 'projected_gravity_z', 0.0), getattr(fb, 'joint_error', 0.0)))

    def _on_result(self, future):
        self._goal_handle = None
        self._last_feedback_phase = None
        try:
            wrapped = future.result()
            result = wrapped.result
            self.get_logger().info(
                'StandUp finished: success=%s message=%r' % (bool(result.success), result.message))
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn('StandUp result error: %s' % exc)

    def _cancel_stand_up(self, reason: str):
        if self._goal_handle is not None:
            self.get_logger().info('Cancel StandUp goal (%s)' % reason)
            self._goal_handle.cancel_goal_async()
        elif self._stand_pending:
            self.get_logger().info('StandUp goal pending during %s; cannot cancel yet' % reason)

    # --------------------------------------------------------------- main tick
    def _tick(self):
        self._drain_udp()
        now = time.monotonic()
        fresh = self._state is not None and (now - self._last_rx) <= self.timeout
        if not fresh:
            if self._was_fresh:
                self.get_logger().warn(
                    'PS5 bridge timeout (>%.2f s): zeroing twist (command unchanged)' % self.timeout)
            self._was_fresh = False
            self._prev_combos = set()
            self._command_pulse = 0
            self._publish(0, 0.0, 0.0, 0.0)
            return
        if not self._was_fresh:
            self._was_fresh = True
            self.get_logger().info('PS5 control active (twist from bridge, timeout=%.2f s)' % self.timeout)

        state = self._state
        l2 = bool(state.get('bh', 0) & BUTTON_HIGH_L2) or state.get('l2', 0.0) >= 0.5
        low = state.get('b', 0)
        combos = {
            'stand': l2 and bool(low & BUTTON_CROSS),
            'passive': l2 and bool(low & BUTTON_CIRCLE),
            'fixed_down': l2 and bool(low & BUTTON_SQUARE),
            'cancel': l2 and bool(low & BUTTON_TRIANGLE),
        }
        rising = {name for name, active in combos.items() if active and name not in self._prev_combos}
        self._prev_combos = {name for name, active in combos.items() if active}

        # Priority when several face buttons are pressed together:
        # PASSIVE > FIXEDDOWN > cancel StandUp > StandUp.
        if 'passive' in rising:
            self._pending_command = 1
            self._command_pulse = 3
            self._cancel_stand_up('L2+O PASSIVE')
            self.get_logger().info('L2+O -> PASSIVE (command=1)')
        elif 'fixed_down' in rising:
            self._pending_command = 2
            self._command_pulse = 3
            self._cancel_stand_up('L2+Square FIXEDDOWN')
            self.get_logger().info('L2+Square -> FIXEDDOWN (command=2)')
        elif 'cancel' in rising:
            self._cancel_stand_up('L2+Triangle')
        elif 'stand' in rising:
            self._handle_l2_cross()

        if self._command_pulse > 0:
            command = self._pending_command
            self._command_pulse -= 1
            if self._command_pulse == 0:
                self._pending_command = 0
            self._publish(command, 0.0, 0.0, 0.0)
            return

        lx = deadzone(state.get('lx', 0.0), self.deadzone)
        ly = deadzone(state.get('ly', 0.0), self.deadzone)
        rx = deadzone(state.get('rx', 0.0), self.deadzone)
        # Bridge axes: lx/rx +right, ly +up/forward.  Standard body frame:
        # vx +forward, vy +left, rz +CCW/left.
        vx = ly * self.vx_max
        vy = -lx * self.vy_max
        rz = -rx * self.rz_max
        self._publish(0, vx, vy, rz)

    def _handle_l2_cross(self):
        """L2+Cross(X): stand when passive/fixed down, lie down (FIXEDDOWN) when RL."""
        fsm_state = self._fsm_state
        phase = self._rl_phase
        if fsm_state in ('passive', 'fixed down'):
            self._request_stand_up()
        elif fsm_state == 'rl':
            self._pending_command = 2
            self._command_pulse = 3
            self._cancel_stand_up('L2+X while RL (%s) -> FIXEDDOWN' % (phase or 'rl'))
            self.get_logger().info(
                'L2+X in RL%s -> FIXEDDOWN (command=2, down)'
                % ((' / ' + phase) if phase else ''))
        else:
            self.get_logger().warn(
                'L2+X ignored: fsm_state=%r not available yet (waiting for '
                '/rl_quadruped_controller/fsm_state)' % fsm_state)

    def _publish(self, command: int, vx: float, vy: float, rz: float):
        msg = Inputs()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base'
        msg.command = int(command)
        msg.twist.linear.x = float(vx)
        msg.twist.linear.y = float(vy)
        msg.twist.linear.z = 0.0
        msg.twist.angular.x = 0.0
        msg.twist.angular.y = 0.0
        msg.twist.angular.z = float(rz)
        self.pub.publish(msg)

    def shutdown(self):
        self._cancel_stand_up('node shutdown')
        try:
            self.timer.cancel()
            self.sock.close()
        except Exception:
            pass


def parse_args():
    parser = argparse.ArgumentParser(description='WSL ROS2 node for PS5 DualSense control of Go2')
    parser.add_argument('--port', type=int, default=DEFAULT_UDP_PORT, help='UDP port (default 39876)')
    parser.add_argument('--vx-max', type=float, default=0.60, help='max forward/back speed (m/s), default 0.6')
    parser.add_argument('--vy-max', type=float, default=0.40, help='max lateral speed (m/s), default 0.4')
    parser.add_argument('--rz-max', type=float, default=0.60, help='max yaw rate (rad/s), default 0.6')
    parser.add_argument('--deadzone', type=float, default=0.25, help='stick deadzone (default 0.25; covers idle drift)')
    parser.add_argument('--timeout', type=float, default=0.35, help='bridge timeout before zeroing twist (s)')
    parser.add_argument('--rate', type=float, default=50.0, help='/control_input publish rate (Hz)')
    return parser.parse_args()


def main():
    args = parse_args()
    rclpy.init()
    node = Ps5ControlNode(args)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
