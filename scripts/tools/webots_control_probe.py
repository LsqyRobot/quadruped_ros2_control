#!/usr/bin/env python3
"""Check that Webots RL locomotion follows /control_input and stops on zero.

Used by scripts/run_webots_smoke.sh after the StandUp Action has succeeded.
It publishes the unified Inputs message (Header + command + body-frame Twist)
to /control_input at a fixed rate, then reads the world-frame base position from
the WebotsGo2System debug odometer lines in the launch log.
"""
from __future__ import annotations

import argparse
import math
import re
import sys
import time

import rclpy
from control_input_msgs.msg import Inputs
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from std_msgs.msg import String

POS_RE = re.compile(
    r'odometer: position=\(([-+0-9.eE]+), ([-+0-9.eE]+), ([-+0-9.eE]+)\)')


def read_last_position(log_path):
    try:
        text = open(log_path, errors='replace').read()
    except OSError:
        return None
    matches = POS_RE.findall(text)
    if not matches:
        return None
    return tuple(float(x) for x in matches[-1])


class WebotsControlProbe(Node):
    def __init__(self, rate_hz):
        super().__init__('webots_control_probe')
        self.pub = self.create_publisher(Inputs, '/control_input', 10)
        state_qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.fsm_state = None
        self.rl_phase = ''
        self.orientation = None
        self.create_subscription(String, '/rl_quadruped_controller/fsm_state', self._on_state, state_qos)
        self.create_subscription(String, '/rl_quadruped_controller/rl_phase', self._on_phase, state_qos)
        self.create_subscription(Imu, '/imu_sensor_broadcaster/imu', self._on_imu, 10)
        self.period = 1.0 / float(rate_hz)

    def _on_state(self, msg):
        self.fsm_state = msg.data.strip()

    def _on_phase(self, msg):
        self.rl_phase = msg.data.strip()

    def _on_imu(self, msg):
        self.orientation = msg.orientation

    def yaw(self):
        if self.orientation is None:
            return 0.0
        q = self.orientation
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.01)
            time.sleep(max(0.0, self.period - 0.01))

    def publish_for(self, seconds, vx=0.0, vy=0.0, rz=0.0):
        end = time.monotonic() + seconds
        sent = 0
        while time.monotonic() < end:
            msg = Inputs()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'base'
            msg.command = 0
            msg.twist.linear.x = float(vx)
            msg.twist.linear.y = float(vy)
            msg.twist.linear.z = 0.0
            msg.twist.angular.x = 0.0
            msg.twist.angular.y = 0.0
            msg.twist.angular.z = float(rz)
            self.pub.publish(msg)
            sent += 1
            rclpy.spin_once(self, timeout_sec=0.005)
            time.sleep(self.period)
        return sent


def main():
    parser = argparse.ArgumentParser(description='Webots /control_input walk + stop probe')
    parser.add_argument('--log', required=True, help='Webots launch log containing odometer debug lines')
    parser.add_argument('--vx', type=float, default=0.5, help='forward command (m/s), default 0.5')
    parser.add_argument('--walk-seconds', type=float, default=3.0)
    parser.add_argument('--rate', type=float, default=20.0)
    parser.add_argument('--min-distance', type=float, default=0.15, help='minimum XY displacement (m)')
    parser.add_argument('--startup-timeout', type=float, default=20.0)
    args = parser.parse_args()

    rclpy.init()
    probe = WebotsControlProbe(args.rate)
    try:
        deadline = time.monotonic() + args.startup_timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(probe, timeout_sec=0.05)
            if probe.fsm_state == 'rl' and probe.rl_phase == 'locomotion':
                break
            time.sleep(0.05)
        if probe.fsm_state != 'rl' or probe.rl_phase != 'locomotion':
            print('FAIL: controller not in RL locomotion before walk:', probe.fsm_state, probe.rl_phase)
            return 1

        # Wait for at least one odometer line before the walk, then settle at zero.
        p0 = read_last_position(args.log)
        probe.publish_for(0.8, vx=0.0)
        p0 = read_last_position(args.log) or p0
        if p0 is None:
            print('FAIL: no odometer position lines in', args.log)
            return 1
        print('start odometer:', p0)
        yaw0 = probe.yaw()
        sent = probe.publish_for(args.walk_seconds, vx=args.vx)
        probe.publish_for(1.5, vx=0.0)
        p1 = read_last_position(args.log)
        print('end odometer:', p1)
        if p1 is None:
            print('FAIL: no odometer position after walk')
            return 1
        probe.spin_for(0.2)
        yaw1 = probe.yaw()
        dx = p1[0] - p0[0]
        dy = p1[1] - p0[1]
        dz = p1[2] - p0[2]
        dist = math.hypot(dx, dy)
        # The base may have yawed while collapsing / standing up (the stand-up policy
        # has no yaw target), so project the world-frame displacement onto the robot's
        # IMU yaw frame: +body_x should be the forward command direction.
        yaw = 0.5 * (yaw0 + yaw1)
        body_x = math.cos(yaw) * dx + math.sin(yaw) * dy
        body_y = -math.sin(yaw) * dx + math.cos(yaw) * dy
        print('sent=%d vx=%.2f walk=%.2fs dx=%.3f dy=%.3f dz=%.3f dist=%.3f yaw0=%.2f yaw1=%.2f body_x=%.3f body_y=%.3f' %
              (sent, args.vx, args.walk_seconds, dx, dy, dz, dist, yaw0, yaw1, body_x, body_y))
        # ... require clear forward motion in the body frame and return to zero
        # command without losing RL locomotion.
        probe.spin_for(0.3)
        print('state after stop: fsm=%s phase=%s' % (probe.fsm_state, probe.rl_phase))
        if dist < args.min_distance:
            print('FAIL: base did not move enough (dist %.3f < %.3f)' % (dist, args.min_distance))
            return 1
        if body_x <= 0.0:
            print('FAIL: forward command did not move base in body +x (body_x=%.3f)' % body_x)
            return 1
        if probe.fsm_state != 'rl' or probe.rl_phase != 'locomotion':
            print('FAIL: controller left RL locomotion after stop')
            return 1
        print('WEBOTS_WALK_OK body_x=%.3f dist=%.3f' % (body_x, dist))
        return 0
    finally:
        probe.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    sys.exit(main())
