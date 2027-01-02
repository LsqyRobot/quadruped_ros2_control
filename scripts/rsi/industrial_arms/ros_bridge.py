"""Optional ROS 2 interface to one simulation. No hardware interfaces, no /control_input."""

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from scipy.spatial.transform import Rotation

from motion import Arm, DT, checked, curve, joint_plan, pose_plan


class ArmNode(Node):
    def __init__(self, robot):
        super().__init__('simulator', namespace='/industrial_arm/' + robot)
        self.arm = Arm(robot)
        self.state_pub = self.create_publisher(JointState, 'joint_states', 2)
        self.tool_pub = self.create_publisher(PoseStamped, 'tool_pose', 2)
        self.report = self.create_publisher(String, 'status', 10)
        self.create_subscription(PoseStamped, 'pose_goal', self.pose_goal, 1)
        self.create_subscription(JointState, 'joint_goal', self.joint_goal, 1)
        self.create_subscription(String, 'command', self.command, 1)
        self.create_timer(DT, self.tick)
        self.get_logger().info(f'{self.get_namespace()} simulation ready | {self.arm.model.names}')

    def notify(self, message):
        self.report.publish(String(data=message))
        self.get_logger().info(message)

    def submit(self, make):
        try:
            plan = make()
            self.arm.start(plan)
            self.notify(f'accepted {plan.name}')
        except (ValueError, RuntimeError) as exc:
            self.notify(f'rejected {exc}')

    def command(self, msg):
        cmd = msg.data.strip()
        if cmd == 'stop':
            self.arm.stop()
            self.notify('stopped')
        elif cmd == 'home':
            self.submit(lambda: joint_plan(self.arm.state, self.arm.home))
        elif cmd in ('circle', 'eight'):
            self.submit(lambda: curve(self.arm.state, self.arm.robot, cmd))
        else:
            self.notify('rejected command must be stop, home, circle or eight')

    def pose_goal(self, msg):
        def make():
            if msg.header.frame_id != 'base_link':
                raise ValueError('frame_id must be base_link')
            p, r = msg.pose.position, msg.pose.orientation
            q = checked([r.x, r.y, r.z, r.w], 4)
            if abs(np.linalg.norm(q)-1.) > 1.e-4:
                raise ValueError('expected a unit quaternion')
            return pose_plan(self.arm.state, [p.x, p.y, p.z], Rotation.from_quat(q).as_matrix())
        self.submit(make)

    def joint_goal(self, msg):
        def make():
            names = self.arm.model.names
            if len(msg.name) != len(names) or set(msg.name) != set(names) or msg.velocity or msg.effort:
                raise ValueError('expected all six named positions only')
            pos = checked(msg.position, len(names))
            return joint_plan(self.arm.state, [pos[msg.name.index(name)] for name in names])
        self.submit(make)

    def tick(self):
        moving = self.arm.busy
        if not self.arm.fault:
            try:
                self.arm.advance()
                if moving and not self.arm.busy:
                    self.notify('completed')
            except (ValueError, RuntimeError) as exc:
                self.notify(f'fault {exc}')
        s = self.arm.state
        joint = JointState()
        joint.header.stamp = self.get_clock().now().to_msg()
        joint.header.frame_id = 'base_link'
        joint.name = self.arm.model.names
        joint.position, joint.velocity, joint.effort = s.q.tolist(), s.v.tolist(), s.tau.tolist()
        self.state_pub.publish(joint)
        pose = PoseStamped()
        pose.header = joint.header
        p, r = pose.pose.position, pose.pose.orientation
        p.x, p.y, p.z = s.tcp.p.tolist()
        r.x, r.y, r.z, r.w = Rotation.from_matrix(s.tcp.r.copy()).as_quat().tolist()
        self.tool_pub.publish(pose)


def serve(robot):
    rclpy.init(args=[])
    node = ArmNode(robot)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.arm.stop()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0
