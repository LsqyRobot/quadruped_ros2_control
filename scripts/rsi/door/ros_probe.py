"""Exercise the installed ros2_control plugins through public ROS 2 interfaces."""

import contextlib
import math
import time
from itertools import groupby

from action_msgs.msg import GoalStatus
from controller_manager_msgs.srv import ListControllers, SwitchController
from control_msgs.msg import JointJog

from model import ARM, WHEELS
from ros_client import Client, OpenDoor, simulation
from validate import PHASES, save


def check(condition, reason):
    if not condition:
        raise RuntimeError(reason)


class Probe(Client):
    def __init__(self):
        self.trace = []
        self.wall = []
        self.feedback = []
        super().__init__()

    def on_state(self, msg):
        super().on_state(msg)
        self.trace.append(msg)
        self.wall.append(self.received)

    def goal(self):
        def on_feedback(msg):
            self.feedback.append(msg.feedback)
        return self.result(self.action.send_goal_async(OpenDoor.Goal(), feedback_callback=on_feedback))

    def check_interfaces(self):
        service = self.create_client(ListControllers, '/controller_manager/list_controllers')
        check(service.wait_for_service(timeout_sec=5.), 'controller_manager unavailable')
        end = time.monotonic() + 10.
        while True:
            response = self.result(service.call_async(ListControllers.Request()))
            active = {c.name: c for c in response.controller if c.state == 'active'}
            if set(active) == {'wheel_arm', 'joint_state_broadcaster'}:
                break
            check(time.monotonic() < end, 'controllers did not become active')
            index = len(self.trace)
            self.wait(lambda: len(self.trace) > index, 2., 'heartbeat')
        expected = {w + '/velocity' for w in WHEELS} | {a[0] + '/position' for a in ARM}
        check(set(active['wheel_arm'].claimed_interfaces) == expected, 'wrong command interfaces')
        check(not active['joint_state_broadcaster'].claimed_interfaces, 'unexpected commands')
        check(not any(n == '/control_input' for n, _ in self.get_topic_names_and_types()), 'shared FSM input')
        return sorted(expected)

    def manual(self):
        start = self.state
        deadline = time.monotonic() + 4.
        while self.state.sim_time - start.sim_time < .40:
            check(time.monotonic() < deadline, 'manual motion timeout')
            self.send(.10, 0., 'wrist_roll', .25)
            index = len(self.trace)
            self.wait(lambda: len(self.trace) > index, 1., 'manual heartbeat')
        active = self.state
        check(active.phase == 'manual' and min(active.wheel_command) > 0., 'no wheel command')
        check(active.arm_command[5] - start.arm_command[5] > .04, 'no wrist command')
        last_send = time.monotonic()
        self.wait(lambda: self.state.phase == 'idle' and not any(self.state.wheel_command),
                  1.2, 'manual command expiry')
        deadman = time.monotonic() - last_send
        stop = self.state
        self.wait(lambda: self.state.sim_time > stop.sim_time + .45, 3., 'coast to stop')
        dx = self.state.base_xyz_rpy[0] - start.base_xyz_rpy[0]
        roll = self.state.arm_position[5] - start.arm_position[5]
        check(.02 < dx < .13 and .04 < roll < .25, 'no measured simultaneous base + arm motion')
        check(self.state.base_speed < .03 and tuple(self.state.arm_command) == tuple(stop.arm_command), 'stale command')
        check(deadman < .55, 'manual expiry too late')
        self.send(math.nan, 1., 'not_a_joint', .45)
        self.jog.publish(JointJog(joint_names=['elbow', 'elbow'], velocities=[.4, .4]))
        self.wait(lambda: self.state.sim_time > stop.sim_time + .85, 3., 'invalid inputs')
        check(not any(self.state.wheel_command) and tuple(self.state.arm_command) == tuple(stop.arm_command),
              'invalid input accepted')
        check(all(s.phase != 'manual' for s in self.trace if s.sim_time > stop.sim_time),
              'transient movement after expiry')
        return dict(dx_m=dx, wrist_rad=roll, expiry_observed_s=deadman)

    def drive_and_jog(self):
        def hold(seconds, send):
            started = self.state
            while self.state.sim_time - started.sim_time < seconds:
                send()
                t = self.state.sim_time
                self.wait(lambda: self.state.sim_time > t, 1., 'manual control feedback')
            self.send()
            t = self.state.sim_time
            self.wait(lambda: self.state.sim_time > t + .4, 2., 'key release')
            check(self.state.phase == 'idle' and not any(self.state.wheel_command)
                  and self.state.base_speed < .03, 'did not stop after key release')
            return started

        start = hold(.36, lambda: self.send(-.16))
        reverse = self.state.base_xyz_rpy[0] - start.base_xyz_rpy[0]
        check(-.10 < reverse < -.03, 'reverse motion')
        turns, jogs = [], []
        for sign in (1., -1.):
            start = hold(.72, lambda: self.send(0., sign * .40))
            yaw = self.state.base_xyz_rpy[5] - start.base_xyz_rpy[5]
            check(.18 < yaw * sign < .42, 'measured turn too small or wrong direction')
            turns.append(yaw)
        # Deliberately reorder and reverse the joint names. Each joint must
        # move in the requested direction, regardless of its index in the jog.
        for sign in (1., -1.):
            speeds = [sign * v for v in (.22, -.18, .21, -.22, .20, -.24)]
            msg = JointJog(joint_names=[a[0] for a in reversed(ARM)], velocities=speeds[::-1])
            start = hold(.28, lambda: self.jog.publish(msg))
            measured = self.state.arm_position - start.arm_position
            check(all(.18 < dq / v < .42 for dq, v in zip(measured, speeds)), 'joint order or direction')
            jogs.append(measured.tolist())
        return dict(reverse_m=reverse, yaw_rad=turns, measured_rad=jogs)

    def deactivate(self):
        service = self.create_client(SwitchController, '/controller_manager/switch_controller')
        check(service.wait_for_service(timeout_sec=5.), 'cannot switch controllers')

        def switch(active):
            request = SwitchController.Request(strictness=SwitchController.Request.STRICT)
            request.timeout.sec = 3
            if active:
                request.activate_controllers = ['wheel_arm']
            else:
                request.deactivate_controllers = ['wheel_arm']
            check(self.result(service.call_async(request)).ok, 'controller switch failed')

        goal = self.goal()
        check(goal.accepted, 'lifecycle test goal rejected')
        future = goal.get_result_async()
        self.wait(lambda: self.state.phase == 'approach' and min(self.state.wheel_command) > .40,
                  4., 'motion before deactivation')
        switch(False)
        result = self.result(future)
        check(result.status == GoalStatus.STATUS_ABORTED and not result.result.success, 'goal survived deactivation')
        self.send(-.20, .40, 'shoulder', .30)
        check(not self.goal().accepted, 'inactive controller accepted a goal')
        switch(True)
        self.wait(lambda: self.state.phase == 'idle' and self.state.base_speed < .03, 2., 'reactivation')
        check(not any(self.state.wheel_command), 'stale input after reactivation')
        return dict(status=result.status, message=result.result.message)

    def cancel(self):
        goal = self.goal()
        check(goal.accepted, 'first goal rejected')
        future = goal.get_result_async()
        self.wait(lambda: self.state.phase == 'approach' and min(self.state.wheel_command) > .40,
                  4., 'moving approach')
        check(not self.goal().accepted, 'concurrent goal accepted')
        self.send(-.25, -.45, 'wrist_roll', -.45)
        response = self.result(goal.cancel_goal_async())
        check(len(response.goals_canceling) == 1, 'cancel not accepted')
        result = self.result(future)
        check(result.status == GoalStatus.STATUS_CANCELED and not result.result.success, 'wrong cancel result')
        t = self.state.sim_time
        self.wait(lambda: self.state.sim_time > t + .5, 3., 'cancel stop')
        check(self.state.phase == 'canceled' and self.state.base_speed < .03
              and not any(self.state.wheel_command), 'cancel did not stop')
        return dict(status=result.status, x_m=self.state.base_xyz_rpy[0], speed_mps=self.state.base_speed)

    def open_door(self):
        self.feedback.clear()
        begin = len(self.trace)
        goal = self.goal()
        check(goal.accepted, 'retry after cancel rejected')
        result = self.result(goal.get_result_async(), 45.)
        check(result.status == GoalStatus.STATUS_SUCCEEDED and result.result.success, result.result.message)
        self.wait(lambda: self.state.phase == 'done', 1., 'terminal snapshot')
        rows = self.trace[begin:]
        phases = [k for k, _ in groupby(f.phase for f in self.feedback)]
        check(phases == PHASES[1:-1] and len(self.feedback) > 100, 'missing action feedback')
        check(max(s.handle_angle for s in rows) >= math.radians(18.), 'lever evidence')
        check(max(s.contact_force for s in rows) > .5 and max(s.collision_force for s in rows) < .1, 'contact')
        check(math.degrees(result.result.door_angle) >= 60., 'closed door at success')
        check(all(not any(s.wheel_command) and s.base_speed < .03 and s.contact_force < .1
                  and abs(s.handle_angle) < math.radians(5.) and s.door_angle >= math.radians(60.)
                  for s in rows if s.sim_time > self.state.sim_time - .9), 'unstable finish')
        retry = self.goal()
        if retry.accepted:
            rejected = self.result(retry.get_result_async())
            check(rejected.status == GoalStatus.STATUS_ABORTED and not rejected.result.success,
                  'restarted on an open door')
        return dict(status=result.status, phases=phases, feedback=len(self.feedback),
                    door_deg=math.degrees(result.result.door_angle),
                    max_lever_deg=math.degrees(max(s.handle_angle for s in rows)),
                    elapsed_s=self.state.sim_time - rows[0].sim_time)


@contextlib.contextmanager
def recorded_probe(out, scene=None):
    """Retain the received samples, including failures. Only bounded tests record."""
    with simulation(out, Probe, scene) as node:
        try:
            yield node
        finally:
            frames = []
            for received, sample in zip(node.wall, node.trace):
                frame = {'wall_s': received - node.wall[0]}
                for name in sample.get_fields_and_field_types():
                    value = getattr(sample, name)
                    frame[name] = value.tolist() if hasattr(value, 'tolist') else value
                frames.append(frame)
            save(out / 'states.json', frames)


def smoke(out):
    out.mkdir(parents=True)
    report = dict(passed=False)
    try:
        with recorded_probe(out) as node:
            for step in ('check_interfaces', 'manual', 'drive_and_jog', 'deactivate', 'cancel', 'open_door'):
                report[step] = getattr(node, step)()
                print(step, report[step], flush=True)
        report['passed'] = True
    except Exception as error:
        report['error'] = str(error)
        raise
    finally:
        save(out / 'smoke.json', report)
    return True
