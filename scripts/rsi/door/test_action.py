"""Opt-in, isolated ROS 2 checks of actions during physical contact."""

import math
import os

import pytest

pytestmark = pytest.mark.skipif(os.getenv('WHEEL_ARM_ROS_TEST') != '1',
                                reason='starts the isolated ROS 2 wheel-arm simulator')


def check_hold(node, phase, seconds=1.):
    node.wait(lambda: node.state.phase == phase, 1., phase)
    start = node.state
    index = len(node.trace)
    node.wait(lambda: node.state.sim_time >= start.sim_time + seconds, 2. * seconds + 2., 'hold')
    rows = node.trace[index:]
    assert len(rows) >= 20 * seconds
    for row in rows:
        assert row.phase == phase and not any(row.wheel_command)
        assert tuple(row.arm_command) == tuple(start.arm_command)
        assert row.collision_force <= .1 and 0. <= row.contact_force <= 35.
    assert max(row.base_speed for row in rows[-5:]) < .03
    return rows


@pytest.mark.parametrize('phase', ['approach', 'press', 'push', 'release', 'settle'])
def test_cancel_at_phase(phase, tmp_path):
    from action_msgs.msg import GoalStatus
    from ros_probe import recorded_probe

    with recorded_probe(tmp_path) as node:
        assert node.wall[-1] - node.wall[0] >= .30
        assert node.state.sim_time - node.trace[0].sim_time >= .30
        goal = node.goal()
        assert goal.accepted
        future = goal.get_result_async()

        def reached():
            state = node.state
            if state.phase != phase:
                return False
            if phase == 'approach':
                return min(state.wheel_command) > .4
            if phase == 'press':
                return state.contact_force > .5 and state.handle_angle > math.radians(18.)
            if phase == 'push':
                return state.contact_force > .5 and state.door_angle > math.radians(25.)
            return True

        node.wait(reached, 40., phase)
        response = node.result(goal.cancel_goal_async())
        assert len(response.goals_canceling) == 1
        result = node.result(future)
        assert result.status == GoalStatus.STATUS_CANCELED and not result.result.success
        held = check_hold(node, 'canceled')
        print(f'{phase}: canceled, final force {held[-1].contact_force:.2f} N')


@pytest.mark.parametrize('fault', ['blocked', 'missing'])
def test_fault_aborts(fault, tmp_path):
    from action_msgs.msg import GoalStatus
    from model import Case, scene
    from ros_probe import recorded_probe

    xml = tmp_path / 'door.xml'
    scene(xml, Case(**{fault: True}))
    with recorded_probe(tmp_path, xml) as node:
        goal = node.goal()
        assert goal.accepted
        result = node.result(goal.get_result_async(), 35.)
        assert result.status == GoalStatus.STATUS_ABORTED and not result.result.success
        phases = {s.phase for s in node.trace}
        assert 'press' in phases and ('push' in phases) == (fault == 'blocked')
        assert max(s.door_angle for s in node.trace) < math.radians(3.)
        held = check_hold(node, 'failed')
        print(f'{fault}: {result.result.message}, final force {held[-1].contact_force:.2f} N')


def test_twenty_seconds_after_success(tmp_path):
    from action_msgs.msg import GoalStatus
    from ros_probe import recorded_probe

    with recorded_probe(tmp_path) as node:
        goal = node.goal()
        assert goal.accepted
        result = node.result(goal.get_result_async(), 45.)
        assert result.status == GoalStatus.STATUS_SUCCEEDED and result.result.success
        rows = check_hold(node, 'done', seconds=20.)
        drift = max(math.dist(rows[0].base_xyz_rpy[:2], s.base_xyz_rpy[:2]) for s in rows)
        assert drift < .01 and max(s.base_speed for s in rows) < .03
        assert min(s.door_angle for s in rows) >= math.radians(60.)
        assert max(abs(s.handle_angle) for s in rows) <= math.radians(5.)
        assert max(s.contact_force for s in rows) <= .1
        print(f'20 s, {len(rows)} samples, max drift {drift*1000:.3f} mm, '
              f'min angle {math.degrees(min(s.door_angle for s in rows)):.2f} deg')
