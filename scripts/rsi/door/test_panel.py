"""Opt-in checks for the real wheel-arm controller under a Qt event loop."""

import os
import time

import pytest

pytestmark = pytest.mark.skipif(os.getenv('WHEEL_ARM_GUI_TEST') != '1',
                                reason='requires the wheel-arm overlay, ROS 2 and EGL')


def test_controls(tmp_path):
    from PyQt5.QtCore import QEvent, Qt
    from PyQt5.QtTest import QTest
    from PyQt5.QtWidgets import QApplication

    from model import scene
    from panel import Camera, Panel
    from action_msgs.msg import GoalStatus
    from ros_client import OpenDoor, simulation
    from view import arm_detail, detail, overview

    def until(condition, timeout=5.):
        end = time.monotonic() + timeout
        while not condition():
            if camera.error:
                pytest.fail(camera.error)
            if time.monotonic() > end:
                pytest.fail(f'{panel.phase.text()}  {panel.status.text()}')
            QTest.qWait(25)

    app = QApplication.instance() or QApplication([])
    xml = tmp_path / 'view.xml'
    scene(xml, meshes=True)
    camera = Camera(xml)
    camera.start()
    panel = None
    try:
        with simulation(tmp_path, scene=None) as node:
            panel = Panel(node, camera)
            panel.show()
            until(lambda: panel.displayed_view is overview and panel.start.isEnabled(), 30.)
            assert panel.grab().save(str(tmp_path / 'ready.png'))
            QTest.mouseClick(panel.views[arm_detail], Qt.LeftButton)
            until(lambda: panel.displayed_view is arm_detail)
            assert panel.view_group.checkedButton() is panel.views[arm_detail]
            assert panel.grab().save(str(tmp_path / 'arm.png'))
            QTest.mouseClick(panel.views[overview], Qt.LeftButton)
            until(lambda: panel.displayed_view is overview)
            QTest.keyPress(panel, Qt.Key_S)
            until(lambda: node.state.phase == 'manual' and max(node.state.wheel_command) < 0.)
            app.sendEvent(panel, QEvent(QEvent.WindowDeactivate))
            until(lambda: node.state.phase == 'idle' and panel.start.isEnabled())
            assert not panel.keys and not any(node.state.wheel_command)
            QTest.keyRelease(panel, Qt.Key_S)
            QTest.keyPress(panel, Qt.Key_W)
            QTest.mousePress(panel.manual_buttons[-1], Qt.LeftButton)
            until(lambda: node.state.base_xyz_rpy[0] > .035 and node.state.arm_position[-1] > .05)
            QTest.keyRelease(panel, Qt.Key_W)
            QTest.mouseRelease(panel.manual_buttons[-1], Qt.LeftButton)
            until(lambda: node.state.phase == 'idle' and panel.start.isEnabled())
            assert not any(node.state.wheel_command)
            QTest.mouseClick(panel.start, Qt.LeftButton)
            until(lambda: node.state.phase == 'approach' and min(node.state.wheel_command) > .32)
            assert not panel.manual_buttons[0].isEnabled()
            QTest.keyClick(panel, Qt.Key_Escape)
            until(lambda: node.state.phase == 'canceled' and panel.start.isEnabled())
            assert not any(node.state.wheel_command)
            external = node.action.send_goal_async(OpenDoor.Goal())
            until(lambda: external.done() and node.state.phase == 'approach')
            assert external.result().accepted
            result = external.result().get_result_async()
            QTest.mouseClick(panel.stop, Qt.LeftButton)
            until(lambda: result.done() and panel.start.isEnabled() and node.state.phase == 'canceled')
            assert result.result().status == GoalStatus.STATUS_CANCELED
            assert not any(node.state.wheel_command)
            QTest.mouseClick(panel.start, Qt.LeftButton)
            until(lambda: node.state.phase == 'press', 15.)
            QTest.mouseClick(panel.views[detail], Qt.LeftButton)
            until(lambda: node.state.phase == 'push' and panel.displayed_view is detail)
            assert panel.grab().save(str(tmp_path / 'contact.png'))
            QTest.mouseClick(panel.views[overview], Qt.LeftButton)
            until(lambda: node.state.phase == 'done' and panel.displayed_view is overview and not panel.pending, 25.)
            assert not panel.start.isEnabled() and not any(node.state.wheel_command)
            assert panel.grab().save(str(tmp_path / 'done.png'))
            panel.close()
            app.processEvents()
    finally:
        if panel is not None:
            panel.timer.stop()
        camera.close()


def test_reload(tmp_path, monkeypatch):
    from PyQt5.QtCore import QTimer

    from panel import Panel, launch

    starts, stopped = [], []
    show = Panel.show

    def cycle(panel):
        show(panel)
        starts.append((panel.node.process.pid, panel.node.state))
        if len(starts) > 1:
            QTimer.singleShot(700, panel.close)
            return
        deadline = time.monotonic() + 25.

        def exercise():
            state = panel.node.state
            if time.monotonic() > deadline:
                panel.close()
                return
            if state.phase == 'idle' and panel.start.isEnabled():
                panel.start.click()
            elif state.phase == 'push' and state.contact_force > .5:
                panel.stop.click()
            elif state.phase == 'canceled' and panel.reset.isEnabled() and not panel.pending:
                stopped.append((state, panel.status.text()))
                panel.reset.click()
                return
            QTimer.singleShot(50, exercise)

        QTimer.singleShot(50, exercise)

    monkeypatch.setattr(Panel, 'show', cycle)
    assert launch(tmp_path / 'reload')
    assert len(stopped) == 1 and not any(stopped[0][0].wheel_command)
    assert stopped[0][0].contact_force > .1 and '仍接触把手' in stopped[0][1]
    assert len(starts) == 2 and starts[0][0] != starts[1][0]
    for _, state in starts:
        assert state.phase == 'idle' and abs(state.door_angle) < .01 and not any(state.wheel_command)


@pytest.mark.parametrize('owner', ['none', 'panel', 'external'])
def test_lost_reply(tmp_path, monkeypatch, owner):
    """The client cannot distinguish a lost request from a lost reply."""
    from PyQt5.QtTest import QTest
    from PyQt5.QtWidgets import QApplication
    from rclpy.task import Future

    from panel import Camera, Panel
    from ros_client import simulation

    app = QApplication.instance() or QApplication([])
    with simulation(tmp_path) as node:
        requests = []
        send = node.action.send_goal_async

        def no_reply(*args, **kwargs):
            # The external request has a different UUID from the dropped one.
            if owner == 'external':
                kwargs.pop('goal_uuid')
            requests.append(send(*args, **kwargs) if owner != 'none' else None)
            return Future()

        monkeypatch.setattr(node.action, 'send_goal_async', no_reply)
        # No renderer is needed to exercise the Qt and ROS event loops.
        panel = Panel(node, Camera(None))
        panel.show()
        try:
            deadline = time.monotonic() + 3.
            while not panel.start.isEnabled() and time.monotonic() < deadline:
                QTest.qWait(25)
            assert panel.start.isEnabled()
            panel.start.click()
            expected = {'none': ('idle',), 'panel': ('canceled',), 'external': ('approach', 'press', 'push')}[owner]
            deadline = time.monotonic() + 8.
            while time.monotonic() < deadline:
                QTest.qWait(25)
                assert not panel.start.isEnabled() and not panel.manual_buttons[0].isEnabled()
                if node.state.phase in expected and '超时' in panel.status.text() and panel.reset.isEnabled():
                    break
            assert len(requests) == 1 and panel.reset.isEnabled() and '超时' in panel.status.text()
            QTest.qWait(300)
            assert node.state.phase in expected
            if owner != 'none':
                assert requests[0].done() and requests[0].result().accepted
            if owner == 'external':
                stop = requests[0].result().cancel_goal_async()
                deadline = time.monotonic() + 3.
                while not stop.done() and time.monotonic() < deadline:
                    QTest.qWait(25)
                assert stop.done() and len(stop.result().goals_canceling) == 1
            else:
                assert not any(node.state.wheel_command)
        finally:
            panel.close()
            app.processEvents()
