"""WSLg/QTest smoke. Exercise the same controls as the interactive user."""

import time

import numpy as np
from PyQt5.QtTest import QTest

from gui import C, Window, W
from motion import HOME
from trials import new_run


def click(widget):
    QTest.mouseClick(widget, C.Qt.LeftButton)


def exercise(window, folder, index, robot):
    window.combo.setCurrentIndex(index)
    win = window
    arm = win.arm
    assert arm.robot == robot
    until = time.monotonic()+12.
    while not win.image.pixmap() or win.image.pixmap().isNull():
        QTest.qWait(40)
        assert time.monotonic() < until and not arm.fault, arm.fault

    def complete():
        assert arm.busy, win.status.text()
        while arm.busy:
            win.step()

    win.tab.setCurrentIndex(0)
    win.timer.stop()
    for page in (0, 1):
        win.tab.setCurrentIndex(page)
        for axis in range(6):
            q = arm.state.q.copy()
            click(win.jogs[axis][1])
            complete()
            assert np.linalg.norm(arm.state.q-q) > .005
            click(win.jogs[axis][0])
            complete()
            np.testing.assert_allclose(arm.state.q, q, atol=.0004)
    win.tab.setCurrentIndex(0)
    click(win.circle)
    complete()
    click(win.eight)
    win.timer.start(10)
    until = time.monotonic()+12.
    while arm.tick < 135:
        QTest.qWait(20)
        assert not arm.fault and time.monotonic() < until, arm.fault
    assert win.grab().save(str(folder / (robot+'.png')))
    QTest.keyClick(win, C.Qt.Key_Space)
    assert not arm.busy
    count = arm.solves
    QTest.qWait(600)
    assert count == arm.solves and np.max(np.abs(arm.state.v)) < 1.e-4
    win.timer.stop()
    click(win.home)
    complete()
    np.testing.assert_allclose(arm.state.q, arm.home, atol=1.e-4)
    click(win.reset)
    assert not win.arm.busy and win.arm.solves == 0
    win.timer.start(10)
    print(robot, '24 jogs, circle, eight, Space, home, reset PASS', flush=True)


if __name__ == '__main__':
    app = W.QApplication([])
    folder = new_run('gui')
    panel = Window('ur5')
    panel.show()
    try:
        for i, name in enumerate(HOME):
            exercise(panel, folder, i, name)
    finally:
        panel.close()
