"""Manual controls and a read-only live view for the isolated ROS 2 simulator."""

import math
import queue
import signal
import threading
import time
from uuid import uuid4

import rclpy
from action_msgs.srv import CancelGoal
from PyQt5.QtCore import QEvent, Qt, QTimer
from PyQt5.QtGui import QImage, QPixmap
from PyQt5.QtWidgets import (QApplication, QButtonGroup, QGridLayout, QHBoxLayout, QLabel, QPushButton,
                             QVBoxLayout, QWidget)
from unique_identifier_msgs.msg import UUID

from model import ARM, Case, scene
from ros_client import OpenDoor, simulation
from validate import PHASES
from view import LABEL, arm_detail, detail, overview, positions, renderer

RESTART = 42
REASONS = {
    'canceled': '已取消，轮速目标归零，机械臂就地保持。',
    'start outside approach envelope': '请等底盘停稳，确认回到接近范围或重载场景。',
    'collision or overload': '检测到碰撞或接触力过大，已中止。',
    'handle not depressed': '未能压下把手，已中止。',
    'door blocked': '门扇没有继续打开，已中止。',
    'handle out of reach': '把手超出机械臂可达范围。',
    'release or stop not confirmed': '未能确认工具脱离和车体停稳。',
    'approach timeout': '未能在时限内到达把手上方。',
    'wheel motion not confirmed': '未能确认四轮行驶和底盘位移。',
}
STYLE = """
QWidget {background: #0d1d29; color: #ebf3f7; font: 16px "DejaVu Sans";}
QLabel#title {font-size: 24px; font-weight: bold; color: #57e1c6;}
QLabel#metric {font: 17px "DejaVu Sans Mono"; color: #c8dbeb;}
QLabel#hint {font-size: 15px; color: #a4b9c7;}
QLabel#image {background: #162d3b; border-radius: 8px;}
QPushButton {border: 1px solid #375668; background: #1b384a; border-radius: 6px;
             padding: 8px 11px; min-width: 30px; min-height: 20px;}
QPushButton:hover {background: #275066;}
QPushButton:pressed {background: #167e75;}
QPushButton:checked {background: #126861; color: #e6fff9; border-color: #48ebca;}
QPushButton#run {color: #092927; background: #52dabe; font-weight: bold;}
QPushButton#stop {background: #813945; color: white;}
QPushButton:disabled, QPushButton#run:disabled {background: #172b38; color: #607381; border-color: #213541;}
"""


class Camera(threading.Thread):
    """Keep slow software rendering out of the key, heartbeat and ROS event loops."""

    def __init__(self, file):
        super().__init__(daemon=True)
        self.xml = file
        self.requests = queue.Queue(maxsize=1)
        self.image = None
        self.error = None

    def run(self):
        try:
            with renderer(self.xml, quality=False) as draw:
                while True:
                    request = self.requests.get()
                    if request is None:
                        break
                    q, camera = request
                    self.image = camera, draw(q, camera(q, Case()), 756, 510)
        except Exception as error:
            self.error = str(error)

    def close(self):
        while self.is_alive():
            try:
                self.requests.put(None, timeout=.2)
                break
            except queue.Full:
                continue
        self.join()


class Panel(QWidget):
    def __init__(self, node, camera):
        super().__init__()
        self.node, self.camera = node, camera
        self.cancel_service = node.create_client(CancelGoal, '/wheel_arm/open_door/_action/cancel_goal')
        self.keys = set()
        self.axis = None
        self.manual_buttons = []
        self.goal = None
        self.goal_id = None
        self.reply_deadline = 0.
        self.pending = self.cancel_pending = False
        self.stopped_since = None
        self.last_sample = self.last_command = -1.
        self.setWindowTitle('AS2-W  ·  OCS2 轮臂开门仿真')
        self.setStyleSheet(STYLE)
        layout = QHBoxLayout(self)
        layout.setContentsMargins(20, 16, 20, 16)
        layout.setSpacing(20)
        left = QVBoxLayout()
        layout.addLayout(left)
        header = QHBoxLayout()
        left.addLayout(header)
        header.addWidget(self.label('AS2-W    轮臂开门', 'title'))
        header.addStretch()
        header.addWidget(self.label('OCS2   /   MuJoCo', 'hint'))
        self.view_group = QButtonGroup(self)
        self.views = {}
        self.view = overview
        self.displayed_view = None
        for title, pose in (('轮臂全景', overview), ('机械臂特写', arm_detail), ('把手特写', detail)):
            button = QPushButton(title)
            button.setCheckable(True)
            button.setFocusPolicy(Qt.NoFocus)
            button.setChecked(pose is overview)
            button.clicked.connect(lambda _, view=pose: self.change_view(view))
            self.view_group.addButton(button)
            self.views[pose] = button
            header.addWidget(button)
        self.picture = self.label('正在加载仿真模型…', 'image')
        self.picture.setFixedSize(756, 510)
        self.picture.setAlignment(Qt.AlignCenter)
        left.addWidget(self.picture)
        self.metrics = self.label('', 'metric')
        self.status = self.label('等待操作')
        left.addWidget(self.metrics)
        left.addWidget(self.status)
        left.addWidget(self.label('按住 W / S 前后行驶，A / D 转向。可同时点动一个臂关节。松开停止，Esc 取消。', 'hint'))

        side = QVBoxLayout()
        layout.addLayout(side)
        side.setSpacing(9)
        self.phase = self.label('就绪', 'title')
        side.addWidget(self.phase)
        actions = QHBoxLayout()
        side.addLayout(actions)
        self.start = QPushButton('自动开门')
        self.start.setObjectName('run')
        self.start.clicked.connect(self.open_door)
        self.stop = QPushButton('停止 / 取消')
        self.stop.setObjectName('stop')
        self.stop.clicked.connect(self.halt)
        actions.addWidget(self.start)
        actions.addWidget(self.stop)
        self.reset = QPushButton('重新加载初始场景')
        self.reset.clicked.connect(lambda: QApplication.exit(RESTART))
        side.addWidget(self.reset)
        side.addWidget(self.label('底盘   ·   按住行驶', 'hint'))
        wheels = QGridLayout()
        side.addLayout(wheels)
        for letter, label, row, col in [('W', '前进', 0, 1), ('A', '左转', 1, 0),
                                        ('S', '后退', 1, 1), ('D', '右转', 1, 2)]:
            wheels.addWidget(self.hold_button(letter + '  ' + label, letter), row, col)
        side.addWidget(self.label('机械臂   ·   关节角度与点动方向', 'hint'))
        arm = QGridLayout()
        side.addLayout(arm)
        self.angles = []
        for i, label in enumerate(('臂座回转', '肩关节', '肘关节', '腕俯仰', '腕偏航', '腕滚转')):
            arm.addWidget(self.label(label), i, 0)
            angle = self.label('', 'metric')
            angle.setMinimumWidth(85)
            self.angles.append(angle)
            arm.addWidget(angle, i, 1)
            for j, sign in enumerate(('−', '+')):
                arm.addWidget(self.hold_button(sign, (i, 2 * j - 1)), i, j + 2)
        side.addStretch()
        side.addWidget(self.label('门处于关闭位置且底盘停稳后可自动开门。', 'hint'))
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(16)
        self.tick()

    @staticmethod
    def label(text, style=''):
        label = QLabel(text)
        label.setObjectName(style)
        return label

    def hold_button(self, text, key):
        button = QPushButton(text)
        button.setFocusPolicy(Qt.NoFocus)
        button.pressed.connect(lambda: self.manual(key, True))
        button.released.connect(lambda: self.manual(key, False))
        self.manual_buttons.append(button)
        return button

    def change_view(self, pose):
        self.view = pose
        self.last_sample = -1.

    def command(self):
        vx = .16 * (('W' in self.keys) - ('S' in self.keys))
        wz = .40 * (('A' in self.keys) - ('D' in self.keys))
        joint, sign = self.axis or (None, 0.)
        self.node.send(vx, wz, ARM[joint][0] if joint is not None else None, sign * .24)
        self.last_command = time.monotonic()

    def manual(self, key, down):
        if down and (self.pending or self.node.state.phase in PHASES[1:-1]
                     or time.monotonic() - self.node.received > .5):
            return
        if down:
            self.stopped_since = None
            self.start.setEnabled(False)
        if isinstance(key, tuple):
            if down or self.axis == key:
                self.axis = key if down else None
        elif down:
            self.keys.add(key)
        else:
            self.keys.discard(key)
        self.command()

    def keyPressEvent(self, event):
        if event.isAutoRepeat():
            return
        if event.key() == Qt.Key_Escape:
            self.halt()
        elif event.key() in (Qt.Key_W, Qt.Key_A, Qt.Key_S, Qt.Key_D):
            self.manual(chr(event.key()), True)
        else:
            super().keyPressEvent(event)

    def keyReleaseEvent(self, event):
        if not event.isAutoRepeat() and event.key() in (Qt.Key_W, Qt.Key_A, Qt.Key_S, Qt.Key_D):
            self.manual(chr(event.key()), False)
        else:
            super().keyReleaseEvent(event)

    def event(self, event):
        if event.type() == QEvent.WindowDeactivate and hasattr(self, 'keys'):
            self.release()
        return super().event(event)

    def closeEvent(self, event):
        self.timer.stop()
        super().closeEvent(event)

    def release(self):
        self.keys.clear()
        self.axis = None
        self.command()

    def halt(self):
        self.release()
        if self.pending and not self.cancel_pending:
            self.cancel_pending = True
            self.status.setText('正在取消开门动作…')
            if self.goal:
                self.goal.cancel_goal_async()
            else:
                # The request may have reached the server even when we have
                # not received its handle. Only cancel this panel's UUID.
                cancel = CancelGoal.Request()
                cancel.goal_info.goal_id = self.goal_id
                self.cancel_service.call_async(cancel)
        elif not self.pending and self.node.state.phase in PHASES[1:-1]:
            # An action sent from a second terminal also belongs to this
            # local simulation. The controller accepts only one goal at a time.
            self.status.setText('正在取消外部开门请求…')
            self.cancel_service.call_async(CancelGoal.Request()).add_done_callback(self.external_cancel)

    def external_cancel(self, future):
        if future.exception() or not future.result().goals_canceling:
            self.status.setText('未确认取消，请核对动作状态。')
        else:
            self.status.setText('已取消外部开门请求。')

    def open_door(self):
        if not self.start.isEnabled() or self.pending:
            return
        self.release()
        self.pending = True
        self.start.setEnabled(False)
        self.status.setText('已请求自动开门')
        self.goal_id = UUID(uuid=list(uuid4().bytes))
        self.reply_deadline = time.monotonic() + 5.
        self.node.action.send_goal_async(OpenDoor.Goal(), goal_uuid=self.goal_id).add_done_callback(self.accepted)

    def accepted(self, future):
        if future.exception() or not future.result().accepted:
            self.pending = self.cancel_pending = False
            self.status.setText('控制器拒绝请求，请检查是否有其他动作正在执行。')
            return
        self.goal = future.result()
        if not self.cancel_pending:
            self.status.setText('正在执行开门动作，按 Esc 可随时取消。')
        self.goal.get_result_async().add_done_callback(self.finished)
        if self.cancel_pending:
            self.goal.cancel_goal_async()

    def finished(self, future):
        if future.exception():
            self.status.setText('动作接口失联，请重新加载场景。')
        else:
            result = future.result().result
            self.status.setText(f'已停稳，门角 {math.degrees(result.door_angle):.1f}°。可重新加载初始场景。'
                                if result.success else REASONS.get(result.message, f'动作结束  ·  {result.message}'))
        self.pending = self.cancel_pending = False
        self.goal = None

    def tick(self):
        if self.node.process.poll() is not None:
            QApplication.exit(1)
            return
        for _ in range(5):
            rclpy.spin_once(self.node, timeout_sec=0)
        state = self.node.state
        now = time.monotonic()
        live = now - self.node.received < .5
        busy = self.pending or state.phase in PHASES[1:-1]
        if self.goal and not self.cancel_pending and live and state.phase in PHASES[1:-1]:
            self.reply_deadline = now + 5.
        timed_out = self.pending and now > self.reply_deadline
        if timed_out and not self.cancel_pending:
            self.halt()
        if self.keys or self.axis:
            if busy or not live:
                self.release()
            elif now - self.last_command > .04:
                self.command()
        for button in self.manual_buttons:
            button.setEnabled(live and not busy)
        self.reset.setEnabled(not busy or not live or timed_out)
        x, y, _, _, _, yaw = state.base_xyz_rpy
        in_range = 1.25 <= Case().distance - x <= 1.85 and abs(y) <= .12 and abs(yaw) <= .12
        # One sample below the speed gate can be a zero crossing as the
        # suspension settles after a stop. Require consecutive still samples.
        if (not live or busy or self.keys or self.axis or state.phase == 'manual'
                or state.base_speed >= .03 or any(state.wheel_command)):
            self.stopped_since = None
        elif self.stopped_since is None:
            self.stopped_since = state.sim_time
        stopped = self.stopped_since is not None and state.sim_time - self.stopped_since >= .20
        self.start.setEnabled(stopped and bool(in_range) and abs(state.door_angle) <= math.radians(2.)
                              and abs(state.handle_angle) <= math.radians(5.)
                              and state.contact_force <= .1 and state.collision_force <= .1)
        if timed_out:
            contact = '工具仍接触把手。' if state.contact_force > .1 else ''
            self.status.setText(f'动作回执超时，已请求取消。{contact}请重新加载场景。')
        elif state.phase in ('failed', 'canceled') and state.contact_force > .1:
            self.status.setText('已停止推进，工具仍接触把手。可重新加载场景。')
        elif state.phase == 'manual' and in_range:
            self.status.setText(f'手动控制    底盘位置  x = {x:.2f} m    y = {y:.2f} m')
        elif not busy and not in_range and state.phase in ('manual', 'idle', 'canceled'):
            self.status.setText('已离开自动接近范围。请重新加载场景，或手动回到起点附近。')
        elif not busy and in_range and self.status.text().startswith(('已离开', '手动控制')):
            self.status.setText('底盘在自动接近范围内，停稳后可自动开门。')
        if self.camera.error:
            self.picture.setText(self.camera.error)
        if not live:
            self.phase.setText('等待仿真反馈')
            return
        self.phase.setText(f'{LABEL[state.phase]}    {state.sim_time:.1f} s')
        self.metrics.setText(f'门角 {abs(math.degrees(state.door_angle)):5.1f}°    '
                             f'把手 {abs(math.degrees(state.handle_angle)):5.1f}°    '
                             f'接触力 {state.contact_force:4.1f} N    车速 {state.base_speed:.2f} m/s    '
                             f'航向 {math.degrees(yaw) if abs(yaw) > .00087 else 0.:5.1f}°')
        for label, angle in zip(self.angles, state.arm_position):
            label.setText(f'{math.degrees(angle) if abs(angle) > .00087 else 0.:6.1f}°')
        if self.last_sample != state.sim_time and not self.camera.requests.full():
            self.camera.requests.put_nowait((positions(state), self.view))
            self.last_sample = state.sim_time
        frame = self.camera.image
        if frame is not None:
            self.camera.image = None
            camera, rgb = frame
            if camera is not self.view:
                return  # A previous request finished after the operator switched views.
            img = QImage(rgb.data, rgb.shape[1], rgb.shape[0], rgb.strides[0], QImage.Format_RGB888)
            self.picture.setPixmap(QPixmap.fromImage(img))
            self.displayed_view = camera


def launch(out):
    app = QApplication.instance() or QApplication([])
    out.mkdir(parents=True)
    file = out / 'view.xml'
    scene(file, meshes=True)
    camera = Camera(file)
    camera.start()
    try:
        count = 0
        while True:
            with simulation(out / f'run{count:02}') as node:
                panel = Panel(node, camera)
                panel.show()
                # Let the Qt loop unwind normally on Ctrl+C. An exception
                # crossing a Qt callback can otherwise abort the interpreter.
                handlers = {sig: signal.signal(sig, lambda *_: app.quit())
                            for sig in (signal.SIGINT, signal.SIGTERM)}
                try:
                    status = app.exec()
                finally:
                    for sig, previous in handlers.items():
                        signal.signal(sig, previous)
                    panel.timer.stop()
                    panel.halt()
                    panel.close()
                    panel.deleteLater()
                    app.processEvents()
                if status != RESTART:
                    return status == 0
            count += 1
    finally:
        camera.close()
