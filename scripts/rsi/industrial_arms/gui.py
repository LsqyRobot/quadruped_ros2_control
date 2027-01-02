"""Interactive fixed-base simulator. The rendering worker only receives snapshots."""

import time
import warnings
from concurrent.futures import ThreadPoolExecutor
from functools import partial

import numpy as np
from PyQt5 import QtCore as C, QtGui as G, QtWidgets as W
from scipy.spatial.transform import Rotation

from display import CAMERA, EMPTY, Renderer
from motion import Arm, DT, LABEL, SETTLE, axis_angle, curve, joint_plan, relative_plan


class Image(W.QLabel):
    changed = C.pyqtSignal(float, float, float)

    def __init__(self):
        super().__init__('加载机械臂网格…')
        self.setAlignment(C.Qt.AlignCenter)
        self.setMinimumSize(410, 300)
        self.setSizePolicy(W.QSizePolicy.Ignored, W.QSizePolicy.Ignored)
        self.setCursor(C.Qt.OpenHandCursor)
        self.setObjectName('scene')

    def mousePressEvent(self, e):
        self.origin = e.pos()
        self.setCursor(C.Qt.ClosedHandCursor)

    def mouseReleaseEvent(self, e):
        self.setCursor(C.Qt.OpenHandCursor)

    def mouseMoveEvent(self, e):
        if e.buttons() & C.Qt.LeftButton:
            delta = e.pos()-self.origin
            self.origin = e.pos()
            self.changed.emit(-delta.x()*.35, -delta.y()*.3, 1.)

    def wheelEvent(self, e):
        self.changed.emit(0., 0., .90**(e.angleDelta().y()/120))


class RenderWorker:
    """At most one frame in flight. Discard outdated frames on robot changes."""

    def __init__(self):
        self.renderer = None
        self.robot = None

    def draw(self, robot, camera, q, path, trail, goal, axes):
        if self.robot != robot:
            self.renderer = Renderer(robot, 800, 570)
            self.robot = robot
        self.renderer.camera = camera
        return robot, self.renderer.draw(q, path, trail, goal, axes)

    def close(self):
        self.renderer = None


def button(title, action, style=''):
    widget = W.QPushButton(title)
    widget.setObjectName(style)
    widget.clicked.connect(lambda checked=False: action())
    return widget


def label(title='', style=''):
    widget = W.QLabel(title)
    widget.setObjectName(style)
    return widget


def amount(value, lo, hi, unit):
    edit = W.QDoubleSpinBox()
    edit.setRange(lo, hi)
    edit.setDecimals(1)
    edit.setValue(value)
    edit.setSuffix(unit)
    edit.setMinimumWidth(100)
    return edit


class Window(W.QWidget):
    def __init__(self, robot):
        super().__init__()
        self.setWindowTitle('OCS2  ·  六轴机械臂仿真')
        self.resize(1190, 740)
        self.setStyleSheet(STYLE)
        self.worker = RenderWorker()
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.future = None
        self.timer = C.QTimer(self)
        self.timer.setTimerType(C.Qt.PreciseTimer)
        self.timer.timeout.connect(self.update_sim)
        self.build()
        self.combo.setCurrentIndex(list(LABEL).index(robot))
        self.select()
        self.combo.currentIndexChanged.connect(self.select)
        self.timer.start(10)

    def build(self):
        layout = W.QVBoxLayout(self)
        layout.setContentsMargins(20, 14, 20, 14)
        layout.setSpacing(12)
        head = W.QHBoxLayout()
        head.addWidget(label('OCS2', 'brand'))
        head.addWidget(label('   六轴机械臂仿真', 'title'))
        head.addStretch()
        self.clock = label('', 'dim')
        head.addWidget(self.clock)
        self.combo = W.QComboBox()
        for robot, text in LABEL.items():
            self.combo.addItem(text, robot)
        head.addSpacing(12)
        head.addWidget(self.combo)
        layout.addLayout(head)
        main = W.QHBoxLayout()
        layout.addLayout(main, 1)
        left = W.QVBoxLayout()
        self.image = Image()
        self.image.changed.connect(self.orbit)
        left.addWidget(self.image, 1)
        self.meter = label('', 'meter')
        left.addWidget(self.meter)
        camera = W.QHBoxLayout()
        camera.addWidget(label('拖动旋转   滚轮缩放', 'dim'))
        camera.addStretch()
        self.axes = W.QCheckBox('工具坐标轴')
        self.axes.setChecked(True)
        self.axes.toggled.connect(self.redraw)
        camera.addWidget(self.axes)
        camera.addWidget(button('正视轨迹', self.front))
        camera.addWidget(button('恢复视角', self.reset_camera))
        left.addLayout(camera)
        main.addLayout(left, 1)
        main.addSpacing(8)
        side = W.QWidget()
        side.setFixedWidth(356)
        tools = W.QVBoxLayout(side)
        tools.setContentsMargins(0, 0, 0, 0)
        self.tab = W.QTabBar()
        self.tab.addTab('末端微调')
        self.tab.addTab('关节点动')
        self.tab.setExpanding(True)
        self.tab.currentChanged.connect(self.redraw)
        tools.addWidget(self.tab)
        row = W.QHBoxLayout()
        self.mm = amount(20, 1, 100, ' mm')
        self.deg = amount(5, 1, 30, ' °')
        for w in [label('步长'), self.mm, label('角度'), self.deg]:
            row.addWidget(w)
        tools.addLayout(row)
        self.caption = label('', 'dim')
        tools.addWidget(self.caption)
        cells = W.QGridLayout()
        self.names, self.values, self.jogs = [], [], []
        for i in range(6):
            self.names.append(label())
            val = label('', 'num')
            val.setAlignment(C.Qt.AlignCenter)
            self.values.append(val)
            self.jogs.append([button('−', partial(self.jog, i, -1)), button('+', partial(self.jog, i, 1))])
            for j, item in enumerate([self.names[i], self.jogs[i][0], val, self.jogs[i][1]]):
                cells.addWidget(item, i, j)
        cells.setColumnMinimumWidth(0, 68)
        cells.setColumnMinimumWidth(2, 108)
        tools.addLayout(cells)
        tools.addStretch()
        self.progress = W.QProgressBar()
        self.progress.setTextVisible(False)
        self.progress.setFixedHeight(6)
        tools.addWidget(self.progress)
        row = W.QHBoxLayout()
        self.eight = button('空间 8 字', partial(self.demo, 'eight'), 'start')
        self.circle = button('画圆', partial(self.demo, 'circle'), 'start')
        row.addWidget(self.eight)
        row.addWidget(self.circle)
        tools.addLayout(row)
        row = W.QHBoxLayout()
        self.home = button('回到初始姿态', self.return_home)
        self.halt = button('停止   Space', self.stop, 'stop')
        row.addWidget(self.home)
        row.addWidget(self.halt)
        tools.addLayout(row)
        self.reset = button('重置仿真', self.select)
        tools.addWidget(self.reset)
        for key in ('Space', 'Esc'):
            W.QShortcut(G.QKeySequence(key), self, activated=self.stop)
        main.addWidget(side)
        self.status = label('', 'status')
        self.status.setWordWrap(True)
        layout.addWidget(self.status)

    def redraw(self):
        self.dirty = True

    def select(self):
        self.arm = Arm(self.combo.currentData())
        self.reset_camera()
        self.path = EMPTY
        self.trail = []
        self.goal = None
        self.error = (0., 0.)
        self.progress.setValue(0)
        self.status.setText('已就绪。点按 + 或 − 微调，也可以选择空间 8 字。只连接本地仿真。')
        self.image.setText('加载机械臂网格…')
        self.next_step = self.next_text = self.next_frame = time.perf_counter()
        self.readouts()

    def reset_camera(self):
        self.camera = np.array(CAMERA[self.arm.robot])
        self.redraw()

    def front(self):
        self.reset_camera()
        self.camera[4:] = [180., -7.]

    def orbit(self, da, de, scale):
        self.camera[4] += da
        self.camera[5] = np.clip(self.camera[5] + de, -89., 5.)
        self.camera[3] = np.clip(self.camera[3]*scale, .42, 3.)
        self.redraw()

    def start(self, title, make):
        try:
            plan = make()
            self.arm.start(plan)
        except (ValueError, RuntimeError) as exc:
            message = '原动作继续执行' if self.arm.busy else '未发送新动作'
            self.status.setText(f'{message}。{exc}')
            return
        self.path = plan.path(self.arm.model)
        self.trail = [self.arm.state.tcp.p.copy()]
        self.goal = self.path[0]
        self.progress.setRange(0, plan.end + SETTLE)
        self.progress.setValue(0)
        self.status.setText(f'正在执行{title}。虚线为目标，绿色为实测。按空格停止。')
        self.redraw()

    def demo(self, shape):
        self.start('空间 8 字' if shape == 'eight' else '画圆', lambda: curve(self.arm.state, self.arm.robot, shape))

    def jog(self, axis, sign):
        state = self.arm.state
        delta = np.zeros(6)
        if self.tab.currentIndex() == 1:
            delta[axis] = sign * np.deg2rad(self.deg.value())
            self.start(f'关节 J{axis+1} 点动', lambda: joint_plan(state, state.q+delta))
        else:
            delta[axis] = sign * (self.mm.value() if axis < 3 else self.deg.value())
            self.start('末端微调', lambda: relative_plan(state, delta))

    def stop(self):
        self.arm.stop()
        self.status.setText(self.arm.fault or '已停止跟踪，伺服将保持当前位置。')
        self.path, self.goal = EMPTY, None
        self.progress.setValue(0)
        self.error = (0., 0.)
        self.redraw()

    def return_home(self):
        self.start('返回初始姿态', lambda: joint_plan(self.arm.state, self.arm.home))

    def readouts(self):
        arm = self.arm
        s = arm.state
        if self.tab.currentIndex():
            self.caption.setText('当前关节角  ·  单位为度')
            names = [f'J{i+1}' for i in range(6)]
            values = np.rad2deg(s.q)
            units = ['°']*6
        else:
            self.caption.setText('基座坐标系  ·  工具位置及 RPY')
            names = ['X', 'Y', 'Z', '绕 X', '绕 Y', '绕 Z']
            with warnings.catch_warnings():
                warnings.filterwarnings('ignore', message='Gimbal lock detected.*')
                rpy = Rotation.from_matrix(s.tcp.r.copy()).as_euler('xyz', degrees=True)
            values = np.r_[1000*s.tcp.p, rpy]
            units = [' mm']*3 + ['°']*3
        for i, value in enumerate(values):
            self.names[i].setText(names[i])
            self.values[i].setText(f'{value:.1f}{units[i]}')
            self.values[i].setToolTip(arm.model.names[i] if self.tab.currentIndex() else 'base_link → tool0')
        self.meter.setText(f'位置误差  {self.error[0]:.3f} mm      姿态误差  {self.error[1]:.3f}°      '
                           f'峰值力矩  {max(abs(s.tau)):.2f} N·m')
        self.clock.setText(f'仿真  {s.time:.2f} s     ·     OCS2 求解  {arm.solves} 次')

    def step(self):
        arm = self.arm
        plan, index = arm.plan, arm.tick+1
        s = arm.advance()
        if plan is not None:
            self.trail.append(s.tcp.p.copy())
            self.goal, r = plan.pose(arm.model, index)
            self.error = (np.linalg.norm(self.goal-s.tcp.p)*1000,
                          np.rad2deg(np.linalg.norm(axis_angle(r @ s.tcp.r.T))))
            self.progress.setValue(index)
            if not arm.busy:
                self.status.setText('已完成并保持目标。可继续点动、执行轨迹，或回到初始姿态。')
            self.redraw()
        elif np.max(np.abs(s.v)) > 1.e-5:
            self.redraw()

    def update_sim(self):
        now = time.perf_counter()
        try:
            # Use simulation time for control. On stalls, allow slower-than-real-time playback.
            self.next_step = max(self.next_step, now-4*DT)
            while now >= self.next_step and not self.arm.fault:
                self.step()
                self.next_step += DT
            if now >= self.next_text:
                self.readouts()
                self.next_text = now + .08
            if self.future and self.future.done():
                job, self.future = self.future, None
                robot, rgb = job.result()
                if robot == self.arm.robot:
                    h, w = rgb.shape[:2]
                    img = G.QImage(rgb.data, w, h, rgb.strides[0], G.QImage.Format_RGB888)
                    frame = G.QPixmap.fromImage(img)
                    self.image.setPixmap(frame.scaled(self.image.size(), C.Qt.KeepAspectRatio, C.Qt.SmoothTransformation))
            if self.future is None and self.dirty and now >= self.next_frame:
                self.future = self.pool.submit(self.worker.draw, self.arm.robot, self.camera.copy(),
                                               self.arm.state.q.copy(), self.path, np.array(self.trail).reshape(-1, 3),
                                               self.goal, self.axes.isChecked())
                self.next_frame = now + .032
                self.dirty = False
        except (ValueError, RuntimeError, ImportError) as exc:
            self.arm.stop()
            self.arm.fault = str(exc)
            self.dirty = False
            self.status.setText(f'已暂停。{exc}。点击重置仿真后可重新开始。')

    def resizeEvent(self, event):
        self.redraw()
        super().resizeEvent(event)

    def closeEvent(self, event):
        self.timer.stop()
        self.pool.submit(self.worker.close).result()
        self.pool.shutdown()
        super().closeEvent(event)


STYLE = """
QWidget {background:#101e2b; color:#f4f8fb; font: 16px "DejaVu Sans";}
#brand {color:#5de3bc; font:bold 28px "DejaVu Sans";}
#title {font-size:22px;}
#scene {background:#192d3c;}
#meter {font-size:16px; padding:8px 4px; color:#88e3d1;}
#num {font:16px "DejaVu Sans Mono";}
#status, #dim {font-size:15px; color:#b8cfde;}
#status {background:#1a3040; padding:10px;}
QComboBox, QPushButton, QDoubleSpinBox, QTabBar::tab {
    border:1px solid #39556a; border-radius:6px; background:#213a4d; padding:9px 12px;}
QComboBox {min-width:238px;}
QPushButton:hover, QTabBar::tab:hover {background:#365e76;}
QPushButton:pressed {background:#142433;}
QTabBar::tab:selected, QPushButton#start {background:#62d7b6; color:#0e2832;}
QPushButton#stop {background:#b93d37;}
QPushButton#start:hover {background:#93ebd3;}
QPushButton#stop:hover {background:#de5445;}
QProgressBar {border:none; background:#1e3544;}
QProgressBar::chunk {background:#64d5b8;}
"""


def launch(robot):
    app = W.QApplication([])
    win = Window(robot)
    win.show()
    return app.exec_()
