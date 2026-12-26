"""rqt page for the Go2 RL FSM (rl_quadruped_controller).

Publishes ``/control_input`` (control_input_msgs/Inputs) and listens to the
controller's ``/rl_quadruped_controller/fsm_state`` topic.  It replaces the
gamepad for the simple bring-up sequence:

    PASSIVE (damping) -> FIXEDDOWN -> FIXEDSTAND (stand_up model) -> RL (himloco)

The "one-click stand" macro uses the published FSM state to wait for each
transition and only holds the command that is valid for the current state.
"""

import time

from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from python_qt_binding.QtCore import Qt, QTimer, pyqtSignal
from python_qt_binding.QtWidgets import (
    QDoubleSpinBox,
    QGridLayout,
    QGroupBox,
    QLabel,
    QPlainTextEdit,
    QPushButton,
    QSizePolicy,
    QVBoxLayout,
    QWidget,
)
from rqt_gui_py.plugin import Plugin

from control_input_msgs.msg import Inputs
from std_msgs.msg import String

STATE_TOPIC = '/rl_quadruped_controller/fsm_state'
CONTROL_TOPIC = '/control_input'

STATE_TEXT = {
    'passive': 'PASSIVE · 阻尼模式 (kp=0, kd=1)',
    'fixed down': 'FIXEDDOWN · 趴下 (PD)',
    'fixed stand': 'FIXEDSTAND · 翻身站立 (stand_up)',
    'rl': 'RL · himloco 行走',
}
STATE_COLOR = {
    'passive': '#37474f',
    'fixed down': '#5d4037',
    'fixed stand': '#1565c0',
    'rl': '#2e7d32',
}

# Command values understood by the FSM.
CMD_DAMP = 1
CMD_DOWN = 2
CMD_RL = 3


class FsmControlWidget(QWidget):
    state_received = pyqtSignal(str)

    def __init__(self, node):
        super().__init__()
        self._node = node
        self._state = 'unknown'
        self._last_label_state = None
        self._macro = None
        self._phase = None
        self._deadline = 0.0
        self._hold_until = 0.0
        self._closed = False

        self._pub = node.create_publisher(Inputs, CONTROL_TOPIC, 10)
        state_qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._state_sub = node.create_subscription(
            String, STATE_TOPIC, self._on_state_message, state_qos
        )
        self.state_received.connect(self._apply_state)

        self._build_ui()
        self._timer = QTimer(self)
        self._timer.timeout.connect(self._tick)
        self._timer.start(50)  # 20 Hz: enough for state-driven command macros

    # ------------------------------------------------------------------ UI
    def _build_ui(self):
        self.setWindowTitle('Go2 RL FSM Control')
        self.setMinimumWidth(460)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(12, 12, 12, 12)
        layout.setSpacing(8)

        title = QLabel('<b>Go2 RL FSM Control</b>')
        title.setStyleSheet('font-size: 16px;')
        layout.addWidget(title)
        hint = QLabel(
            '无手柄操作：直接发布 <code>/control_input</code>。'
            '“一键翻身站立”会按 FSM 状态自动切换命令：'
            '<b>PASSIVE → FIXEDDOWN → FIXEDSTAND(stand_up) → RL(himloco)</b>。'
        )
        hint.setWordWrap(True)
        hint.setStyleSheet('color: #555;')
        layout.addWidget(hint)

        self._state_label = QLabel('FSM 状态：等待控制器 /rl_quadruped_controller/fsm_state ...')
        self._state_label.setWordWrap(True)
        self._state_label.setMinimumHeight(42)
        self._state_label.setAlignment(Qt.AlignCenter)
        self._state_label.setStyleSheet(
            'background:#eceff1; color:#263238; border-radius:4px; padding:8px; font-size:14px; font-weight:bold;'
        )
        layout.addWidget(self._state_label)

        self._status_label = QLabel('就绪。')
        self._status_label.setWordWrap(True)
        self._status_label.setStyleSheet('color: #1565c0;')
        layout.addWidget(self._status_label)

        # ---- FSM controls -------------------------------------------------
        fsm_group = QGroupBox('FSM 手动控制')
        fsm_layout = QVBoxLayout(fsm_group)

        self._stand_btn = QPushButton('一键翻身站立  (PASSIVE → FIXEDDOWN → stand_up → RL)')
        self._stand_btn.setMinimumHeight(48)
        self._stand_btn.setStyleSheet(
            'QPushButton { background:#2e7d32; color:white; font-weight:bold; font-size:14px; border-radius:4px; padding:8px; }'
            'QPushButton:hover { background:#388e3c; }'
            'QPushButton:pressed { background:#1b5e20; }'
        )
        self._stand_btn.clicked.connect(self._on_stand)
        fsm_layout.addWidget(self._stand_btn)

        row = QGridLayout()
        self._damp_btn = QPushButton('阻尼  PASSIVE (1)')
        self._down_btn = QPushButton('趴下  FIXEDDOWN (2)')
        self._rl_btn = QPushButton('进入 RL  himloco (3)')
        self._stop_btn = QPushButton('停止 / 取消宏')
        for i, btn in enumerate((self._damp_btn, self._down_btn, self._rl_btn, self._stop_btn)):
            btn.setMinimumHeight(34)
            row.addWidget(btn, i // 2, i % 2)
        self._damp_btn.clicked.connect(self._on_damp)
        self._down_btn.clicked.connect(self._on_lie)
        self._rl_btn.clicked.connect(self._on_rl)
        self._stop_btn.clicked.connect(self._on_stop)
        fsm_layout.addLayout(row)
        layout.addWidget(fsm_group)

        # ---- RL velocity ---------------------------------------------------
        vel_group = QGroupBox('RL 速度指令（仅在 RL 状态生效）')
        vel_layout = QGridLayout(vel_group)
        self._ly = self._spin_box(-0.60, 0.60, 0.05, 0.15)
        self._lx = self._spin_box(-0.40, 0.40, 0.05, 0.00)
        self._rx = self._spin_box(-0.60, 0.60, 0.05, 0.00)
        vel_layout.addWidget(QLabel('前进 ly (m/s):'), 0, 0)
        vel_layout.addWidget(self._ly, 0, 1)
        vel_layout.addWidget(QLabel('横向 lx (m/s):'), 0, 2)
        vel_layout.addWidget(self._lx, 0, 3)
        vel_layout.addWidget(QLabel('转向 rx (rad/s):'), 1, 0)
        vel_layout.addWidget(self._rx, 1, 1)
        self._send_vel_btn = QPushButton('发送移动（RL）')
        self._stop_vel_btn = QPushButton('停止移动')
        self._send_vel_btn.clicked.connect(self._on_send_velocity)
        self._stop_vel_btn.clicked.connect(self._on_stop_velocity)
        vel_layout.addWidget(self._send_vel_btn, 1, 2)
        vel_layout.addWidget(self._stop_vel_btn, 1, 3)
        vel_hint = QLabel('控制映射来自控制器：x=ly, y=-lx, yaw=-rx；只在 RL 状态发送。')
        vel_hint.setWordWrap(True)
        vel_hint.setStyleSheet('color: #555;')
        vel_layout.addWidget(vel_hint, 2, 0, 1, 4)
        layout.addWidget(vel_group)

        # ---- log -----------------------------------------------------------
        self._log_view = QPlainTextEdit()
        self._log_view.setReadOnly(True)
        self._log_view.setMaximumBlockCount(200)
        self._log_view.setMinimumHeight(105)
        self._log_view.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        layout.addWidget(self._log_view)

        self._log('等待控制器状态… 启动 controller 后本页会自动同步。')
        self._log('提示：先启动常规 RL bringup，再运行 scripts/run_rqt_control.sh。')

    @staticmethod
    def _spin_box(low, high, step, value):
        box = QDoubleSpinBox()
        box.setDecimals(2)
        box.setRange(low, high)
        box.setSingleStep(step)
        box.setValue(value)
        box.setKeyboardTracking(False)
        return box

    # -------------------------------------------------------------- messaging
    def _publish(self, command=0, lx=0.0, ly=0.0, rx=0.0):
        msg = Inputs()
        msg.command = int(command)
        msg.lx = float(lx)
        msg.ly = float(ly)
        msg.rx = float(rx)
        msg.ry = 0.0
        self._pub.publish(msg)

    def _on_state_message(self, msg):
        # Called from rqt's rclpy spinner thread; emit a Qt signal so the
        # widget is only touched from the GUI thread.
        self.state_received.emit(str(msg.data))

    def _apply_state(self, text):
        state = text.strip().lower()
        if state not in STATE_TEXT:
            state = 'unknown'
        if state != self._state:
            self._state = state
            self._log('FSM → ' + self._state_name())
        self._refresh_state_label()
        if state == 'unknown' and self._state_label.text().startswith('FSM 状态：等待'):
            self._set_status('未收到控制器状态；请确认 rl_quadruped_controller 已启动。')

    def _state_name(self):
        return STATE_TEXT.get(self._state, 'UNKNOWN（等待控制器）')

    def _refresh_state_label(self):
        text = 'FSM 状态：' + self._state_name()
        self._state_label.setText(text)
        color = STATE_COLOR.get(self._state, '#78716c')
        self._state_label.setStyleSheet(
            'background:#eceff1; color:%s; border-radius:4px; padding:8px; '
            'font-size:14px; font-weight:bold;' % color
        )

    def _log(self, text):
        stamp = time.strftime('%H:%M:%S')
        self._log_view.appendPlainText('[%s] %s' % (stamp, text))
        self._log_view.verticalScrollBar().setValue(self._log_view.verticalScrollBar().maximum())

    def _set_status(self, text, color='#1565c0'):
        self._status_label.setText(text)
        self._status_label.setStyleSheet('color: %s;' % color)

    # ----------------------------------------------------------------- macros
    def _cancel_macro(self):
        self._macro = None
        self._phase = None
        self._deadline = 0.0
        self._hold_until = 0.0
        self._publish(0)

    def _finish_macro(self, message, success=True):
        self._publish(0)
        self._macro = None
        self._phase = None
        self._set_status(message, '#2e7d32' if success else '#c62828')
        self._log(('✓ ' if success else '⚠ ') + message)

    def _on_stop(self):
        if self._macro is not None:
            self._log('取消宏: %s' % self._macro)
        self._cancel_macro()
        self._set_status('已取消；已发送 command=0 与零速度。', '#37474f')

    def _on_damp(self):
        self._start_macro('damp')

    def _on_lie(self):
        self._start_macro('lie')

    def _on_stand(self):
        self._start_macro('stand')

    def _on_rl(self):
        self._start_macro('rl')

    def _start_macro(self, name):
        # Cancel any previous macro but do NOT send command 0 before defining
        # the first phase; each macro defines its own first command.
        self._macro = name
        self._phase = 'init'
        self._deadline = time.monotonic() + 5.0
        self._hold_until = 0.0
        now = time.monotonic()

        if name == 'damp':
            if self._state == 'passive':
                self._finish_macro('已在 PASSIVE 阻尼模式。')
                return
            self._phase = 'wait_passive'
            self._deadline = now + 4.0
            self._set_status('阻尼：等待进入 PASSIVE…')
            self._publish(CMD_DAMP)
            self._log('▶ 阻尼宏：发送 command=1 (PASSIVE)')
        elif name == 'lie':
            if self._state == 'fixed down':
                self._finish_macro('已在 FIXEDDOWN。')
                return
            self._phase = 'wait_down'
            self._deadline = now + 5.0
            self._set_status('趴下：等待进入 FIXEDDOWN…')
            self._publish(CMD_DOWN)
            self._log('▶ 趴下宏：发送 command=2 (FIXEDDOWN)')
        elif name == 'rl':
            if self._state == 'rl':
                self._finish_macro('已在 RL (himloco)。')
                return
            if self._state != 'fixed stand':
                self._macro = None
                self._phase = None
                self._set_status('进入 RL 需要在 FIXEDSTAND；请先点“一键翻身站立”。', '#c62828')
                self._log('⚠ 进入 RL 需要先处于 FIXEDSTAND；当前: ' + self._state_name())
                return
            self._phase = 'to_rl'
            self._deadline = now + 3.5
            self._set_status('进入 RL：等待进入 rl 状态…')
            self._publish(CMD_RL)
            self._log('▶ RL 宏：发送 command=3 (RL=himloco)')
        elif name == 'stand':
            self._log('▶ 一键翻身站立：目标 PASSIVE → FIXEDDOWN → FIXEDSTAND(stand_up) → RL')
            if self._state == 'fixed stand':
                self._finish_macro('已在 FIXEDSTAND（stand_up）；等待自动切 RL。')
            elif self._state == 'rl':
                self._phase = 'to_passive'
                self._deadline = now + 3.0
                self._set_status('第一步：RL → PASSIVE 阻尼…')
                self._publish(CMD_DAMP)
            elif self._state == 'passive':
                self._phase = 'to_down'
                self._deadline = now + 4.0
                self._set_status('第二步：PASSIVE → FIXEDDOWN…')
                self._publish(CMD_DOWN)
            elif self._state == 'fixed down':
                self._phase = 'down_hold'
                self._hold_until = now + 2.0
                self._deadline = now + 6.0
                self._set_status('FIXEDDOWN 保持 2.0 s（等 dwell）…')
                self._publish(0)
            else:
                self._phase = 'wait_known'
                self._deadline = now + 3.0
                self._set_status('等待控制器 FSM 状态…')
                self._publish(0)

    def _tick(self):
        if self._closed or self._macro is None:
            return
        now = time.monotonic()
        if now > self._deadline:
            self._finish_macro(
                '超时 (%s/%s)，当前状态: %s' % (self._macro, self._phase, self._state_name()),
                success=False,
            )
            return
        if self._macro == 'damp':
            self._step_damp(now)
        elif self._macro == 'lie':
            self._step_lie(now)
        elif self._macro == 'rl':
            self._step_rl(now)
        elif self._macro == 'stand':
            self._step_stand(now)

    def _step_damp(self, now):
        if self._phase == 'wait_passive':
            if self._state == 'passive':
                self._finish_macro('已进入 PASSIVE 阻尼模式 (kp=0, kd=1)。')
            else:
                self._publish(CMD_DAMP)

    def _step_lie(self, now):
        if self._phase == 'wait_down':
            if self._state == 'fixed down':
                self._finish_macro('已进入 FIXEDDOWN（趴下）。')
            else:
                self._publish(CMD_DOWN)

    def _step_rl(self, now):
        if self._phase == 'to_rl':
            if self._state == 'rl':
                self._finish_macro('已进入 RL (himloco)，可发送速度指令。')
            else:
                self._publish(CMD_RL)

    def _step_stand(self, now):
        if self._phase == 'wait_known':
            if self._state != 'unknown':
                self._macro = None
                self._start_macro('stand')
            return

        if self._phase == 'to_passive':
            if self._state == 'passive':
                self._phase = 'to_down'
                self._deadline = now + 4.0
                self._set_status('第二步：PASSIVE → FIXEDDOWN…')
                self._publish(CMD_DOWN)
            else:
                self._publish(CMD_DAMP)
            return

        if self._phase == 'to_down':
            if self._state == 'fixed down':
                self._phase = 'down_hold'
                self._hold_until = now + 2.0
                self._deadline = now + 6.0
                self._set_status('FIXEDDOWN 保持 2.0 s（等 dwell）…')
                self._publish(0)
            else:
                self._publish(CMD_DOWN)
            return

        if self._phase == 'down_hold':
            if self._state == 'fixed stand':
                self._finish_macro('已翻身站立（FIXEDSTAND / stand_up）；随后自动切 RL。')
                return
            if self._state == 'rl':
                self._finish_macro('已翻身站立并进入 RL (himloco)。')
                return
            if self._state == 'passive':
                self._phase = 'to_down'
                self._deadline = now + 4.0
                self._set_status('回到 PASSIVE，重新进入 FIXEDDOWN…')
                self._publish(CMD_DOWN)
                return
            self._publish(0)
            if now >= self._hold_until:
                self._phase = 'to_stand'
                self._deadline = now + 5.0
                self._set_status('发送 command=2 → FIXEDSTAND（stand_up 模型）…')
                self._log('发送 command=2 → FIXEDSTAND(stand_up)')
                self._publish(CMD_DOWN)
            return

        if self._phase == 'to_stand':
            if self._state == 'fixed stand':
                self._finish_macro('已翻身站立（FIXEDSTAND / stand_up）；随后自动切 RL。')
                return
            if self._state == 'rl':
                self._finish_macro('已翻身站立并进入 RL (himloco)。')
                return
            if self._state == 'fixed down':
                self._publish(CMD_DOWN)
            elif self._state == 'passive':
                self._phase = 'to_down'
                self._deadline = now + 4.0
                self._set_status('回到 PASSIVE，重新进入 FIXEDDOWN…')
                self._publish(CMD_DOWN)
            else:
                self._publish(CMD_DOWN)

    # -------------------------------------------------------------- velocity
    def _on_send_velocity(self):
        if self._macro is not None:
            self._cancel_macro()
        if self._state != 'rl':
            self._set_status(
                '当前不是 RL 状态（%s）；请先一键翻身站立并等自动进入 RL。' % self._state_name(),
                '#c62828',
            )
            self._log('⚠ 未发送速度：当前状态不是 RL。')
            return
        ly = self._ly.value()
        lx = self._lx.value()
        rx = self._rx.value()
        self._publish(0, lx=lx, ly=ly, rx=rx)
        self._set_status('已发送 RL 速度: ly=%.2f lx=%.2f rx=%.2f' % (ly, lx, rx))
        self._log('速度指令: ly=%.2f lx=%.2f rx=%.2f' % (ly, lx, rx))

    def _on_stop_velocity(self):
        for box in (self._ly, self._lx, self._rx):
            box.setValue(0.0)
        self._publish(0)
        self._set_status('已停止移动（零速度，command=0）。')
        self._log('零速度 / command=0')

    # --------------------------------------------------------------- settings
    def save_settings(self, instance_settings):
        for key, box in (('ly', self._ly), ('lx', self._lx), ('rx', self._rx)):
            instance_settings.set_value(key, str(box.value()))

    def restore_settings(self, instance_settings):
        for key, box in (('ly', self._ly), ('lx', self._lx), ('rx', self._rx)):
            try:
                value = instance_settings.value(key)
                if value is not None:
                    box.setValue(float(value))
            except (TypeError, ValueError):
                pass

    def shutdown(self):
        self._closed = True
        if getattr(self, '_timer', None) is not None:
            self._timer.stop()


class RlFsmControl(Plugin):
    """rqt_gui_py plugin entry point (see plugin.xml)."""

    def __init__(self, context):
        super(RlFsmControl, self).__init__(context)
        self.setObjectName('RlFsmControl')
        self._widget = FsmControlWidget(context.node)
        if context.serial_number() > 1:
            self._widget.setWindowTitle(
                self._widget.windowTitle() + (' (%d)' % context.serial_number())
            )
        context.add_widget(self._widget)

    def shutdown_plugin(self):
        self._widget.shutdown()

    def save_settings(self, plugin_settings, instance_settings):
        self._widget.save_settings(instance_settings)

    def restore_settings(self, plugin_settings, instance_settings):
        self._widget.restore_settings(instance_settings)
