"""rqt page for the Go2 RL FSM (v0.0.6).

The FSM has only three states: PASSIVE / FIXEDDOWN / RL.  Model-based stand-up
is no longer an FSM state: this page sends a StandUp action goal
(control_input_msgs/action/StandUp) to /rl_quadruped_controller/stand_up.
The controller starts RL in its internal stand_up phase and automatically
switches to the main motion model (policy slot `rl`, currently walk_natural) when
stand_up is stable.  All state comes from:
  /rl_quadruped_controller/fsm_state   std_msgs/String  passive|fixed down|rl
  /rl_quadruped_controller/rl_phase    std_msgs/String  stand_up|locomotion|""
Commands still use /control_input (command 1 = PASSIVE, 2 = FIXEDDOWN; other
values stay in RL).  Body-frame twist (vx/vy/rz) is sent only in RL locomotion.
"""

import threading
import time

from rclpy.action import ActionClient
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

from control_input_msgs.action import StandUp
from control_input_msgs.msg import Inputs
from std_msgs.msg import String

STATE_TOPIC = '/rl_quadruped_controller/fsm_state'
PHASE_TOPIC = '/rl_quadruped_controller/rl_phase'
CONTROL_TOPIC = '/control_input'
STANDUP_ACTION = '/rl_quadruped_controller/stand_up'

STATE_COLOR = {
    'passive': '#37474f',
    'fixed down': '#5d4037',
    'rl': '#2e7d32',
}


class FsmControlWidget(QWidget):
    state_received = pyqtSignal(str)
    phase_received = pyqtSignal(str)
    action_event = pyqtSignal(str, object)

    def __init__(self, node):
        super().__init__()
        self._node = node
        self._state = 'unknown'
        self._phase = ''
        self._last_phase_logged = None
        self._closed = False

        self._action_lock = threading.Lock()
        self._standup_goal_handle = None
        self._standup_pending = False
        self._last_action_log = 0.0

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
        self._phase_sub = node.create_subscription(
            String, PHASE_TOPIC, self._on_phase_message, state_qos
        )
        self._standup_client = ActionClient(node, StandUp, STANDUP_ACTION)

        self.state_received.connect(self._apply_state)
        self.phase_received.connect(self._apply_phase)
        self.action_event.connect(self._handle_action_event)

        self._build_ui()
        self._refresh_ui()
        self._log('等待 controller 状态…（/rl_quadruped_controller/fsm_state）')
        self._log('流程：PASSIVE → command 2 → FIXEDDOWN → StandUp Action → RL stand_up → RL locomotion')

    # ------------------------------------------------------------------ UI
    def _build_ui(self):
        self.setWindowTitle('Go2 RL FSM Control')
        self.setMinimumWidth(480)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(12, 12, 12, 12)
        layout.setSpacing(8)

        title = QLabel('<b>Go2 RL FSM Control</b>')
        title.setStyleSheet('font-size: 16px;')
        layout.addWidget(title)
        hint = QLabel(
            'FSM 只有 <b>PASSIVE / FIXEDDOWN / RL</b>；没有 FIXEDSTAND。'
            '站立由 <b>StandUp Action</b> 触发（控制器在 RL 内部先跑 stand_up，稳定后自动切主运动模型 walk_natural）。'
        )
        hint.setWordWrap(True)
        hint.setStyleSheet('color: #555;')
        layout.addWidget(hint)

        self._state_label = QLabel('FSM 状态：等待 controller…')
        self._state_label.setWordWrap(True)
        self._state_label.setMinimumHeight(44)
        self._state_label.setAlignment(Qt.AlignCenter)
        self._state_label.setStyleSheet(
            'background:#eceff1; color:#263238; border-radius:4px; padding:8px; font-size:14px; font-weight:bold;'
        )
        layout.addWidget(self._state_label)

        self._status_label = QLabel('就绪。')
        self._status_label.setWordWrap(True)
        self._status_label.setStyleSheet('color: #1565c0;')
        layout.addWidget(self._status_label)

        # ---- Stand-up action + FSM commands --------------------------------
        ctrl_group = QGroupBox('站立（Action）与状态命令')
        ctrl_layout = QVBoxLayout(ctrl_group)
        self._standup_btn = QPushButton('调用站立  StandUp Action  (stand_up → 自动 walk_natural)')
        self._standup_btn.setMinimumHeight(48)
        self._standup_btn.setStyleSheet(
            'QPushButton { background:#2e7d32; color:white; font-weight:bold; font-size:14px; border-radius:4px; padding:8px; }'
            'QPushButton:hover { background:#388e3c; }'
            'QPushButton:pressed { background:#1b5e20; }'
            'QPushButton:disabled { background:#9e9e9e; }'
        )
        self._standup_btn.clicked.connect(self._on_standup_click)
        ctrl_layout.addWidget(self._standup_btn)

        row = QGridLayout()
        self._damp_btn = QPushButton('阻尼  PASSIVE (command 1)')
        self._down_btn = QPushButton('趴下  FIXEDDOWN (command 2)')
        self._stop_btn = QPushButton('停止移动 / 取消站立')
        for i, btn in enumerate((self._damp_btn, self._down_btn, self._stop_btn)):
            btn.setMinimumHeight(34)
        row.addWidget(self._damp_btn, 0, 0)
        row.addWidget(self._down_btn, 0, 1)
        row.addWidget(self._stop_btn, 0, 2)
        self._damp_btn.clicked.connect(self._on_damp)
        self._down_btn.clicked.connect(self._on_lie)
        self._stop_btn.clicked.connect(self._on_stop)
        ctrl_layout.addLayout(row)
        note = QLabel('没有“进入 RL”按钮：RL 只能由 StandUp Action（站立稳定后自动）或摔倒恢复进入。')
        note.setWordWrap(True)
        note.setStyleSheet('color: #555;')
        ctrl_layout.addWidget(note)
        layout.addWidget(ctrl_group)

        # ---- RL locomotion velocity ---------------------------------------
        vel_group = QGroupBox('RL locomotion 速度指令（只在 RL · locomotion 生效）')
        vel_layout = QGridLayout(vel_group)
        self._vx = self._spin_box(-0.60, 0.60, 0.05, 0.50)
        self._vy = self._spin_box(-0.40, 0.40, 0.05, 0.00)
        self._rz = self._spin_box(-0.60, 0.60, 0.05, 0.00)
        vel_layout.addWidget(QLabel('前后 vx (m/s，+前进):'), 0, 0)
        vel_layout.addWidget(self._vx, 0, 1)
        vel_layout.addWidget(QLabel('左右 vy (m/s，+左):'), 0, 2)
        vel_layout.addWidget(self._vy, 0, 3)
        vel_layout.addWidget(QLabel('旋转 rz (rad/s，+左转/CCW):'), 1, 0)
        vel_layout.addWidget(self._rz, 1, 1)
        self._send_vel_btn = QPushButton('发送移动')
        self._stop_vel_btn = QPushButton('停止移动')
        self._send_vel_btn.clicked.connect(self._on_send_velocity)
        self._stop_vel_btn.clicked.connect(self._on_stop_velocity)
        vel_layout.addWidget(self._send_vel_btn, 1, 2)
        vel_layout.addWidget(self._stop_vel_btn, 1, 3)
        vel_hint = QLabel('标准 body 坐标系：vx 前后（+ 前进）、vy 左右（+ 左）、rz 旋转（+ 逆时针/左转）。'
                          '消息 = header(stamp) + command + geometry_msgs/Twist；速度锁存，停车请点停止。')
        vel_hint.setWordWrap(True)
        vel_hint.setStyleSheet('color: #555;')
        vel_layout.addWidget(vel_hint, 2, 0, 1, 4)
        layout.addWidget(vel_group)

        # ---- log -----------------------------------------------------------
        self._log_view = QPlainTextEdit()
        self._log_view.setReadOnly(True)
        self._log_view.setMaximumBlockCount(200)
        self._log_view.setMinimumHeight(125)
        self._log_view.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        layout.addWidget(self._log_view)

    @staticmethod
    def _spin_box(low, high, step, value):
        box = QDoubleSpinBox()
        box.setDecimals(2)
        box.setRange(low, high)
        box.setSingleStep(step)
        box.setValue(value)
        box.setKeyboardTracking(False)
        return box

    # --------------------------------------------------------------- helpers
    def _publish(self, command=0, vx=0.0, vy=0.0, rz=0.0):
        msg = Inputs()
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.header.frame_id = 'base'
        msg.command = int(command)
        msg.twist.linear.x = float(vx)
        msg.twist.linear.y = float(vy)
        msg.twist.angular.z = float(rz)
        self._pub.publish(msg)

    def _log(self, text):
        stamp = time.strftime('%H:%M:%S')
        self._log_view.appendPlainText('[%s] %s' % (stamp, text))
        bar = self._log_view.verticalScrollBar()
        bar.setValue(bar.maximum())

    def _set_status(self, text, color='#1565c0'):
        self._status_label.setText(text)
        self._status_label.setStyleSheet('color: %s;' % color)

    def _on_state_message(self, msg):
        # Called from rqt's rclpy spinner thread -> Qt signal.
        self.state_received.emit(str(msg.data))

    def _on_phase_message(self, msg):
        self.phase_received.emit(str(msg.data))

    def _apply_state(self, text):
        state = text.strip().lower()
        if state not in STATE_COLOR:
            state = 'unknown'
        if state != self._state:
            self._state = state
            if state != 'rl':
                self._phase = ''
            self._log('FSM → ' + self._state_name())
        self._refresh_ui()

    def _apply_phase(self, text):
        phase = text.strip().lower()
        if phase != self._phase:
            self._phase = phase
            if phase:
                self._log('RL phase → ' + phase)
        self._refresh_ui()

    def _state_name(self):
        if self._state == 'passive':
            return 'PASSIVE · 阻尼 (kp=0, kd=1)'
        if self._state == 'fixed down':
            return 'FIXEDDOWN · 趴下 (PD)'
        if self._state == 'rl':
            if self._phase == 'stand_up':
                return 'RL · stand_up 翻身站立中（stand_up 模型）'
            if self._phase == 'locomotion':
                return 'RL · locomotion 主运动模型（walk_natural）'
            return 'RL（等待 phase）'
        return 'UNKNOWN（等待 controller）'

    def _refresh_ui(self):
        text = 'FSM 状态：' + self._state_name()
        self._state_label.setText(text)
        if self._state == 'rl' and self._phase == 'stand_up':
            color = '#1565c0'
        elif self._state == 'rl' and self._phase == 'locomotion':
            color = '#2e7d32'
        else:
            color = STATE_COLOR.get(self._state, '#78716c')
        self._state_label.setStyleSheet(
            'background:#eceff1; color:%s; border-radius:4px; padding:8px; '
            'font-size:14px; font-weight:bold;' % color
        )
        self._standup_btn.setEnabled(not self._standup_pending)
        can_move = (
            self._state == 'rl'
            and self._phase == 'locomotion'
            and not self._standup_pending
        )
        self._send_vel_btn.setEnabled(can_move)
        self._vx.setEnabled(can_move)
        self._vy.setEnabled(can_move)
        self._rz.setEnabled(can_move)
        if self._state == 'unknown':
            self._set_status('未收到 controller 状态；请确认 rl_quadruped_controller 已启动。', '#c62828')
        elif self._status_label.text().startswith('未收到 controller 状态'):
            self._set_status('已连接 controller。')

    # -------------------------------------------------------------- stand-up
    def _on_standup_click(self):
        if self._standup_pending:
            self._set_status('StandUp Action 正在进行中…', '#e67700')
            return
        if not self._standup_client.wait_for_server(timeout_sec=0.2):
            self._set_status(
                'StandUp Action server 不可用（/rl_quadruped_controller/stand_up）。'
                '确认 controller 已 active 且配置了 policy_models.stand。',
                '#c62828',
            )
            return
        self._standup_pending = True
        self._refresh_ui()
        self._set_status('StandUp goal 发送中…')
        self._log('▶ 发送 StandUp action goal')
        future = self._standup_client.send_goal_async(
            StandUp.Goal(), feedback_callback=self._on_standup_feedback
        )
        future.add_done_callback(self._on_standup_goal_response)

    def _on_standup_goal_response(self, future):
        try:
            goal_handle = future.result()
        except Exception as exc:  # noqa: BLE001
            self.action_event.emit('rejected', str(exc))
            return
        if goal_handle is None or not goal_handle.accepted:
            self.action_event.emit('rejected', 'goal 被 controller 拒绝')
            return
        with self._action_lock:
            self._standup_goal_handle = goal_handle
        self.action_event.emit('accepted', None)
        goal_handle.get_result_async().add_done_callback(self._on_standup_result)

    def _on_standup_feedback(self, feedback_msg):
        fb = feedback_msg.feedback
        self.action_event.emit(
            'feedback',
            (str(fb.phase), str(fb.fsm_state), float(fb.elapsed_sec),
             float(fb.projected_gravity_z), float(fb.joint_error)),
        )

    def _on_standup_result(self, future):
        wrapped = future.result()
        with self._action_lock:
            self._standup_goal_handle = None
        result = wrapped.result
        self.action_event.emit(
            'result', (int(wrapped.status), bool(result.success), str(result.message))
        )

    def _handle_action_event(self, kind, payload):
        if kind == 'accepted':
            self._log('StandUp goal 已接受')
            self._set_status('调用站立中：等待 stand_up 稳定后自动进入 walk_natural…')
        elif kind == 'rejected':
            self._standup_pending = False
            self._refresh_ui()
            self._log('⚠ StandUp goal 被拒绝：' + str(payload))
            self._set_status('StandUp goal 被拒绝：' + str(payload), '#c62828')
        elif kind == 'feedback':
            phase, fsm_state, elapsed, gz, qerr = payload
            self._set_status(
                'StandUp Action: phase=%s · fsm=%s · %.2f s · gz=%.3f · qerr=%.3f'
                % (phase, fsm_state, elapsed, gz, qerr)
            )
            now = time.monotonic()
            if phase != self._last_phase_logged or now - self._last_action_log >= 1.0:
                self._last_phase_logged = phase
                self._last_action_log = now
                self._log(
                    'StandUp feedback: phase=%s fsm=%s elapsed=%.2f gz=%.3f qerr=%.3f'
                    % (phase, fsm_state, elapsed, gz, qerr)
                )
        elif kind == 'result':
            status, success, message = payload
            self._standup_pending = False
            self._last_phase_logged = None
            self._refresh_ui()
            if success:
                self._log('✓ StandUp Action 成功：' + message)
                self._set_status('✓ 站立稳定 → 已自动进入 walk_natural（RL locomotion）。', '#2e7d32')
            else:
                self._log('⚠ StandUp Action 结束：status=%s success=%s message=%s'
                          % (status, success, message))
                self._set_status('StandUp Action 未成功：' + message, '#c62828')

    # -------------------------------------------------------------- commands
    def _on_damp(self):
        self._publish(1)
        self._set_status('已发送 command=1（PASSIVE 阻尼）。')
        self._log('command=1 → PASSIVE 阻尼')

    def _on_lie(self):
        self._publish(2)
        self._set_status('已发送 command=2（FIXEDDOWN 趴下）。')
        self._log('command=2 → FIXEDDOWN 趴下')

    def _on_stop(self):
        goal = None
        with self._action_lock:
            goal = self._standup_goal_handle
        if goal is not None:
            goal.cancel_goal_async()
            self._log('取消 StandUp goal（controller 将回 PASSIVE 阻尼）')
        for box in (self._vx, self._vy, self._rz):
            box.setValue(0.0)
        self._publish(0)
        self._set_status('已发 command=0、零速度' + ('；StandUp 取消中…' if goal is not None else '。'))
        if goal is None:
            self._log('停止：command=0、零速度')

    def _on_send_velocity(self):
        if self._state != 'rl' or self._phase != 'locomotion':
            self._set_status(
                '当前不是 RL locomotion（%s）；请先调用站立并等自动进入 walk_natural。'
                % self._state_name(),
                '#c62828',
            )
            self._log('⚠ 未发送速度：当前不是 RL locomotion。')
            return
        if self._standup_pending:
            self._set_status('StandUp Action 进行中，暂不发送速度。', '#c62828')
            return
        vx = self._vx.value()
        vy = self._vy.value()
        rz = self._rz.value()
        self._publish(0, vx=vx, vy=vy, rz=rz)
        self._set_status('已发送 RL locomotion 速度: vx=%.2f vy=%.2f rz=%.2f' % (vx, vy, rz))
        self._log('速度指令（body）: vx=%.2f vy=%.2f rz=%.2f' % (vx, vy, rz))

    def _on_stop_velocity(self):
        for box in (self._vx, self._vy, self._rz):
            box.setValue(0.0)
        self._publish(0)
        self._set_status('已停止移动（零速度，command=0）。')
        self._log('零速度 / command=0')

    # --------------------------------------------------------------- settings
    def save_settings(self, instance_settings):
        for key, box in (('vx', self._vx), ('vy', self._vy), ('rz', self._rz)):
            instance_settings.set_value(key, str(box.value()))

    def restore_settings(self, instance_settings):
        for key, box in (('vx', self._vx), ('vy', self._vy), ('rz', self._rz)):
            try:
                value = instance_settings.value(key)
                if value is not None:
                    box.setValue(float(value))
            except (TypeError, ValueError):
                pass

    def shutdown(self):
        self._closed = True
        with self._action_lock:
            goal = self._standup_goal_handle
        if goal is not None:
            goal.cancel_goal_async()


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
