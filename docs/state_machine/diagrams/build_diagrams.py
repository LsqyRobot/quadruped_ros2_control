"""Build the Excalidraw source scenes for docs/state_machine/README.md (v0.0.6).

Pure standard-library Python: emits three .excalidraw files next to this script
(or into $DIAGRAM_OUT).  Render them to PNG/SVG with the official CLI, e.g.:

  pnpm dlx @excalidraw/cli@1.4.0 render \
    docs/state_machine/diagrams/go2_rl_fsm_overview.excalidraw \
    --out docs/state_machine/diagrams/go2_rl_fsm_overview.png --scale 1.5

The CLI needs an installed Chrome/Chromium/Edge/Firefox (pass --browser-path if
it is not discovered).  Open the .excalidraw file at https://excalidraw.com/
(File -> Open / drag & drop) to edit by hand.  Layout, colours and wording live
in this script; edit both the scene and the PNG when the state machine changes.

v0.0.6 scenes:
  - go2_rl_fsm_overview    : PASSIVE / FIXEDDOWN / RL; RL = stand_up -> locomotion phases
  - go2_rl_standup_entry   : StandUp Action route by current FSM state -> RL stand_up
  - go2_rl_standup_action  : rqt click -> Action -> stand_up -> locomotion -> result
"""

import json
import math
import os
import random
import string
import time
from pathlib import Path

OUT = Path(os.environ.get('DIAGRAM_OUT', str(Path(__file__).resolve().parent)))
OUT.mkdir(parents=True, exist_ok=True)
OUT.mkdir(parents=True, exist_ok=True)
TS = 1798291200000
B36 = string.digits + 'ABCDEFGHIJKLMNOPQRSTUVWXYZ'
WHITE = '#ffffff'
INK = '#1e1e1e'
GRAY = '#495057'
MUTED = '#68707a'


def b36(n):
    s = ''
    while n:
        n, r = divmod(n, 36)
        s = B36[r] + s
    return s or '0'


def seed_of(s):
    return 100000 + sum((i + 1) * ord(c) for i, c in enumerate(s)) * 7919 % 9000000


def text_width(line, fs):
    w = 0.0
    for ch in line:
        o = ord(ch)
        if o >= 128:
            w += fs * 1.0
        elif ch == ' ':
            w += fs * 0.30
        elif ch in "ilI.,'`|!:;()[]":
            w += fs * 0.33
        elif ch in 'mwMW@':
            w += fs * 0.86
        elif ch.isupper():
            w += fs * 0.68
        elif ch in '-–—→←≤≥∧·×+=':
            w += fs * 0.62
        else:
            w += fs * 0.56
    return w


def text_size(text, fs):
    lines = text.split('\n')
    w = max(text_width(l, fs) for l in lines)
    h = len(lines) * fs * 1.25
    return w, h


class Scene:
    def __init__(self, label, width, height):
        self.label = label
        self.width = width
        self.height = height
        self.elements = []
        self.n = 0
        self.group_seq = 0

    def _base(self, typ, **kw):
        self.n += 1
        sid = f"{self.label}-{self.n:03d}"
        seed = seed_of(sid)
        el = {
            'id': sid,
            'type': typ,
            'x': 0,
            'y': 0,
            'width': 0,
            'height': 0,
            'angle': 0,
            'strokeColor': INK,
            'backgroundColor': 'transparent',
            'fillStyle': 'solid',
            'strokeWidth': 2,
            'strokeStyle': 'solid',
            'roughness': 1,
            'opacity': 100,
            'groupIds': [],
            'frameId': None,
            'roundness': None,
            'seed': seed,
            'version': 1,
            'versionNonce': (seed * 37 + 13) % 2147483000,
            'isDeleted': False,
            'boundElements': None,
            'updated': TS + self.n * 17,
            'link': None,
            'locked': False,
            'index': 'a' + b36(self.n).rjust(4, '0'),
        }
        el.update(kw)
        return el

    def new_group(self):
        self.group_seq += 1
        return f"{self.label}-grp-{self.group_seq:03d}"

    # ---- basic shapes -----------------------------------------------------
    def rect(self, x, y, w, h, fill, stroke, rounded=True, stroke_width=2,
             description=None, group=None):
        el = self._base(
            'rectangle', x=x, y=y, width=w, height=h,
            strokeColor=stroke, backgroundColor=fill,
            strokeWidth=stroke_width, roughness=1,
            roundness={'type': 3} if rounded else None,
        )
        if description:
            el['customData'] = {'description': description}
        if group:
            el['groupIds'] = [group]
        self.elements.append(el)
        return el

    def ellipse(self, cx, cy, w, h, fill, stroke, stroke_width=2):
        el = self._base(
            'ellipse', x=cx - w / 2, y=cy - h / 2, width=w, height=h,
            strokeColor=stroke, backgroundColor=fill,
            strokeWidth=stroke_width, roughness=1,
        )
        self.elements.append(el)
        return el

    def diamond(self, cx, cy, w, h, fill, stroke, stroke_width=2):
        el = self._base(
            'diamond', x=cx - w / 2, y=cy - h / 2, width=w, height=h,
            strokeColor=stroke, backgroundColor=fill,
            strokeWidth=stroke_width, roughness=1,
            roundness={'type': 2},
        )
        self.elements.append(el)
        return el

    # ---- text -------------------------------------------------------------
    def text(self, cx, cy, text, fs=16, color=INK, align='center', group=None,
             container=None, weight=None):
        """Add text centred at (cx, cy) (top-left for align='left' uses cx as left)."""
        w, h = text_size(text, fs)
        if align == 'center':
            x = cx - w / 2
        elif align == 'right':
            x = cx - w
        else:
            x = cx
        y = cy - h / 2
        el = self._base(
            'text', x=x, y=y, width=w, height=h,
            strokeColor=color, backgroundColor='transparent',
            text=text, fontSize=fs, fontFamily=5,
            textAlign=align, verticalAlign='middle',
            containerId=container, originalText=text,
            autoResize=True, lineHeight=1.25,
            roundness=None, roughness=1,
        )
        if weight:
            el['fontWeight'] = weight
        if group:
            el['groupIds'] = [group]
        self.elements.append(el)
        return el

    def text_box(self, cx, cy, text, fs=15, color=INK, align='center', group=None,
                 container=None, weight=None):
        """Text with a translucent/white backing pad (breaks underlines)."""
        w, h = text_size(text, fs)
        if align == 'center':
            x = cx - w / 2
        elif align == 'right':
            x = cx - w
        else:
            x = cx
        y = cy - h / 2
        # white backdrop without border, grouped with the text
        bg_group = group or self.new_group()
        pad = 5
        self.rect(x - pad, y - pad + 1, w + 2 * pad, h + 2 * pad - 2,
                  WHITE, 'transparent', rounded=True, stroke_width=0,
                  group=bg_group)
        el = self.text(cx, cy, text, fs=fs, color=color, align=align,
                       group=bg_group, container=container, weight=weight)
        return el

    # ---- arrows / lines ---------------------------------------------------
    def arrow(self, points, color=INK, stroke_style='solid', stroke_width=2.2,
              label=None, label_xy=None, label_fs=15, label_color=None,
              end_head='triangle', start_head=None, label_box=False,
              label_align='center', roughness=1):
        xs = [p[0] for p in points]
        ys = [p[1] for p in points]
        x = min(xs)
        y = min(ys)
        rel = [[px - x, py - y] for px, py in points]
        el = self._base(
            'arrow', x=x, y=y, width=max(xs) - x, height=max(ys) - y,
            strokeColor=color, backgroundColor='transparent',
            strokeWidth=stroke_width, strokeStyle=stroke_style,
            roughness=roughness, endArrowhead=end_head,
            startArrowhead=start_head, elbowed=False,
            points=rel, lastCommittedPoint=None,
            startBinding=None, endBinding=None,
            fixedSegments=None, startIsSpecial=False, endIsSpecial=False,
            roundness=None,
        )
        self.elements.append(el)
        if label:
            lx, ly = label_xy if label_xy is not None else points[len(points) // 2]
            if label_box:
                self.text_box(lx, ly, label, fs=label_fs,
                              color=label_color or color, align=label_align)
            else:
                self.text(lx, ly, label, fs=label_fs,
                          color=label_color or color, align=label_align)
        return el

    def line(self, points, color=INK, stroke_style='solid', stroke_width=2.0):
        return self.arrow(points, color=color, stroke_style=stroke_style,
                          stroke_width=stroke_width, end_head=None)

    # ---- composite --------------------------------------------------------
    def card(self, x, y, w, h, title, lines, fill, stroke, title_fs=28,
             body_fs=15, title_color=None, body_color=None, description=None,
             title_gap=11, line_gap=2):
        g = self.new_group()
        self.rect(x, y, w, h, fill, stroke, rounded=True, group=g,
                  description=description or title)
        title_h = title_fs * 1.25
        lines_h = sum(line_fs * 1.25 + line_gap for line_fs in
                      ([body_fs] * len(lines))) if lines else 0
        total = title_h + (title_gap if lines else 0) + lines_h
        top = y + h / 2 - total / 2
        self.text(x + w / 2, top + title_h / 2, title, fs=title_fs,
                  color=title_color or stroke, group=g)
        cur = top + title_h + title_gap
        for ln in lines:
            self.text(x + w / 2, cur + body_fs * 1.25 / 2, ln, fs=body_fs,
                      color=body_color or GRAY, group=g)
            cur += body_fs * 1.25 + line_gap
        return g

    def note(self, x, y, w, h, title, lines, fill='#fff9db', stroke='#b08d00',
             title_fs=17, body_fs=14, title_color=None, body_color=None,
             align='left', pad=16):
        g = self.new_group()
        self.rect(x, y, w, h, fill, stroke, rounded=True, group=g,
                  stroke_width=1.6)
        ty = y + pad
        self.text(x + pad, ty + title_fs * 1.25 / 2, title, fs=title_fs,
                  color=title_color or stroke, align='left', group=g)
        cur = ty + title_fs * 1.25 + 6
        for ln in lines:
            self.text(x + pad, cur + body_fs * 1.25 / 2, ln, fs=body_fs,
                      color=body_color or GRAY, align='left', group=g)
            cur += body_fs * 1.25 + 2
        return g

    def dump(self, filename):
        scene = {
            'type': 'excalidraw',
            'version': 2,
            'source': 'https://excalidraw.com',
            'elements': self.elements,
            'appState': {
                'viewBackgroundColor': '#ffffff',
                'gridSize': None,
                'currentItemFontFamily': 5,
                'currentItemRoughness': 1,
                'currentItemStrokeWidth': 2,
                'currentItemStrokeColor': INK,
                'currentItemBackgroundColor': 'transparent',
                'currentItemFillStyle': 'solid',
                'currentItemStrokeStyle': 'solid',
                'currentItemOpacity': 100,
            },
            'files': {},
        }
        p = OUT / filename
        p.write_text(json.dumps(scene, ensure_ascii=False, indent=1))
        print(f'wrote {p} ({len(self.elements)} elements)')
        return p





# =========================================================================
# v0.0.6 scene 1: 3-state FSM overview (RL = composite stand_up -> locomotion)
# =========================================================================
def build_overview():
    s = Scene('overview', 1840, 1130)
    s.text(64, 46, 'Go2 RL 控制器状态机（v0.0.6）', fs=32, align='left')
    s.text(64, 84,
           'rl_quadruped_controller · 3 个 FSM 状态（无 FIXEDSTAND）· RL 内部 phase：stand_up → locomotion · 500 Hz',
           fs=14.5, color=MUTED, align='left')

    # legend / reading notes (top-left)
    s.note(60, 108, 880, 128, '图例 / 读图要点', [
        '• 实线 = command 手动触发；绿色 = stand_up 稳定 → locomotion 自动切换（phase 内，非 FSM 转移）',
        '• 红色虚线 = 摔倒检测 / 自动恢复（无 StandUp Action goal）',
        '• command 3 不再使用；FIXEDDOWN 的 command 2 也不再去站立。',
        '• 进入 PASSIVE/FIXEDDOWN 会清 command=0；stand_up 开始前清 command 与 twist（vx/vy/rz）；RL locomotion 零速度起步。',
    ], fill='#f8f9fa', stroke='#868e96', title_fs=15, body_fs=12.5, pad=12)

    # StandUp Action callout (top-right)
    s.note(1000, 44, 770, 150, 'StandUp Action  /rl_quadruped_controller/stand_up', [
        'Goal 空；Feedback: waiting_down | damping | stand_up（约 10 Hz）；Result: success + message',
        '入口路径（按当前 FSM 状态，详见图 2）：PASSIVE(无 pending) → 先 FIXEDDOWN → dwell；',
        'PASSIVE(pending) → 接续阻尼；FIXEDDOWN → 等 dwell；RL locomotion → 阻尼 0.6 s；',
        'RL stand_up → reject；cancel → PASSIVE 阻尼；command 1/2 可 abort；最终到 RL stand_up',
    ], fill='#fff9db', stroke='#b08d00', title_fs=15.5, body_fs=12.5, pad=12)

    # state cards PASSIVE / FIXEDDOWN
    card_y, card_h = 300, 160
    s.card(60, card_y, 300, card_h, 'PASSIVE', [
        '阻尼模式',
        'kp=0 · kd=1 · command=0',
    ], '#e7f5ff', '#1971c2', title_fs=26, body_fs=14, title_gap=10, line_gap=2)
    s.card(480, card_y, 300, card_h, 'FIXEDDOWN', [
        '趴下 · 旧 PD（无 down 槽）',
        'tanh 1.2 s 插值 → down_pos',
        'dwell 1.8 s 后才接受切换',
        'command 2 不再去站立',
    ], '#fff3bf', '#e67700', title_fs=26, body_fs=13, title_gap=8, line_gap=1)

    # RL composite container
    s.rect(960, 225, 820, 385, '#f3fbf5', '#2b8a3e', rounded=True, stroke_width=2.2)
    s.text(1370, 251, 'RL（FSM 状态，fsm_state = "rl"）', fs=22, color='#2b8a3e')
    s.text(1370, 280, '内部 phase 由 rl_phase 发布：stand_up → locomotion（无 FSM 状态切换）',
           fs=12.5, color='#495057')
    s.card(990, 320, 330, 215, 'phase = stand_up', [
        'policy slot: stand（stand_up ONNX）',
        '最短 1.8 s + 稳定门限 0.3 s',
        '入口：StandUp Action / 摔倒恢复',
        '进入时清 command 与速度',
    ], '#e5dbff', '#6741d9', title_fs=19, body_fs=13, title_gap=10, line_gap=3)
    s.card(1440, 320, 310, 215, 'phase = locomotion', [
        'policy slot: rl = 主运动模型',
        '当前 walk_natural（换 folder 即换模型）',
        'command 1/2 离开 RL；其它保持',
        '速度 vx/vy/rz；自动摔倒检测',
    ], '#d3f9d8', '#2b8a3e', title_fs=19, body_fs=13, title_gap=10, line_gap=3)
    s.arrow([(1320, 430), (1440, 430)], color='#2b8a3e', stroke_width=2.6)
    s.text(1378, 388, 'gate 满足\n1.8 s + 0.3 s', fs=12.5, color='#2b8a3e')

    # Action box -> RL container
    s.arrow([(1390, 194), (1390, 225)], color='#b08d00', stroke_width=2.4)

    # main command PASSIVE -> FIXEDDOWN
    s.arrow([(360, 380), (480, 380)], color=INK)
    s.text_box(420, 343, 'command 2', fs=14, color=INK)

    # command1 arc FIXEDDOWN -> PASSIVE (dwell)
    s.arrow([(560, card_y), (560, 272), (300, 272), (300, card_y)],
            color=INK, stroke_width=1.9)
    s.text_box(430, 250, 'command 1 · dwell 1.8 s 后', fs=12.5, color=INK)

    # RL -> PASSIVE command1 lane
    y1 = 660
    s.arrow([(1080, 610), (1080, y1), (160, y1), (160, card_y + card_h)],
            color=INK, stroke_width=1.9)
    s.text_box(620, y1 - 22, 'command 1（RL → PASSIVE）', fs=13, color=INK)

    # RL -> FIXEDDOWN command2 lane
    y2 = 735
    s.arrow([(1200, 610), (1200, y2), (670, y2), (670, card_y + card_h)],
            color=INK, stroke_width=1.9)
    s.text_box(930, y2 - 22, 'command 2（RL → FIXEDDOWN）', fs=13, color=INK)

    # fall detection lane RL locomotion -> PASSIVE
    y_fall = 810
    s.arrow([(1740, 610), (1740, y_fall), (90, y_fall), (90, card_y + card_h)],
            color='#c92a2a', stroke_style='dashed', stroke_width=2.3)
    s.text_box(900, y_fall - 24,
               '摔倒检测（仅 RL locomotion，command ≠ 1/2）：projected gz > −0.5 连续 0.4 s → PASSIVE 阻尼',
               fs=13, color='#c92a2a')

    # fall pending damping -> RL stand_up
    y_rec = 900
    s.arrow([(60, 430), (28, 430), (28, y_rec), (1140, y_rec), (1140, 610)],
            color='#c92a2a', stroke_style='dashed', stroke_width=2.3)
    s.text_box(600, y_rec - 22,
               'pending：PASSIVE 阻尼 0.6 s 后 → RL stand_up（自动，无 Action goal）',
               fs=13, color='#c92a2a')

    # bottom notes
    s.note(60, 945, 1720, 140, '读图要点', [
        '• 3 个 FSM 状态：PASSIVE / FIXEDDOWN / RL；stand_up 与 locomotion 是 RL 的内部 phase（rl_phase），不是 FSM 状态。',
        '• FIXEDDOWN dwell 1.8 s 后只认 command 1 回 PASSIVE；要进入 RL 必须用 StandUp Action 或摔倒恢复（图 2 / 图 3）。',
        '• 进入 PASSIVE / FIXEDDOWN 会清 command=0；开始 stand_up 前清 command 与 twist（vx/vy/rz）；RL locomotion 以零速度起步。',
        '• command 1/2 在 dwell 外始终优先；正在进行的 StandUp Action 会被 abort（1 → PASSIVE；RL/PASSIVE 下 2 → FIXEDDOWN）。',
    ], fill='#f8f9fa', stroke='#868e96', title_fs=14.5, body_fs=12.5, pad=12)
    return s


# =========================================================================
# v0.0.6 scene 2: StandUp Action route flowchart (by current FSM state)
# =========================================================================
def build_standup_entry():
    s = Scene('entry', 1840, 1110)
    s.text(64, 42, 'StandUp Action：按当前 FSM 状态进入 RL stand_up', fs=31, align='left')
    s.text(64, 82,
           'action /rl_quadruped_controller/stand_up（control_input_msgs/action/StandUp）· 空 Goal · Feedback: waiting_down / damping / stand_up · Result: success + message',
           fs=14, color=MUTED, align='left')

    # start
    s.rect(610, 112, 620, 62, '#fff9db', '#b08d00', rounded=True, stroke_width=2)
    s.text(920, 143, '收到 StandUp Action goal（同一时间只接受 1 个）', fs=16, color='#7a4c00')
    s.arrow([(920, 174), (920, 208)], color=GRAY, stroke_width=1.8)
    s.line([(260, 208), (1568, 208)], color=GRAY, stroke_width=1.8)
    centers = [260, 696, 1132, 1568]
    for cx in centers:
        s.arrow([(cx, 208), (cx, 235)], color=GRAY, stroke_width=1.8)

    # 4 state cards: PASSIVE / FIXEDDOWN / RL locomotion / RL stand_up
    cards = [
        (55, '① 当前 PASSIVE', [
            '无 pending：先 FIXEDDOWN',
            '   等 1.8 s dwell → RL stand_up',
            '有 fall pending：接续阻尼',
            '   到 0.6 s → RL stand_up',
        ], '#e7f5ff', '#1971c2'),
        (491, '② 当前 FIXEDDOWN', [
            '等 FIXEDDOWN 的 1.8 s dwell',
            '（已过则立即）',
            '→ RL stand_up',
        ], '#fff3bf', '#e67700'),
        (927, '③ 当前 RL · locomotion', [
            '先进入 PASSIVE 阻尼',
            '0.6 s（fall_recovery.damping_seconds）',
            '→ RL stand_up',
        ], '#d3f9d8', '#2b8a3e'),
        (1363, '④ 当前 RL · stand_up', [
            '已有 stand_up 在跑',
            'goal 被 reject / abort',
            '（不会并行第二个）',
        ], '#ffe3e3', '#c92a2a'),
    ]
    for x, title, lines, fill, stroke in cards:
        s.card(x, 235, 410, 155, title, lines, fill, stroke,
               title_fs=19, body_fs=13, title_gap=9, line_gap=3)

    # merge first three routes -> common RL stand_up box
    for cx in centers[:3]:
        s.arrow([(cx, 390), (cx, 437)], color=GRAY, stroke_width=1.8)
    s.line([(260, 437), (1132, 437)], color=GRAY, stroke_width=1.8)
    s.arrow([(840, 437), (840, 493)], color=GRAY, stroke_width=2)

    # common RL stand_up phase
    s.rect(400, 495, 880, 128, '#e5dbff', '#6741d9', rounded=True, stroke_width=2.2)
    s.text(840, 523, 'RL stand_up phase（fsm_state = rl · rl_phase = stand_up）', fs=18, color='#6741d9')
    s.text(840, 556, 'policy slot: stand（stand_up ONNX）· 最短 1.8 s + 门限 0.3 s', fs=13.5, color=GRAY)
    s.text(840, 586, '进入时清 command 与速度；feedback.phase = stand_up', fs=13, color=GRAY)
    s.arrow([(840, 623), (840, 671)], color=GRAY, stroke_width=2)

    # gate box
    s.rect(400, 675, 880, 112, '#fff9db', '#e67700', rounded=True, stroke_width=2)
    s.text(840, 702, 'stand_up stability gate（每 500 Hz tick）', fs=16, color='#7a4c00')
    s.text(840, 734, 'gz ≤ −0.90 且 mean|q − q_default| ≤ 0.35 rad 连续 0.30 s（150 ticks）', fs=13, color=GRAY)
    s.text(840, 762, '并且 phase 已运行 ≥ 1.8 s（900 ticks）；auto_stand_to_rl: true → 自动交接', fs=13, color=GRAY)
    s.arrow([(840, 787), (840, 831)], color=GRAY, stroke_width=2)

    # locomotion phase
    s.rect(400, 835, 880, 108, '#d3f9d8', '#2b8a3e', rounded=True, stroke_width=2.2)
    s.text(840, 861, 'RL locomotion phase（fsm_state = rl · rl_phase = locomotion）', fs=18, color='#2b8a3e')
    s.text(840, 892, 'policy slot: rl = 主运动模型（当前 walk_natural；更换 folder 即更换模型，FSM 不变）', fs=13, color=GRAY)
    s.text(840, 919, '零速度起步；之后由 /control_input 的 twist vx/vy/rz 控制', fs=13, color=GRAY)
    s.arrow([(840, 943), (840, 973)], color=GRAY, stroke_width=2)

    # success
    s.rect(400, 977, 880, 62, '#d3f9d8', '#2b8a3e', rounded=True, stroke_width=2)
    s.text(840, 1008, 'StandUp Action result: success=true · message="stand_up stable; main motion model (slot \'rl\') active"',
           fs=13.5, color='#2b8a3e')

    # side notes
    s.note(1325, 495, 465, 250, '取消 / 覆盖 / 失败', [
        '• cancel → 回 PASSIVE 阻尼并 abort goal',
        '• command 1 → PASSIVE；command 2（RL/PASSIVE）',
        '   → FIXEDDOWN；均 abort goal',
        '• command 3/0 不改变状态',
        '• auto_stand_to_rl=false 或门限一直不满足：',
        '   停在 stand_up，无超时/重试（已知问题）',
        '• goal 的 cancel result 为 canceled / success=false',
    ], fill='#f8f9fa', stroke='#868e96', title_fs=14.5, body_fs=12.5, pad=13)
    s.note(1325, 772, 465, 235, '其他入口：自动摔倒恢复', [
        '• RL locomotion 检测到摔倒：',
        '   → PASSIVE 阻尼 0.6 s → RL stand_up',
        '   → gate → RL locomotion',
        '• 自动恢复不创建 Action goal、没有 result；',
        '   用 fsm_state / rl_phase / 日志观察',
        '• 启动 PASSIVE 机器人可能还站着：',
        '   Action 先 FIXEDDOWN 再站（安全路线）',
    ], fill='#fff9db', stroke='#b08d00', title_fs=14.5, body_fs=12.5, pad=13)
    return s


# =========================================================================
# v0.0.6 scene 3: rqt / StandUp Action sequence
# =========================================================================
def build_standup_action():
    s = Scene('action', 1840, 760)
    s.text(64, 42, 'rqt / StandUp Action：从点击到自动 walk_natural', fs=31, align='left')
    s.text(64, 82,
           'rqt_rl_fsm_control · ActionClient → /rl_quadruped_controller/stand_up · 订阅 fsm_state（passive|fixed down|rl）与 rl_phase（stand_up|locomotion）',
           fs=14, color=MUTED, align='left')

    cards = [
        ('① 页面：调用站立', [
            '点击绿色 StandUp 按钮',
            'send_goal_async(StandUp.Goal())',
            '同一时间只允许 1 个 goal',
            '（无“进入 RL”按钮 / 无宏）',
            '',
        ], '#f8f9fa', '#868e96'),
        ('② controller：按状态路由', [
            'PASSIVE → 先 FIXEDDOWN',
            'FIXEDDOWN → 等 dwell',
            'RL locomotion → 阻尼 0.6 s',
            'RL stand_up → reject',
            '（路径见图 2）',
        ], '#e7f5ff', '#1971c2'),
        ('③ RL · stand_up phase', [
            'policy slot: stand',
            '1.8 s 最短 + 门限 0.3 s',
            'feedback: phase=stand_up',
            'fsm_state=rl',
            'rl_phase=stand_up',
        ], '#e5dbff', '#6741d9'),
        ('④ 自动交接 → locomotion', [
            'gate 满足：gz ≤ −0.90 ·',
            'qerr ≤ 0.35 · 持续 0.30 s',
            'StateRL 内部 phase 切换',
            'policy slot: rl（walk_natural）',
            'rl_phase → locomotion',
        ], '#d3f9d8', '#2b8a3e'),
        ('⑤ Action success → 页面', [
            'result.success = true',
            '页面：RL · locomotion',
            '允许发送 vx / vy / rz',
            '取消/停止 → PASSIVE 阻尼',
            'goal 结束（10 Hz feedback）',
        ], '#fff3bf', '#e67700'),
    ]
    x0, gap, w, y, h = 50, 35, 320, 178, 292
    for i, (title, lines, fill, stroke) in enumerate(cards):
        x = x0 + i * (w + gap)
        s.card(x, y, w, h, title, lines, fill, stroke, title_fs=19,
               body_fs=13.5, title_gap=11, line_gap=5)
        if i > 0:
            s.arrow([(x - gap, y + h / 2), (x, y + h / 2)], color=INK, stroke_width=2.2)
    xs = [x0 + i * (w + gap) for i in range(5)]
    labels = ['', 'Action goal', '进入 stand_up', 'gate 满足', 'result']
    for i in range(1, 5):
        s.text_box(xs[i] - gap / 2, y + h / 2 - 27, labels[i], fs=12.5, color=GRAY)

    s.note(50, 510, 1740, 175, '读图要点', [
        '• 页面不再用 command 序列/宏调用站立：绿色按钮发带 feedback/result/cancel 的 StandUp Action；fsm_state 只有 passive / fixed down / rl，rl_phase 只有 stand_up / locomotion。',
        '• Action success 不是“goal 发送成功”：RL 的 stand_up phase 必须先达到 1.8 s + gate，自动切到 locomotion（主模型 slot rl），之后页面才允许速度按钮。',
        '• 取消站立 → controller 回 PASSIVE 并 abort goal；command 1/2 会 abort 正在进行的 goal（1→PASSIVE；RL/PASSIVE 下 2→FIXEDDOWN）。',
        '• 自动摔倒恢复走同样的 stand_up → locomotion，但不经过 Action、没有 result；PASSIVE 无 pending 时 Action 先 FIXEDDOWN 再站。',
    ], fill='#f8f9fa', stroke='#868e96', title_fs=14.5, body_fs=12.5, pad=13)
    return s


if __name__ == '__main__':
    build_overview().dump('go2_rl_fsm_overview.excalidraw')
    build_standup_entry().dump('go2_rl_standup_entry.excalidraw')
    build_standup_action().dump('go2_rl_standup_action.excalidraw')
