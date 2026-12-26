"""Build the Excalidraw source scenes for docs/state_machine/README.md.

Pure standard-library Python: emits three .excalidraw files next to this script
(or into $DIAGRAM_OUT). Render them to PNG/SVG with the official CLI, e.g.:

  pnpm dlx @excalidraw/cli@1.4.0 render \
    docs/state_machine/diagrams/go2_rl_fsm_overview.excalidraw \
    --out docs/state_machine/diagrams/go2_rl_fsm_overview.png --scale 1.5

The CLI needs an installed Chrome/Chromium/Edge/Firefox (pass --browser-path if
it is not discovered). Open the .excalidraw file at https://excalidraw.com/
(File -> Open / drag & drop) to edit by hand.  Layout, colours and wording live
in this script; edit both the scene and the PNG when the state machine changes.
"""

"""Generate Excalidraw-style state-machine diagrams for docs/state_machine.

Hand-built .excalidraw scenes (rectangles, diamonds, rounded cards, arrows and
labels) rendered to PNG/SVG by @excalidraw/cli.  The .excalidraw files remain
editable at https://excalidraw.com/.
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
# 1. Overview: main flow + auto handoff + fall recovery + command overrides
# =========================================================================
def build_overview():
    s = Scene('overview', 1840, 1120)
    s.text(64, 48, 'Go2 RL 控制器状态机', fs=34, align='left')
    s.text(64, 86, 'rl_quadruped_controller · v0.0.5 引入 / v0.0.6 沿用 · 500 Hz · 默认 ONNX',
           fs=15, color=MUTED, align='left')

    # state cards -----------------------------------------------------------
    card_y, card_h = 340, 176
    cards = [
        ('PASSIVE', 70, 300, '#e7f5ff', '#1971c2', [
            '阻尼模式',
            'kp=0 · kd=1 · command=0',
        ]),
        ('FIXEDDOWN', 500, 300, '#fff3bf', '#e67700', [
            '趴下 · 旧 PD（无 down 槽）',
            'tanh 1.2 s 插值 → down_pos',
            'dwell 1.8 s 后才接受 command',
        ]),
        ('FIXEDSTAND', 930, 300, '#e5dbff', '#6741d9', [
            'stand_up ONNX · 翻身站立',
            'dwell 1.8 s 后检查自动交接',
            'command 3 也可直接进 RL（dwell 后）',
        ]),
        ('RL', 1360, 300, '#d3f9d8', '#2b8a3e', [
            'himloco ONNX',
            '500 Hz 观测 → 50 Hz 推理',
            'command 1 / 2 可退出',
        ]),
    ]
    for title, x, w, fill, stroke, lines in cards:
        s.card(x, card_y, w, card_h, title, lines, fill, stroke,
               body_fs=14, title_gap=9, line_gap=1)

    mid_y = card_y + card_h / 2  # 428

    # main forward path -----------------------------------------------------
    s.arrow([(370, mid_y), (500, mid_y)], color=INK)
    s.text_box(435, 390, 'command 2', fs=15, color=INK)

    s.arrow([(800, mid_y), (930, mid_y)], color=INK)
    s.text(865, 378, 'dwell 1.8 s 后\n+ command 2', fs=14, color=INK)

    gate_label = '自动交接（dwell 后检查）\ngz ≤ −0.90 · mean|q−q0| ≤ 0.35 rad\n持续 0.3 s'
    s.arrow([(1230, mid_y), (1360, mid_y)], color='#2b8a3e', stroke_width=2.6)
    s.text(1295, 297, gate_label, fs=13, color='#2b8a3e')

    # ---- top lanes: fall detection + fall recovery + down->passive --------
    y_fall_detect = 205
    s.arrow([(1510, card_y), (1510, y_fall_detect), (220, y_fall_detect),
             (220, card_y)], color='#c92a2a', stroke_style='dashed',
            stroke_width=2.4)
    s.text_box(855, 162,
               '摔倒检测（仅 RL，command ≠ 1/2）：projected gz > −0.5 连续 0.4 s → PASSIVE 阻尼',
               fs=16, color='#c92a2a')

    y_recovery = 258
    s.arrow([(130, card_y), (130, y_recovery), (1005, y_recovery),
             (1005, card_y)], color='#c92a2a', stroke_style='dashed',
            stroke_width=2.4)
    s.text_box(590, 232,
               'fall_recovery_pending：PASSIVE 阻尼 0.6 s 后 → FIXEDSTAND（stand_up）',
               fs=15, color='#c92a2a')

    # fixeddown -> passive command1 (short arc above between those cards)
    s.arrow([(565, card_y), (565, 316), (330, 316), (330, card_y)],
            color=INK, stroke_width=1.9)
    s.text_box(448, 291, 'command 1 · dwell 后', fs=13, color=INK)

    # ---- bottom command lanes --------------------------------------------
    # RL -> PASSIVE (command 1)
    y1 = 612
    s.arrow([(1540, card_y + card_h), (1540, y1), (245, y1),
             (245, card_y + card_h)], color=INK, stroke_width=1.9)
    s.text_box(900, y1 - 22, 'command 1（手动；任意时刻）', fs=14, color=INK)

    # RL -> FIXEDDOWN (command 2)
    y2 = 704
    s.arrow([(1640, card_y + card_h), (1640, y2), (700, y2),
             (700, card_y + card_h)], color=INK, stroke_width=1.9)
    s.text_box(1170, y2 - 22, 'command 2', fs=14, color=INK)

    # FIXEDSTAND -> PASSIVE (command 1, dwell)
    y3 = 796
    s.arrow([(1000, card_y + card_h), (1000, y3), (345, y3),
             (345, card_y + card_h)], color=INK, stroke_width=1.9)
    s.text_box(670, y3 - 22, 'command 1 · dwell 1.8 s 后', fs=14, color=INK)

    # FIXEDSTAND -> FIXEDDOWN (command 2, dwell)
    y4 = 888
    s.arrow([(1085, card_y + card_h), (1085, y4), (780, y4),
             (780, card_y + card_h)], color=INK, stroke_width=1.9)
    s.text_box(935, y4 - 22, 'command 2 · dwell 1.8 s 后', fs=14, color=INK)

    # legend -----------------------------------------------------------------
    lg_x, lg_y, lg_w, lg_h = 1280, 22, 500, 152
    s.rect(lg_x, lg_y, lg_w, lg_h, '#f8f9fa', '#adb5bd', rounded=True,
           stroke_width=1.5)
    s.text(lg_x + 18, lg_y + 22, '图例', fs=16, color=INK, align='left')
    s.line([(lg_x + 20, lg_y + 54), (lg_x + 64, lg_y + 54)], color=INK)
    s.text(lg_x + 76, lg_y + 53, '实线：command 手动触发', fs=14, color=GRAY, align='left')
    s.line([(lg_x + 20, lg_y + 82), (lg_x + 64, lg_y + 82)], color='#2b8a3e',
           stroke_width=2.6)
    s.text(lg_x + 76, lg_y + 81, '绿色：stand_up 自动交接（姿态门限）', fs=14,
           color=GRAY, align='left')
    s.line([(lg_x + 20, lg_y + 110), (lg_x + 64, lg_y + 110)], color='#c92a2a',
           stroke_style='dashed', stroke_width=2.4)
    s.text(lg_x + 76, lg_y + 109, '红色虚线：摔倒检测 / 阻尼恢复', fs=14,
           color=GRAY, align='left')
    s.text(lg_x + 20, lg_y + 135,
           '未画自环：RL 下 command 0/3 → RL；PASSIVE 下 command 0/1/3 → PASSIVE。',
           fs=12, color=MUTED, align='left')

    # bottom reading notes ---------------------------------------------------
    s.note(70, 936, 1700, 142, '读图要点', [
        '• dwell：FIXEDDOWN / FIXEDSTAND 在进入后 1.8 s 内不响应 command 1/2/3；FIXEDSTAND 的自动交接也从 1.8 s 后才检查；RL 与 PASSIVE 没有 dwell。',
        '• 进入 PASSIVE 或 FIXEDDOWN 会把 command 清 0；进入 FIXEDSTAND（PolicyState）不会清 0 → 进入后要释放 command，否则 dwell 结束后 command 2 会把状态退回 FIXEDDOWN。',
        '• 摔倒恢复走红色虚线：RL→PASSIVE（pending）→0.6 s 阻尼→FIXEDSTAND；阻尼期间 command 1/2 会取消 pending（1 保持 PASSIVE，2 去 FIXEDDOWN）。其余未画转移见表。',
    ], fill='#f8f9fa', stroke='#868e96', title_fs=16, body_fs=13, pad=14)
    return s




def decision(s, cx, cy, w, h, text, fs=15, fill='#fff9db', stroke='#e67700'):
    s.diamond(cx, cy, w, h, fill, stroke)
    s.text(cx, cy, text, fs=fs, color='#7a4c00')
    return cx, cy, w, h


def small_box(s, x, y, w, h, text, fill='#f1f3f5', stroke='#868e96', fs=13.5,
              color='#343a40'):
    s.rect(x, y, w, h, fill, stroke, rounded=True, stroke_width=1.8)
    s.text(x + w / 2, y + h / 2, text, fs=fs, color=color)
    return x, y, w, h


def build_fall_recovery():
    s = Scene('fall', 1840, 1230)
    s.text(64, 48, '摔倒检测 → 阻尼 → stand_up 自动恢复', fs=32, align='left')
    s.text(64, 86, 'rl_quadruped_controller · 仅 RL 状态生效 · 默认 fall_recovery.enabled=true · 500 Hz tick',
           fs=15, color=MUTED, align='left')

    # zone panels
    s.rect(40, 126, 790, 1040, '#fbfbfb', '#ced4da', rounded=True, stroke_width=1.5)
    s.rect(860, 126, 940, 1040, '#fbfbfb', '#ced4da', rounded=True, stroke_width=1.5)
    s.text(64, 153, '① 检测（仅 RL 状态）', fs=19, color='#c92a2a', align='left')
    s.text(884, 153, '② 阻尼  →  ③ stand_up  →  ④ 自动回 RL', fs=19,
           color='#1971c2', align='left')

    # ---------------- left: detection -------------------------------------
    s.rect(95, 190, 300, 64, '#e7f5ff', '#1971c2', rounded=True)
    s.text(245, 222, '每个 500 Hz tick（RL 状态）', fs=15, color='#1971c2')
    s.arrow([(245, 254), (245, 283)], color='#495057', stroke_width=1.8)

    decision(s, 245, 335, 330, 105, 'command == 1 或 2 ?', fs=15)
    s.arrow([(410, 335), (480, 335)], color=GRAY, stroke_width=1.8)
    s.text_box(445, 314, '是', fs=13, color=GRAY)
    small_box(s, 480, 292, 330, 84,
              '不检测摔倒\n按 command 映射处理：\n1→PASSIVE · 2→FIXEDDOWN', fs=13)

    s.arrow([(245, 388), (245, 430)], color=GRAY, stroke_width=1.8)
    s.text_box(282, 406, '否', fs=13, color=GRAY)

    decision(s, 245, 490, 360, 120, 'projected gz > −0.5 ?\n(约倾斜 > 60°)', fs=14.5)
    s.arrow([(425, 490), (480, 490)], color=GRAY, stroke_width=1.8)
    s.text_box(450, 469, '否', fs=13, color=GRAY)
    small_box(s, 480, 454, 320, 72, 'fall_detect_ticks ← 0\n保持 RL（下一 tick）', fs=13.5)

    s.arrow([(245, 550), (245, 593)], color=GRAY, stroke_width=1.8)
    s.text_box(282, 572, '是', fs=13, color=GRAY)

    decision(s, 245, 650, 360, 115, '连续 ≥ 0.4 s ?\n(200 ticks)', fs=14.5)
    s.arrow([(425, 650), (480, 650)], color=GRAY, stroke_width=1.8)
    s.text_box(450, 629, '否', fs=13, color=GRAY)
    small_box(s, 480, 616, 320, 68,
              '计数 +1 · 保持 RL\n（短暂倾斜 / 跳跃不误触）', fs=13.5)

    s.arrow([(245, 708), (245, 758)], color='#c92a2a', stroke_width=2.2)
    s.text_box(282, 732, '是', fs=13, color='#c92a2a')

    s.rect(75, 758, 340, 112, '#ffe3e3', '#c92a2a', rounded=True,
           stroke_width=2.2)
    s.text(245, 783, 'WARN · Fall detected', fs=17, color='#c92a2a')
    s.text(245, 814, '切 PASSIVE 阻尼（kp=0 · kd=1）', fs=13.5, color='#7a1f1f')
    s.text(245, 841, 'pending=true · damping_ticks=0', fs=13, color='#7a1f1f')

    # long connector from trigger to PASSIVE (right panel)
    s.arrow([(415, 814), (835, 814), (835, 237), (930, 237)],
            color='#c92a2a', stroke_style='dashed', stroke_width=2.2)
    s.text_box(622, 788, '进入 PASSIVE（pending=true）', fs=14, color='#c92a2a')

    # left bottom note
    s.note(64, 906, 726, 224, '判定顺序（每个 tick）', [
        '1. 先执行当前 StateRL::run() 与 checkChange()：command 1/2 的普通切换优先',
        '2. 再检测 RL 摔倒：command ≠ 1/2 且 projected gz > −0.5，累计 hold 0.4 s',
        '3. 达到阈值：next_state ← PASSIVE；pending=true；damping_ticks=0',
        '4. 0.4 s 是连续计数：任意 tick 不满足就清零；倾斜短暂 (<0.4 s) 不触发',
        '5. 只在 RL 中检测；FIXEDSTAND / FIXEDDOWN 中不检测摔倒',
        '6. 手动 command 1 进入的 PASSIVE 不会置 pending，不会自动 stand_up',
    ], fill='#fff9db', stroke='#b08d00', title_fs=15, body_fs=13, pad=15)

    # ---------------- right: damping / stand_up / gate --------------------
    s.rect(930, 198, 330, 78, '#e7f5ff', '#1971c2', rounded=True)
    s.text(1095, 221, 'PASSIVE 阻尼', fs=18, color='#1971c2')
    s.text(1095, 251, 'kp=0 · kd=1 · 每 tick 累计', fs=12.5, color=GRAY)

    s.arrow([(1095, 276), (1095, 326)], color=GRAY, stroke_width=1.8)

    decision(s, 1095, 385, 360, 120, 'command == 1 或 2 ?', fs=15)
    s.arrow([(1275, 385), (1360, 385)], color=GRAY, stroke_width=1.8)
    s.text_box(1315, 364, '是', fs=13, color=GRAY)
    small_box(s, 1360, 345, 390, 80,
              '取消 pending（不自动恢复）\n1 → 保持 PASSIVE   2 → FIXEDDOWN', fs=13.5)

    s.arrow([(1095, 446), (1095, 493)], color=GRAY, stroke_width=1.8)
    s.text_box(1132, 468, '否', fs=13, color=GRAY)

    decision(s, 1095, 556, 380, 125, 'damping_ticks ≥ 0.6 s ?\n(300 ticks)', fs=14.5)
    s.arrow([(1285, 556), (1360, 556)], color=GRAY, stroke_width=1.8)
    s.text_box(1320, 535, '否', fs=13, color=GRAY)
    small_box(s, 1360, 520, 330, 74,
              '继续 PASSIVE 阻尼\n（下一 tick 再判）', fs=13.5)

    s.arrow([(1095, 619), (1095, 673)], color=GRAY, stroke_width=1.8)
    s.text_box(1132, 645, '是', fs=13, color=GRAY)

    s.rect(910, 673, 370, 96, '#e5dbff', '#6741d9', rounded=True)
    s.text(1095, 699, 'FIXEDSTAND · stand_up ONNX', fs=16.5, color='#6741d9')
    s.text(1095, 733, '开始翻身站立（dwell 1.8 s）', fs=12.5, color=GRAY)

    s.arrow([(1095, 769), (1095, 785)], color=GRAY, stroke_width=1.8)
    s.text_box(1190, 777, 'stand_up 运行', fs=12.5, color=GRAY)

    decision(s, 1095, 866, 450, 160,
             '自动交接门限满足并保持 0.3 s ?\ndwell ≥ 1.8 s\ngz ≤ −0.90\nmean|q−q0| ≤ 0.35 rad',
             fs=13)

    s.arrow([(1320, 866), (1440, 866)], color='#2b8a3e', stroke_width=2.4)
    s.text_box(1380, 845, '是', fs=13, color='#2b8a3e')
    s.rect(1440, 824, 310, 84, '#d3f9d8', '#2b8a3e', rounded=True)
    s.text(1595, 851, '切 RL · himloco', fs=17, color='#2b8a3e')
    s.text(1595, 881, '恢复完成 → 正常行走', fs=12.5, color=GRAY)

    s.arrow([(1095, 946), (1095, 981)], color=GRAY, stroke_width=1.8)
    s.text_box(1132, 962, '否', fs=13, color=GRAY)
    small_box(s, 925, 981, 340, 74,
              '留在 FIXEDSTAND\nstand_up 继续尝试', fill='#f1f3f5', fs=13.5)

    # right bottom note
    s.note(1390, 950, 380, 190, '关于自动交接', [
        'upright_ticks 从进入 FIXEDSTAND 即开始累计；',
        'checkChange 到 dwell 1.8 s 后才接纳自动切换。',
        '所以已直立时最快 1.8 s 后切 RL（实测 1.80 s）；',
        '若门限不满足，留在 FIXEDSTAND 继续用 stand_up。',
        'command 3 可在 dwell 后直接切 RL（手动优先）。',
    ], fill='#f3f0ff', stroke='#6741d9', title_fs=14, body_fs=12.5, pad=14)
    return s




def build_macro():
    s = Scene('macro', 1840, 700)
    s.text(64, 46, 'rqt「一键翻身站立」宏（无手柄，状态驱动）', fs=32, align='left')
    s.text(64, 84,
           'rqt_rl_fsm_control · 点击后在 20 Hz QTimer 里读取 /rl_quadruped_controller/fsm_state 推进 · 按钮只发 /control_input',
           fs=14.5, color=MUTED, align='left')

    cards = [
        ('① 起点 · 读 fsm_state', [
            '点击「一键翻身站立」',
            '',
            'RL → 发 command=1，等 PASSIVE',
            'PASSIVE → 进入 ②',
            'FIXEDDOWN → 跳到 ③',
            'FIXEDSTAND → 已在站姿',
        ], '#f8f9fa', '#868e96'),
        ('② PASSIVE → FIXEDDOWN', [
            '发 command=2（20 Hz 保持）',
            '等 fsm_state = fixed down',
            '然后进入 ③',
            '',
            '',
        ], '#e7f5ff', '#1971c2'),
        ('③ FIXEDDOWN 保持 2.0 s', [
            '进入 fixed down 后发 command=0',
            '等待 2.0 s',
            '（> 1.8 s dwell，期间不响应）',
            '然后进入 ④',
            '',
        ], '#fff3bf', '#e67700'),
        ('④ 起立 · FIXEDSTAND', [
            '发 command=2',
            '等 fsm_state = fixed stand',
            '收到后立刻发 command=0',
            '（否则 dwell 后 cmd 2',
            '会退回 FIXEDDOWN）',
        ], '#e5dbff', '#6741d9'),
        ('⑤ 自动交接 → RL', [
            'stand_up 门限满足（dwell 后）',
            '→ 自动切 RL (himloco)',
            '宏完成；状态条显示 RL',
            '（无需再发 command）',
            '',
        ], '#d3f9d8', '#2b8a3e'),
    ]
    x0, gap, w, y, h = 50, 35, 320, 190, 290
    for i, (title, lines, fill, stroke) in enumerate(cards):
        x = x0 + i * (w + gap)
        s.card(x, y, w, h, title, lines, fill, stroke, title_fs=20,
               body_fs=14, title_gap=12, line_gap=4)
        if i > 0:
            s.arrow([(x - gap, y + h / 2), (x, y + h / 2)], color=INK,
                    stroke_width=2.2)
    # small labels between cards to say what triggers the move
    xs = [x0 + i * (w + gap) for i in range(5)]
    labels = ['', '等 fixed down', '保持 2.0 s', '等 fixed stand', '自动门限']
    for i in range(1, 5):
        s.text_box(xs[i] - gap / 2, y + h / 2 - 27, labels[i], fs=12.5,
                   color=GRAY)

    s.note(50, 520, 1740, 142, '宏协议 / 读图要点', [
        '• 按钮只发布 /control_input；宏在 20 Hz QTimer 中读取 /rl_quadruped_controller/fsm_state（状态切换发布 + 5 Hz 刷新，transient_local QoS）再决定下一步，不读仿真内部状态。',
        '• 进入 PASSIVE / FIXEDDOWN 时 controller 会清 command=0；进入 FIXEDSTAND 不自动清 0 → ④ 收到 fixed stand 后立刻发 command=0（否则 dwell 1.8 s 后 command=2 会退回 FIXEDDOWN）。',
        '• 超时（约 3–6 s）或点「停止 / 取消宏」→ 发 command=0、零速度并退出宏；若宏执行中被 fall recovery 抢状态，只按当前状态有限重试或超时取消发 0（并发场景未验证），重新点击即可。',
        '• 其它按钮：阻尼 PASSIVE(1)、趴下 FIXEDDOWN(2)、进入 RL(3)、RL 速度 ly/lx/rx 的发送与停止；v0.0.5 只逐项实机点测了本图的一键站立宏。',
    ], fill='#f8f9fa', stroke='#868e96', title_fs=15, body_fs=13, pad=14)
    return s



if __name__ == '__main__':
    build_overview().dump('go2_rl_fsm_overview.excalidraw')
    build_fall_recovery().dump('go2_rl_fall_recovery.excalidraw')
    build_macro().dump('go2_rl_stand_macro.excalidraw')
