"""Generate the editable wheel-arm diagram using the repository's Excalidraw helpers."""

import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / 'state_machine/diagrams'))
import build_diagrams as drawing  # noqa: E402

TEAL, BLUE, RED = '#087f74', '#185b92', '#a63832'
INK, MUTE, AMBER = '#163348', '#425c69', '#9e570c'


def build():
    drawing.OUT = HERE
    page = drawing.Scene('wheel-arm', 1480, 858)
    page.text(30, 38, 'AS2-W    轮臂协同开门', 36, INK, 'left')
    page.text(1444, 42, '独立控制器    /wheel_arm', 22, TEAL, 'right')
    page.line([(30, 82), (1442, 82)], '#8ca5af', stroke_width=1.2)

    def box(x, y, width, height, title, lines, color=TEAL, fill='#e6fcf5'):
        page.card(x, y, width, height, title, lines, fill, color, title_fs=24, body_fs=18,
                  title_color=color, body_color=INK, title_gap=14, line_gap=5)

    def arrow(x, end, y, color=TEAL):
        page.arrow([(x, y), (end, y)], color=color, stroke_width=2.6)

    box(32, 120, 322, 158, '手动点动', ['cmd_vel   前进与转向', 'arm_jog   按关节名给速度',
                               '分别超时 250 ms 归零'], BLUE, '#e7f5ff')
    box(433, 120, 380, 158, '自动开门   OpenDoor',
        ['动作执行期间独占控制权', 'OCS2 每 20 ms 求解一次', '规划底盘速度和六轴臂关节速度'])
    box(923, 120, 517, 158, 'MuJoCo   ·   ros2_control',
        ['四轮速度与六个臂位置目标，每 2 ms 更新', '十二个腿关节由仿真器保持支撑姿态',
         '测量底盘位姿、关节角度、门角、把手和接触力'], BLUE, '#e7f5ff')
    arrow(819, 916, 177)
    page.arrow([(917, 234), (819, 234)], color=BLUE)
    page.text(868, 149, '指令', 16, TEAL)
    page.text(868, 256, '反馈', 16, BLUE)
    page.arrow([(197, 284), (197, 320), (1178, 320), (1178, 284)], color=BLUE)
    page.text_box(675, 320, '手动模式经限幅后直接控制轮臂', fs=18, color=BLUE)
    page.text(32, 380, '开门动作按实测状态推进', 25, INK, 'left')
    page.text(1440, 382, '前提    门已关闭，底盘在接近范围内且已停稳', 18, MUTE, 'right')
    cards = [
        ('驶近', ['底盘前进至少 0.5 m', '四轮都确认转动', '工具到达把手上方']),
        ('下压', ['工具接触把手', '压过 18° 后继续下压', '确认接触再开始推门']),
        ('推进', ['沿铰链圆弧跟随', '门开过 45° 仍有接触', '达到 64° 开始脱离']),
        ('脱离', ['沿门法向退让', '抬高工具', '轮速指令归零']),
        ('停稳', ['门角至少 60°', '把手复位且工具脱离', '车速低于 0.03 m/s']),
    ]
    for i, (title, lines) in enumerate(cards):
        x = 32 + i * 292
        box(x, 432, 240, 162, title, lines)
        if i < len(cards) - 1:
            arrow(x + 245, x + 285, 511)
    page.arrow([(1320, 602), (1320, 668)], color=TEAL)
    page.text_box(1220, 633, '连续满足 1 秒', fs=18, color=TEAL)
    box(1070, 678, 370, 125, '成功', ['门保持打开，工具离开把手', '动作结果包含最终门角'])
    box(32, 678, 355, 125, '取消', ['执行中可随时取消', '轮速归零，机械臂就地保持'], AMBER, '#fff4de')
    box(435, 678, 586, 125, '中止', ['碰撞、过载、门卡住、超时或测量异常', '停车并返回原因，禁止误报成功'], RED, '#fff0ee')
    page.text(34, 634, '任何阶段均可中止或取消', 20, MUTE, 'left')
    page.text(33, 847, 'Webots 复核复用同一个开门任务和优化器，直接通过电机和传感器接口运行。', 17, MUTE, 'left')
    page.dump('open_door.excalidraw')


if __name__ == '__main__':
    build()
