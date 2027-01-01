"""AS2-W 轮臂开门。所有模式均为本机仿真。"""

import argparse
import signal
from datetime import datetime
from pathlib import Path

from validate import BUILD, Case, run, suite


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group()
    for name, help_text in (
        ('demo', '无窗口仿真一趟，输出完整物理轨迹和验收结果（默认）'),
        ('video', '运行一趟，生成双视角仪表视频和全程机械臂特写两份 MP4'),
        ('compare-video', '在同一扇门上分别直接推和下压再推，生成对照录像'),
        ('gui', '启动 ROS 2 仿真和轮臂操作界面'),
        ('ros', '只启动 ROS 2 仿真，等待指令'),
        ('ros-smoke', '验证 ROS 2 手动联动、超时、取消及自动开门'),
        ('suite', '运行 MuJoCo 对照、保留场景、故障及取消实验'),
        ('webots', '用 Webots R2025a 的 ODE 复核同一套实验'),
    ):
        modes.add_argument('--' + name, dest='mode', action='store_const', const=name, help=help_text)
    parser.set_defaults(mode='demo')
    parser.add_argument('--out', type=Path, help='本次输出目录，必须尚未存在')
    parser.add_argument('--seed', type=int, help='仅用于 --suite 或 --webots 的 24 组保留场景，默认 271828')
    args = parser.parse_args()
    if args.seed is not None and (args.mode not in ('suite', 'webots') or args.seed < 0):
        parser.error('--seed 须为非负整数，只能用于 --suite 或 --webots')
    stamp = datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    out = (args.out or BUILD / 'runs' / (stamp + '-' + args.mode)).resolve()
    if out.exists():
        parser.error(f'输出目录已存在，保留原记录 {out}')
    print(out, flush=True)
    if args.mode == 'webots':
        from webots_trial import check_installation
        check_installation()
    if args.mode in ('suite', 'webots'):
        return suite(out, webots=args.mode == 'webots', seed=271828 if args.seed is None else args.seed)
    if args.mode in ('gui', 'ros', 'ros-smoke'):
        # Run the simulation context manager's teardown on terminal shutdown.
        signal.signal(signal.SIGTERM, signal.default_int_handler)
    if args.mode == 'ros-smoke':
        from ros_probe import smoke
        return smoke(out)
    if args.mode == 'gui':
        from panel import launch
        return launch(out)
    if args.mode == 'ros':
        from ros_client import simulation
        with simulation(out) as node:
            print("ros2 action send_goal /wheel_arm/open_door ocs2_wheel_arm_controller/action/OpenDoor '{}' --feedback",
                  flush=True)
            node.wait(lambda: False, float('inf'), 'Ctrl+C')
    if args.mode == 'compare-video':
        from film import comparison
        for experiment in ('push_only', 'open'):
            if not run(out / experiment, Case(), experiment)['passed']:
                return False
        comparison(out)
        return True
    metrics = run(out, Case(), 'open')
    if not metrics['passed']:
        return False
    print(f"底盘前移 {metrics['travel_m']:.3f} m，把手最大下压 {metrics['max_lever_deg']:.2f}°，"
          f"求解 {metrics['plans']} 次，停车后门角 {metrics['final_deg']:.2f}°")
    if args.mode == 'video':
        from film import film
        film(out)
    return True


if __name__ == '__main__':
    try:
        raise SystemExit(0 if main() else 1)
    except KeyboardInterrupt:
        raise SystemExit(130)
