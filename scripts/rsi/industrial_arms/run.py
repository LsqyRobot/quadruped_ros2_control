"""Command entry point. --help intentionally works without ROS, SciPy or a build."""

import argparse
import sys


def parse():
    parser = argparse.ArgumentParser(description='独立 OCS2 工业臂仿真，基座固定，不连接真实硬件。')
    parser.add_argument('--robot', choices=('ur5', 'irb120', 'both'), default='ur5', help='默认 ur5，窗口也可随时切换')
    task = parser.add_mutually_exclusive_group()
    task.add_argument('--gui', action='store_true', help='打开交互面板（默认）')
    task.add_argument('--models', action='store_true', help='仅下载、核验并打包模型')
    task.add_argument('--demo', action='store_true', help='运行画圆或空间 8 字跟踪')
    task.add_argument('--move', nargs=6, type=float, metavar=('X', 'Y', 'Z', 'RX', 'RY', 'RZ'),
                      help='基座坐标系下的工具增量，前三个为毫米，后三个为度')
    task.add_argument('--joints', nargs=6, type=float, metavar=('J1', 'J2', 'J3', 'J4', 'J5', 'J6'),
                      help='六个绝对关节角，单位为度')
    task.add_argument('--suite', action='store_true', help='五组交替对照和独立扰动试验')
    task.add_argument('--ros', action='store_true', help='仅本机的 ROS 2 仿真节点，默认域 72')
    task.add_argument('--webots', action='store_true', help='使用 Webots R2025a 复核轨迹')
    parser.add_argument('--shape', choices=('eight', 'circle'), default='eight')
    parser.add_argument('--scale', type=float, default=1., help='曲线幅度系数')
    parser.add_argument('--duration', type=float, default=12., help='曲线时长，单位为仿真秒')
    parser.add_argument('--video', action='store_true', help='将实测轨迹编码到 videos 目录，默认空间 8 字')
    args = parser.parse_args()
    if args.video and (args.gui or args.suite or args.ros or args.webots or args.models):
        parser.error('--video 可与 --demo、--move 或 --joints 配合使用')
    if args.robot == 'both' and (args.gui or args.ros or args.joints is not None):
        parser.error('窗口、ROS 节点和绝对关节指令需要指定单个机型')
    if args.robot == 'both' and not (args.suite or args.video or args.models or args.webots or args.move):
        args.demo = True
    return args


def main(args):
    if args.models:
        import os
        from scene import LAB, build
        build(LAB, os.getenv('ARM_LAB_OFFLINE') == '1')
        return 0
    import numpy as np
    from motion import Arm, HOME, LAB, curve, joint_plan, relative_plan
    from trials import new_run, run, suite
    robots = list(HOME) if args.robot == 'both' else [args.robot]
    if args.ros:
        from ros_bridge import serve
        return serve(args.robot)
    if args.webots:
        from webots_trial import execute
        folder = new_run('webots')
        for robot in robots:
            execute(robot, folder / robot)
        return 0
    if args.suite:
        folder = new_run('suite')
        for robot in robots:
            suite(robot, folder)
        return 0
    if not (args.demo or args.move or args.joints or args.video):
        from gui import launch
        return launch(args.robot)
    root = new_run('move' if args.move or args.joints else args.shape)
    runs = {}
    for robot in robots:
        arm = Arm(robot)
        if args.move is not None:
            plan = relative_plan(arm.state, args.move)
        elif args.joints is not None:
            plan = joint_plan(arm.state, np.deg2rad(args.joints))
        else:
            plan = curve(arm.state, robot, args.shape, args.scale, args.duration)
        runs[robot] = root / robot
        metrics = run(arm, plan, runs[robot])
        print('实测 tool0 (mm)', np.round(1000*arm.state.tcp.p, 3),
              '关节 (°)', np.round(np.rad2deg(arm.state.q), 3))
        if not metrics['pass']:
            return 1
    if args.video:
        from video import Movie
        print(Movie(runs).encode(LAB / 'videos' / (root.name + '-' + args.robot)))
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main(parse()))
    except (RuntimeError, OSError, ValueError) as exc:
        sys.exit(str(exc))
