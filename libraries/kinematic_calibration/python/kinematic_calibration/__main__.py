"""python -m kinematic_calibration。可通过目录外的薄脚本完成本地构建。"""

import argparse
import json
import sys
from pathlib import Path

from .design import run_design
from .fit import inspect_model, run_fit, run_pivot
from .io import read_json


def main():
    parser = argparse.ArgumentParser(description='固定基座串联机械臂运动学标定')
    sub = parser.add_subparsers(dest='command', required=True)
    for name, help_text in [('inspect', '检查模型、空间旋量和可选参数'), ('fit', '辨识并导出校正模型'),
                            ('pivot', '多姿态触点法求 TCP'), ('design', '按可观测性选取测量构型')]:
        item = sub.add_parser(name, help=help_text)
        item.add_argument('config', type=Path, help='JSON 配置，文件路径相对于配置目录')
        if name == 'design':
            item.add_argument('--count', type=int, required=True)
        if name != 'inspect':
            item.add_argument('--out', type=Path, required=True, help='新建结果目录，禁止覆盖已有数据')
    args = parser.parse_args()
    if args.command == 'inspect':
        print(json.dumps(inspect_model(args.config), ensure_ascii=False, indent=2))
        return 0
    root = args.config.parent
    config = read_json(args.config)
    if args.command == 'design':
        report = run_design(config, root, args.count, args.out)
        print(json.dumps(report, ensure_ascii=False, indent=2))
        if not report['accepted']:
            print('所选数据欠秩或病态，请增加构型、测量类型或减少参数。', file=sys.stderr)
            return 2
    elif args.command == 'pivot':
        result = run_pivot(config, root, args.out)
        print('TCP 平移 (m)', result['translation_m'], '触点 RMS (mm)', round(1000 * result['rms_m'], 6))
        print(args.out / 'pivot.json')
    else:
        result = run_fit(config, root, args.out)
        d = result['diagnostics']
        print(f"{result['status']}   rank={d['rank']}/{d['columns']}   {(args.out / 'index.html').resolve()}")
        if not result['accepted']:
            print(result['reason'], file=sys.stderr)
            return 2
        for key, unit in [('position_m', 'mm'), ('rotation_rad', 'mrad')]:
            a, b = [result[tag]['validation'][key] for tag in ('before', 'after')]
            if b:
                print(f"留出 RMSE ({unit})  {a['rmse']*1000:.5f} → {b['rmse']*1000:.5f}   P95 {b['p95']*1000:.5f}")
                if b['rmse'] >= a['rmse']:
                    print(f'注意 {key} 留出误差未改善，请复核后再使用模型。', file=sys.stderr)
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (ValueError, KeyError, OSError, TypeError, RuntimeError) as exc:
        print(f'标定失败，{exc}', file=sys.stderr)
        sys.exit(2)
