"""可选对照。读取早先网站的 C++ 可执行文件及样例，不需要浏览器或 Docker。"""

import argparse
import json
import subprocess
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from kinematic_calibration.fit import run_fit
from kinematic_calibration.io import load_model, write_json


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cli', type=Path)
    parser.add_argument('examples', type=Path)
    parser.add_argument('out', type=Path)
    args = parser.parse_args()
    root = args.examples.resolve()
    args.out.mkdir(parents=True)
    rng = np.random.default_rng(1701)
    result = {}
    for kind, name in [('dh', 'six_axis_standard_dh.csv'), ('mdh', 'six_axis_craig_mdh.csv'), ('urdf', 'abb_irb120_3_58.urdf')]:
        spec = {'type': kind, 'file': name}
        base = [str(args.cli.resolve()), '--json', '--model-type', kind, '--model', str(root / name)]
        if kind == 'urdf':
            spec.update(base='base_link', tip='tool0')
            base.extend(['--tip-link', 'tool0'])
        model = load_model(spec, root)
        values = {'joint_2.zero': -.002, 'joint_3.origin_length' if kind == 'urdf' else 'joint_3.a': .0025,
                  'tool.x': .004, 'tool.z': .035, 'tool.pitch': -.03, 'tool.roll': .008}
        maxima = np.zeros(2)
        for i in range(24):
            q = [rng.uniform(j.lower * .8, j.upper * .8) for j in model.joints]
            params = values if i % 2 else {}
            argv = base + ['--fk', '--q', ','.join(map(str, q))]
            for key, value in params.items():
                argv.extend(['--correction', f'{key}={value}'])
            answer = json.loads(subprocess.check_output(argv))['pose']
            t = model.compile(params).fk(q)
            r = Rotation.from_quat(answer['quaternionXyzw']).as_matrix()
            maxima = np.maximum(maxima, [np.linalg.norm(t[:3, 3] - answer['positionM']),
                                        Rotation.from_matrix(t[:3, :3] @ r.T).magnitude()])
        result[kind] = {'fk_max_m_rad': maxima.tolist()}
        if max(maxima) > 1.e-9:
            raise RuntimeError(f'{kind} 与原网站 FK 不一致 {maxima}')
        if kind != 'dh':
            continue
        data = 'six_axis_measurements.csv'
        old = json.loads(subprocess.check_output(base + ['--data', str(root / data), '--targets', 'zero,length,tool-translation']))
        write_json(args.out / 'website.json', old)
        config = {'model': spec, 'measurements': data, 'parameters': ['zero', 'length', 'tool-translation'],
                  'freeze': ['joint_6.d'], 'options': {'sigma_position': .0001, 'sigma_rotation': .0005, 'huber': 30.}}
        fit = run_fit(config, root, args.out / 'current')
        a = old['metrics']['calibrated']['validation']
        b = fit['after']['validation']
        delta = max(abs(fit['corrections'][p['name']] - p['delta']) for p in old['parameters'])
        result[kind].update(website_m_rad=[a['positionRmseM'], a['orientationRmseRad']],
                            current_m_rad=[b['position_m']['rmse'], b['rotation_rad']['rmse']], max_parameter_delta_si=delta)
        if delta > 1.e-5 or b['position_m']['rmse'] > 5.e-5 or b['rotation_rad']['rmse'] > 1.e-4:
            raise RuntimeError('原网站六轴样例无法复现')
    write_json(args.out / 'interop.json', result)
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
