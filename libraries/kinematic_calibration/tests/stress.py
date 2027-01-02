"""求解器数值压力测试。这里有意共用正解，独立的几何验收见 experiments/industrial.py。"""

import argparse
from collections import Counter
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from kinematic_calibration import Sample, identify
from kinematic_calibration.io import load_model, measurements, options, read_json, select


def sweep(kind, seed, trials):
    root = Path(__file__).resolve().parents[1] / 'examples'
    spec = read_json(root / f'fit_{kind}.json')
    model = load_model(spec['model'], root)
    train = [s.sample for s in measurements(root / spec['measurements'], model, spec) if s.split == 'train']
    opt = options(spec['options'])
    rng = np.random.default_rng(seed)
    status = Counter()
    worst = np.zeros(2)
    bad = []
    for i in range(trials):
        names = select(model, ['length', 'zero', 'tool-translation', 'tool-rotvec' if i % 2 == 0 else 'tool-rotation'])
        truth = {}
        for name in names:
            limit = .12 if model.parameter(name).group in ('tool-rotation', 'tool-rotvec') else .01
            truth[name] = rng.uniform(-limit, limit)
        exact = model.compile(truth)
        observations = []
        for row in train:
            t = exact.fk(row.q, row.frame)
            outlier = rng.uniform() < .05
            p = t[:3, 3] + rng.normal(0., .003 if outlier else opt.sigma_position, 3)
            r = Rotation.from_rotvec(rng.normal(0., .008 if outlier else opt.sigma_rotation, 3)).as_matrix() @ t[:3, :3]
            observations.append(Sample(row.q, p, r, row.frame))
        fit = identify(model, observations, names, opt)
        status[fit.status] += 1
        if not fit.accepted:
            bad.append((i, fit.status, fit.step_infinity, fit.predicted_decrease, fit.final_cost))
            continue
        values = fit.corrections
        error = [max(abs(values[n] - truth[n]) for n in names if model.parameter(n).unit == unit) for unit in ('m', 'rad')]
        worst = np.maximum(worst, error)
        if error[0] > .0003 or error[1] > .0005:
            bad.append((i, 'large_error', error))
    print(kind, dict(status), 'max m/rad', worst, 'failures', bad)
    return not bad


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--trials', type=int, default=60)
    parser.add_argument('--seed', type=int, default=11031)
    args = parser.parse_args()
    if args.trials < 1:
        parser.error('trials must be positive')
    passed = [sweep(kind, args.seed, args.trials) for kind in ('urdf', 'dh', 'mdh')]
    raise SystemExit(0 if all(passed) else 1)
