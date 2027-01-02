"""UR5 / IRB 120 独立验收。在 URDF 副本加误差，用 MuJoCo 读数，KDL 复核。"""

import argparse
import csv
import hashlib
import os
from pathlib import Path
from time import perf_counter
from xml.etree import ElementTree as ET

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

import industrial_arm_native as native
from assets import LAB
from motion import HOME, Plan, blend, packed
from scene import generate
from overview import write_overview

from kinematic_calibration import Frame
from kinematic_calibration.fit import errors, metrics, run_fit
from kinematic_calibration.io import (load_model, measurements, read_json, transform, write_json)

EXAMPLES = Path(__file__).resolve().parents[1] / 'examples'
TOOL = {'xyz': [.015, -.023, .11], 'rpy': [-.06, .15, -.21]}
TOOL_NAMES = ('tool.x', 'tool.y', 'tool.z', 'tool.roll', 'tool.pitch', 'tool.yaw')
SIGMA = (5e-5, 1.2e-4)
CONVENTIONS = ('urdf', 'dh', 'mdh')
# (URDF 关节号, 父坐标系中的尺寸, 标准 DH 行号, 字段)。Craig 的 a 移入下一行。
DIMENSIONS = {
    'ur5': [(1, 'origin_length', 1, 'd'), (3, 'origin_x', 2, 'a'), (4, 'origin_x', 3, 'a'),
            (4, 'origin_z', 4, 'd'), (5, 'origin_length', 5, 'd'), (6, 'origin_length', 6, 'd')],
    'irb120': [(2, 'origin_length', 1, 'd'), (3, 'origin_length', 2, 'a'), (4, 'origin_length', 3, 'a'),
               (5, 'origin_length', 4, 'd'), (6, 'origin_length', 6, 'd')],
}


def check(condition, message):
    if not condition:
        raise RuntimeError(message)


def matrix(pose):
    t = np.eye(4)
    t[:3, :3] = pose.r
    t[:3, 3] = pose.p
    return t


def difference(a, b):
    return np.r_[a[:3, 3] - b[:3, 3], Rotation.from_matrix(a[:3, :3] @ b[:3, :3].T).as_rotvec()]


def distance(a, b):
    return np.linalg.norm(difference(a, b).reshape(2, 3), axis=1)


def fmt(v):
    return ' '.join(format(x, '.17g') for x in v)


def truth_parameters(robot, names, mode, rng):
    # 真值与测量使用独立随机流。物理尺寸相同，三个后端的参数名称不同。
    zeros = np.array([.0035, -.0022, .004, -.0033, .0027, -.0045])
    lengths = np.array([.0018, -.0013, .0024, -.0019, .0011, -.0016])
    tool = np.array([.0025, -.0018, .0032, .006, -.004, .005])
    for array in (zeros, lengths, tool):
        array *= rng.uniform(.7, 1.3, 6) * rng.choice([-1, 1], 6)
    values = {kind: {} for kind in CONVENTIONS}
    for kind, v in values.items():
        if mode in ('zero', 'joint'):
            v.update(zip([n + '.zero' for n in names], zeros))
        if mode in ('length', 'joint'):
            for k, (u, component, row, field) in enumerate(DIMENSIONS[robot]):
                if kind == 'urdf':
                    key = names[u - 1] + '.' + component
                else:
                    index = row - 1 + int(kind == 'mdh' and field == 'a')
                    key = names[index] + '.' + field
                v[key] = lengths[k]
        if mode in ('tool', 'joint'):
            v.update(zip(TOOL_NAMES, tool))
    return values


def make_plant(robot, source, directory, truth):
    # 与待测库隔离，直接在每个运动关节局部变换上叠加机械误差。
    xml = ET.parse(source)
    for node in xml.getroot().findall('joint'):
        if node.get('type') != 'revolute':
            continue
        key = node.get('name') + '.'
        origin = node.find('origin')
        xyz = np.fromstring(origin.get('xyz'), sep=' ')
        if key + 'origin_length' in truth:
            xyz *= 1. + truth[key + 'origin_length'] / np.linalg.norm(xyz)
        xyz += [truth.get(key + 'origin_' + axis, 0.) for axis in 'xyz']
        axis = np.fromstring(node.find('axis').get('xyz'), sep=' ')
        r = Rotation.from_euler('xyz', np.fromstring(origin.get('rpy'), sep=' '))
        r = r * Rotation.from_rotvec(truth.get(key + 'zero', 0.) * axis / np.linalg.norm(axis))
        origin.set('xyz', fmt(xyz))
        origin.set('rpy', fmt(r.as_euler('xyz')))
    for mesh in xml.iter('mesh'):
        mesh.set('filename', os.path.relpath(source.parent / mesh.get('filename'), directory))
    directory.mkdir()
    xml.write(directory / (robot + '.urdf'), encoding='utf-8', xml_declaration=True)
    generate(directory, robot, False)
    kdl = native.Model(str(directory / (robot + '.urdf')))
    plant = native.Plant(str(directory / 'scene.xml'), kdl, np.deg2rad(HOME[robot]))
    delta = np.array([truth.get(name, 0.) for name in TOOL_NAMES])
    tool = np.eye(4)
    tool[:3, :3] = Rotation.from_euler('xyz', TOOL['rpy'] + delta[3:]).as_matrix()
    tool[:3, 3] = TOOL['xyz'] + delta[:3]
    return kdl, plant, tool


def acquire(robot, kdl, plant, true_tool, rng, noisy):
    home = np.deg2rad(HOME[robot])
    worst = np.zeros(2)
    rejected = 0
    samples, holdout = [], []
    # 拒绝接触构型发生在采样阶段。保留已采集的全部测量，包括粗差。
    for split, count, scale in [('train', 120, 1.), ('validation', 40, 1.), ('holdout', 48, 1.45)]:
        widths = np.array([2.4, .95, 1.05, 1.75, 1.2, 2.6]) * scale
        low = np.maximum(kdl.lower + .05, home - widths)
        high = np.minimum(kdl.upper - .05, home + widths)
        for i in range(count):
            for _ in range(200):
                q = rng.uniform(low, high)
                state = plant.probe(q)
                if not state.contacts:
                    break
                rejected += 1
            else:
                raise RuntimeError('未获得无接触构型')
            flange = matrix(state.tcp)
            worst = np.maximum(worst, distance(matrix(kdl.fk(q)), flange))
            frame = 'flange' if split == 'train' and i % 3 == 0 else 'tcp'
            tcp = flange @ true_tool if frame == 'tcp' else flange
            if split == 'holdout':
                holdout.append((q, tcp))
                continue
            observed = tcp.copy()
            outlier = noisy and split == 'train' and i % 20 == 7
            if noisy:
                sp, sr = (.003, .007) if outlier else SIGMA
                observed[:3, 3] += rng.normal(0., sp, 3)
                observed[:3, :3] = Rotation.from_rotvec(rng.normal(0., sr, 3)).as_matrix() @ tcp[:3, :3]
            samples.append((f'{split}_{i}', split, frame, q, observed, tcp, outlier))
    check(max(worst) < 1e-6, f'KDL/MuJoCo 不一致 {worst}')
    return samples, holdout, {'kdl_mujoco_max': worst.tolist(), 'rejected_contacts': rejected}


def write_samples(path, names, samples, clean=False):
    with path.open('w', encoding='utf-8', newline='') as stream:
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow(['sample_id', 'split', 'frame', *['q_' + name for name in names], 'px', 'py', 'pz', 'qx', 'qy', 'qz', 'qw'])
        for key, split, frame, q, observed, truth, _ in samples:
            t = truth if clean else observed
            writer.writerow([key, split, frame, *q, *t[:3, 3], *Rotation.from_matrix(t[:3, :3]).as_quat()])


def make_spec(robot, source, root, kind):
    if kind == 'urdf':
        return {'type': kind, 'base': 'base_link', 'tip': 'tool0', 'file': os.path.relpath(source, root), 'tool': TOOL}
    return {'type': kind, 'file': os.path.relpath(EXAMPLES / f'{robot}_{kind}.csv', root), 'tool': TOOL}


def crosscheck(k, poses, true_tool):
    return np.max([distance(k.fk(q, Frame.FLANGE), t @ np.linalg.inv(true_tool)) for q, t in poses], axis=0)


def replay_ik(robot, nominal, corrected, kdl, plant, true_tool, rng):
    # 控制模型只得到相同目标和初始角，最终得分取自独立仿真。
    seed = np.deg2rad(HOME[robot])
    rows = []
    for _ in range(6):
        qref = seed + rng.uniform(-.14, .14, 6)
        reference = plant.probe(qref)
        check(not reference.contacts, 'IK 参考构型接触')
        target = matrix(reference.tcp) @ true_tool
        row = []
        for k in (nominal, corrected):
            solve = least_squares(lambda q: difference(k.fk(q), target), seed,
                                  bounds=(kdl.lower, kdl.upper), gtol=1e-12, max_nfev=120)
            check(solve.success and np.linalg.norm(solve.fun) < 1e-6, 'IK 没有收敛')
            final = plant.probe(solve.x)
            check(not final.contacts, 'IK 结果存在接触')
            row.append(distance(matrix(final.tcp) @ true_tool, target).tolist())
        rows.append(row)
    return np.array(rows)


def rms(rows):
    return np.sqrt(np.mean(np.asarray(rows) ** 2, axis=0))


def run_case(robot, folder, seed, mode='joint', noisy=True, dynamic=False, raw_command=False):
    folder.mkdir(parents=True)
    source = LAB / 'models' / robot / (robot + '.urdf')
    catalog = native.Model(str(source))
    streams = np.random.SeedSequence(seed).spawn(3)
    truth = truth_parameters(robot, catalog.names, mode, np.random.default_rng(streams[0]))
    write_json(folder / 'truth.json', truth)
    kdl, plant, tool = make_plant(robot, source, folder / 'plant', truth['urdf'])
    samples, holdout, checks = acquire(robot, kdl, plant, tool, np.random.default_rng(streams[1]), noisy)
    write_samples(folder / 'samples.csv', kdl.names, samples)
    write_samples(folder / 'clean.csv', kdl.names, samples, clean=True)
    np.savez(folder / 'holdout.npz', q=np.array([q for q, _ in holdout]), tcp=np.array([t for _, t in holdout]))
    checks.update({'outliers': [s[0] for s in samples if s[-1]], 'model_sha256': hashlib.sha256(source.read_bytes()).hexdigest()})
    results = {}
    for kind in CONVENTIONS:
        spec = make_spec(robot, source, folder, kind)
        params = truth[kind]
        config = {'model': spec, 'measurements': 'samples.csv', 'parameters': list(params),
                  'options': {'sigma_position': SIGMA[0], 'sigma_rotation': SIGMA[1]}}
        write_json(folder / f'{kind}.json', config)
        out = folder / kind
        report = run_fit(config, folder, out)
        check(report['accepted'], f"{robot} {kind} {report.get('status')} {report.get('reason')}")
        est = report['corrections']
        nominal = load_model(spec, folder)
        before = nominal.compile()
        after = load_model(read_json(out / 'model.json'), out).compile()
        check([j.name for j in nominal.joints] == list(kdl.names), '关节名不匹配')
        fk_error = crosscheck(nominal.compile(params), holdout, tool)
        check(max(fk_error) < 1e-6, f'{kind} 几何定义错误 {fk_error}')
        param_max = max(abs(est[name] - v) for name, v in params.items())
        if not noisy:
            check(param_max < 1e-6, f'无噪声恢复失败 {robot} {kind} {param_max}')
        deviation = [[distance(k.fk(q), t) for k in (before, after)] for q, t in holdout]
        clean = measurements(folder / 'clean.csv', nominal, {})
        clean_valid = metrics(clean, errors(after, clean))['validation']
        replay = replay_ik(robot, before, after, kdl, plant, tool, np.random.default_rng(streams[2]))
        np.savez(out / 'replay.npz', holdout=np.array(deviation), ik=replay)
        result = {'rank': report['diagnostics']['rank'], 'max_parameter_error_si': float(param_max),
                  'fk_max': fk_error.tolist(), 'holdout_rms': rms(deviation).tolist(), 'ik_rms': rms(replay).tolist(),
                  'measured_rms': [[report[tag]['validation'][key]['rmse'] for key in ('position_m', 'rotation_rad')]
                                   for tag in ('before', 'after')],
                  'clean_validation_rms': [clean_valid[key]['rmse'] for key in ('position_m', 'rotation_rad')]}
        results[kind] = result
        if dynamic and kind == 'urdf':
            corrected_kdl = native.Model(str(out / 'calibrated.urdf'))
            checks['dynamic'] = replay_mpc(folder, robot, catalog, corrected_kdl, kdl, tool, after.tool, seed, raw_command)
        print(f"{robot} {mode} {seed} {kind} rank={result['rank']} independent mm/mrad "
              f"{(1000*rms(deviation)).round(5).tolist()} max parameter SI {param_max:.3g}", flush=True)
    summary = {'robot': robot, 'mode': mode, 'seed': seed, 'noisy': noisy, 'checks': checks, 'models': results}
    write_json(folder / 'summary.json', summary)
    return summary


def replay_mpc(folder, robot, nominal, calibrated, plant_model, true_tool, estimated_tool, seed, raw_command):
    """同一套笛卡尔目标，切换 OCS2 内部模型。TCP 真值只用于生成任务与评分。"""
    home = np.deg2rad(HOME[robot])
    scene = str(folder / 'plant' / 'scene.xml')
    plant = native.Plant(scene, plant_model, home)
    start = matrix(plant.read().tcp) @ true_tool
    qref = home + np.random.default_rng(seed + 3000).uniform(-.09, .09, 6)
    target_state = plant.probe(qref)
    check(not target_state.contacts, 'OCS2 参考点接触')
    goal = matrix(target_state.tcp) @ true_tool
    s = blend(1.8)[:, None]
    p = start[:3, 3] + s * (goal[:3, 3] - start[:3, 3])
    r = Rotation.from_rotvec(s * difference(goal, start)[3:]).as_matrix() @ start[:3, :3]
    order = [('A', nominal, transform(TOOL)), ('B', calibrated, estimated_tool)]
    runs = {}
    for label, controller_model, controller_tool in order[::1 if seed % 2 else -1]:
        plant = native.Plant(scene, plant_model, home)
        mpc = native.Mpc(controller_model)
        # 控制器的输入是 tool0。只用控制侧的工具参数把同一条 TCP 路径换回 tool0。
        flange_r = r @ controller_tool[:3, :3].T
        flange_p = p - flange_r @ controller_tool[:3, 3]
        plan = Plan(label, packed(flange_p, flange_r))
        trajectory = []
        begin = perf_counter()
        state = plant.read()
        last = np.zeros(6)
        limited = 0
        peak = np.zeros(6)
        for i in range(plan.end + round(.8 / native.PERIOD)):
            cmd = mpc.solve(state.time, state.q, plan.horizon(i))
            # 同一物理起点在未标定模型上可有厘米级误差。避免第一条速度命令形成阶跃。
            # 只在试验适配层对 A、B 用相同的变化率上限，原控制器和目标轨迹不动。
            if not raw_command:
                change = 5. * native.PERIOD
                limited += int(np.max(abs(cmd - last)) > change)
                cmd = np.clip(cmd, last - change, last + change)
            last = cmd
            step = plant.step(cmd)
            peak = np.maximum(peak, step.torque)
            state = step.state
            check(not step.contacts and not step.clipped and step.margin > 0 and np.all(step.velocity <= nominal.velocity),
                  f'OCS2 {label} t={state.time} contacts={step.contacts} clipped={step.clipped} '
                  f'margin={step.margin} velocity={step.velocity} torque={step.torque}')
            actual = matrix(state.tcp) @ true_tool
            reference = np.eye(4)
            reference[:3, :3], reference[:3, 3] = r[min(i+1, plan.end)], p[min(i+1, plan.end)]
            trajectory.append(np.r_[state.time, state.q, actual[:3, 3], reference[:3, 3], distance(actual, reference)])
        history = np.asarray(trajectory)
        runs[label] = {'endpoint': history[-1, -2:].tolist(), 'path_rms': rms(history[:plan.end, -2:]).tolist(),
                       'simulation_s': state.time, 'wall_s': perf_counter() - begin, 'solves': len(history),
                       'limited_commands': limited, 'raw_command': raw_command, 'peak_torque_nm': peak.tolist()}
        np.savetxt(folder / f'control_{label}.csv', history, delimiter=',', comments='',
                   header='time,q1,q2,q3,q4,q5,q6,x,y,z,ref_x,ref_y,ref_z,position_m,rotation_rad')
    print('OCS2 endpoint mm/mrad', {key: (1000*np.array(v['endpoint'])).round(5).tolist() for key, v in runs.items()})
    return runs


def evaluate_pairs(results):
    stats = {}
    failures = []
    for robot in HOME:
        cases = [r for r in results if r['robot'] == robot]
        for kind in (*CONVENTIONS, 'dynamic'):
            tasks = ('measured_rms', 'holdout_rms', 'ik_rms') if kind != 'dynamic' else ('endpoint',)
            for task in tasks:
                if kind == 'dynamic':
                    data = np.array([[r['checks']['dynamic'][k][task] for k in ('A', 'B')] for r in cases])
                else:
                    data = np.array([r['models'][kind][task] for r in cases])
                good = np.all(data[:, 1] <= data[:, 0] * .2, axis=1)
                key = f'{robot}/{kind}/{task}'
                stats[key] = {'pairs': len(cases), 'improved': int(good.sum()), 'median': np.median(data, axis=0).tolist(),
                              'median_gain': np.median(data[:, 0] - data[:, 1], axis=0).tolist(),
                              'worst_after': np.max(data[:, 1], axis=0).tolist()}
                if good.sum() < np.ceil(.8 * len(cases)) or np.any(data[:, 1] >= [.00030, .00050]):
                    failures.append(key)
    return {'metrics': stats, 'failures': failures}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stage', choices=['exact', 'screen', 'confirm'])
    parser.add_argument('out', type=Path)
    parser.add_argument('--raw-command', action='store_true', help='复现不限制速度指令变化率的首次对照')
    args = parser.parse_args()
    root = args.out.resolve()
    root.mkdir(parents=True)
    results = []
    if args.stage == 'exact':
        for robot in HOME:
            for mode in ('tool', 'zero', 'length', 'joint'):
                results.append(run_case(robot, root / robot / mode, 601, mode, noisy=False))
        write_json(root / 'exact.json', results)
    else:
        seeds = range(701, 704) if args.stage == 'screen' else range(801, 806)
        for seed in seeds:
            for robot in HOME:
                results.append(run_case(robot, root / robot / str(seed), seed, dynamic=True, raw_command=args.raw_command))
        evaluation = evaluate_pairs(results)
        write_json(root / 'pairs.json', evaluation)
        write_overview(root, results, evaluation)
        check(not evaluation['failures'], f"未通过 {evaluation['failures']}")
    print(f'PASS {args.stage}，{len(results)} 组，{root}')


if __name__ == '__main__':
    main()
