"""Time-aligned tracking evidence, alternating baseline and MPC, plus a holdout."""

import json
import os
import time
from datetime import datetime
from pathlib import Path

import numpy as np

from assets import LAB, LOCK, sha
from motion import Arm, HOME, DT, SETTLE, axis_angle, curve, distance, native


def save(file, record):
    file.write_text(json.dumps(record, indent=2, ensure_ascii=False, allow_nan=False) + '\n', encoding='utf8')


def new_run(name):
    folder = LAB / 'runs' / (datetime.now().strftime('%Y%m%d-%H%M%S-%f') + '-' + name)
    folder.mkdir(parents=True)
    print(folder, flush=True)
    return folder


def versions(robot):
    models = LAB / 'models' / robot
    return dict(mujoco=native.MUJOCO, upstream={k: v['revision'] for k, v in LOCK.items()},
                native_sha256=sha(Path(native.__file__).read_bytes()),
                urdf_sha256=sha((models / (robot + '.urdf')).read_bytes()),
                scene_sha256=sha((models / 'scene.xml').read_bytes()),
                ocs2=os.getenv('ARM_OCS2_REV', 'external'))


def metrics(position, rotation, end):
    def rms(values):
        return float(np.sqrt(np.mean(np.square(values[1:end+1]))))

    return dict(rms_mm=rms(position), peak_mm=float(max(position)), final_mm=float(position[-1]),
                rms_deg=rms(rotation), peak_deg=float(max(rotation)), final_deg=float(rotation[-1]))


def tracks(m):
    return (m['rms_mm'] <= 12 and m['peak_mm'] <= 35 and m['final_mm'] <= 4 and
            m['rms_deg'] <= 3 and m['peak_deg'] <= 8 and m['final_deg'] <= 1)


def run(arm, plan, dest, active=True, kick=False):
    """The target and the post-step observation always refer to the same instant."""
    dest.mkdir(parents=True)
    n = plan.end + SETTLE
    settings = dict(robot=arm.robot, name=plan.name, active=active, kick=kick, frames=n+1,
                    axes=arm.model.names, q0=arm.state.q.tolist(), motion_s=plan.end*DT,
                    control_s=DT, versions=versions(arm.robot))
    save(dest / 'run.json', settings)
    if active:
        arm.start(plan)
    else:
        arm.stop()
    t0, solves = arm.state.time, arm.solves
    start = time.perf_counter()
    rows = []
    for i in range(n+1):
        impulse = np.zeros(6)
        if kick and plan.end//2 < i <= plan.end//2+4:
            impulse[1] = 3.  # 80 ms external shoulder torque in Nm
        s = arm.advance(impulse) if i else arm.state
        p, r = plan.pose(arm.model, i)
        dp, dr = distance(s.tcp, arm.model.fk(s.q))
        step = arm.result if i else None
        rows.append(dict(t=s.time-t0, wall=time.perf_counter()-start, q=s.q, v=s.v, tau=s.tau,
                         demand=arm.applied_rate if i else np.zeros(6), impulse=impulse, p=s.tcp.p, r=s.tcp.r,
                         target=p, target_r=r, error_mm=np.linalg.norm(p-s.tcp.p)*1000,
                         error_deg=np.rad2deg(np.linalg.norm(axis_angle(r @ s.tcp.r.T))),
                         fk_mm=dp*1000, fk_deg=np.rad2deg(dr), solve_ms=arm.solve_ms if i else 0.,
                         contacts=step.contacts if step else s.contacts, clipped=step.clipped if step else 0,
                         margin=step.margin if step else min(min(s.q-arm.model.lower), min(arm.model.upper-s.q)),
                         peak_torque=step.torque if step else np.abs(s.tau),
                         peak_velocity=step.velocity if step else np.abs(s.v)))
    trace = {k: np.asarray([row[k] for row in rows]) for k in rows[0]}
    if not all(np.isfinite(x).all() for x in trace.values()):
        raise RuntimeError('非有限观测')
    np.savez_compressed(dest / 'trace.npz', **trace)
    header, values = [], []
    for name, array in trace.items():
        flat = array.reshape(n+1, -1)
        header.extend([name] if flat.shape[1] == 1 else [f'{name}_{j+1}' for j in range(flat.shape[1])])
        values.append(flat)
    np.savetxt(dest / 'trace.csv', np.column_stack(values), fmt='%.10g', delimiter=',',
               header=','.join(header), comments='')
    m = metrics(trace['error_mm'], trace['error_deg'], plan.end)
    m.update(sim_s=float(trace['t'][-1]), wall_s=float(trace['wall'][-1]), solves=arm.solves-solves,
             max_solve_ms=float(max(trace['solve_ms'])), p95_solve_ms=float(np.percentile(trace['solve_ms'][1:], 95)),
             over_period=int(np.sum(trace['solve_ms'] > DT*1000)), min_margin_rad=float(min(trace['margin'])),
             max_velocity_ratio=float(np.max(trace['peak_velocity']/arm.model.velocity)),
             max_torque_ratio=float(np.max(trace['peak_torque']/arm.plant.effort)),
             max_fk_mm=float(max(trace['fk_mm'])), max_fk_deg=float(max(trace['fk_deg'])),
             contacts=int(trace['contacts'].sum()), clipped=int(trace['clipped'].sum()))
    m['valid'] = bool(m['solves'] == (n if active else 0) and np.allclose(np.diff(trace['t']), DT, atol=1.e-9, rtol=0.)
                      and m['min_margin_rad'] > 0 and m['max_velocity_ratio'] <= 1 and m['max_torque_ratio'] <= 1
                      and m['max_fk_mm'] < .1 and m['max_fk_deg'] < .01 and m['contacts'] == 0 and m['clipped'] == 0)
    m['pass'] = m['valid'] and (not active or tracks(m))
    save(dest / 'metrics.json', m)
    print(f"{arm.robot} {dest.name}  RMS {m['rms_mm']:.4f} mm / {m['rms_deg']:.4f}°  "
          f"峰值 {m['peak_mm']:.4f} mm  求解 {m['solves']}  {'PASS' if m['pass'] else 'FAIL'}", flush=True)
    return m


# Joint perturbations are in degrees. The last case is withheld until A/B passes.
CASES = [
    ([0, 0, 0, 0, 0, 0], 'eight', 1., 12., 1),
    ([4, -3, 2, -2, 1, 4], 'eight', .81, 10., -1),
    ([-7, 2, -4, 2, 3, -3], 'circle', .72, 11., 1),
    ([6, 1, -1, 4, -1, 5], 'circle', .79, 9., -1),
    ([-3, -2, 3, -3, -2, -5], 'eight', .92, 10., 1),
]
HOLDOUT = ([8, -4, 1, 3, 4, -7], 'eight', .88, 9.4, -1)


def scenario(robot, case):
    delta, shape, scale, duration, direction = case
    q = np.deg2rad(np.array(HOME[robot]) + delta)
    arm = Arm(robot, q)
    return arm, curve(arm.state, robot, shape, scale, duration, direction)


def suite(robot, root, count=5):
    root = root / robot
    root.mkdir(parents=True)
    results = []
    for i, case in enumerate(CASES[:count]):
        pair = {}
        for mode in ('AB' if i % 2 == 0 else 'BA'):
            arm, plan = scenario(robot, case)
            pair[mode] = run(arm, plan, root / f'{i+1}-{mode}', mode == 'B')
        pair['gain'] = 1. - pair['B']['rms_mm'] / pair['A']['rms_mm']
        results.append(pair)
        save(root / 'pairs.json', results)
        if not all(pair[m]['pass'] for m in 'AB'):
            raise RuntimeError(f'对照组或候选未通过，见 {root}')
    if sum(pair['gain'] >= .5 for pair in results) < min(4, count):
        raise RuntimeError('改善对数不足')
    if count == len(CASES):
        arm, plan = scenario(robot, HOLDOUT)
        holdout = run(arm, plan, root / 'holdout', kick=True)
        if not holdout['pass']:
            raise RuntimeError('保留试验未通过')
    return results
