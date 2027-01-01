"""Evidence from the 2 ms physics trace, independent of controller success flags."""

import hashlib
import json
import math
import os
import subprocess
from dataclasses import asdict
from functools import partial
from pathlib import Path

import numpy as np

from model import ARM, ARM_SPEED, RADIUS, ROOT, WHEELS, Case, scene

BUILD = Path(os.getenv('WHEEL_ARM_BUILD_DIR', ROOT / 'build/rsi/door')).resolve()
PHASES = ['idle', 'approach', 'press', 'push', 'release', 'settle', 'done']
PAIRS = [
    Case(),
    Case(x=.065, y=-.03, yaw=.018, height=.90, mass=9., damping=1.9, spring=1.2, grip=.80),
    Case(x=-.045, y=.018, yaw=.028, height=.96, mass=16., damping=4., spring=2., grip=.84),
    Case(distance=1.71, y=-.045, yaw=-.02, height=.95, mass=14., friction=.65),
    Case(distance=1.51, y=.035, yaw=-.035, height=.89, mass=10., friction=.3, spring=2.2),
]


def held_out(seed=271828, count=24):
    draw = np.random.default_rng(seed).uniform
    for _ in range(count):
        yield Case(x=draw(-.075, .075), y=draw(-.05, .05), yaw=draw(-.04, .04),
                   distance=draw(1.52, 1.68), height=draw(.89, .97),
                   mass=draw(8., 17.), damping=draw(1.8, 4.2), friction=draw(.25, .70),
                   spring=draw(1.1, 2.1), grip=draw(.75, 1.1))


def read_trace(path):
    with Path(path).open() as stream:
        fields = stream.readline().strip().split(',')
        if len(set(fields)) != len(fields):
            raise ValueError('duplicate trace columns')
        return np.loadtxt(stream, delimiter=',', encoding='utf-8',
                          dtype=[(s, 'U16' if s == 'phase' else 'f8') for s in fields], ndmin=1)


def score(rows, experiment='open', fault=None, *, webots=False):
    """A missing event, time gap, collision or invalid stop fails the entire trial."""
    errors = []

    def require(test, reason):
        if not test:
            errors.append(reason)

    if len(rows) < 2 or not all(np.isfinite(rows[k]).all() for k in rows.dtype.names if k != 'phase'):
        raise ValueError('empty or non-finite trace')
    t, phase = rows['sim_s'], rows['phase']
    stages = phase[np.r_[True, phase[1:] != phase[:-1]]].tolist()
    door, lever = np.degrees(rows['door']), np.degrees(rows['lever'])
    contact = rows['force']
    speed = rows['speed']
    tilt = np.degrees(np.arccos(np.clip(np.cos(rows['pitch']) * np.cos(rows['roll']), -1, 1)))
    if webots:
        wheel = np.stack([rows[name] for name in WHEELS], axis=1)
        arm = np.stack([rows[j[0]] for j in ARM], axis=1)
        x = rows['x']
        latch = rows['keeper_contact'].max() == 1.
        require(not rows['collision_flag'].any(), 'unintended_contact')
        require(np.isin(rows['keeper_contact'], (0., 1.)).all(), 'keeper_channel')
    else:
        wheel = np.stack([rows[f'q{i}'] for i in (10, 14, 18, 22)], axis=1)
        arm = np.stack([rows[f'q{i}'] for i in range(23, 29)], axis=1)
        x = rows['q0']
        latch = rows['keeper'].max() > 1.
        require(np.allclose(door, np.degrees(rows['q29'])) and
                np.allclose(lever, np.degrees(rows['q30'])), 'door_channel')
        require(rows['collision'].max() <= .1 and rows['penetration'].max() <= .003, 'unintended_contact')
        require(all(rows[k].min() >= 0. for k in ('collision', 'keeper', 'penetration')), 'negative_contact')
        require(np.allclose(sum(rows[f'q{i}'] ** 2 for i in range(3, 7)), 1., atol=1e-6), 'base_quaternion')
    commands = np.stack([rows['cmd_' + k] for k in WHEELS], axis=1)
    angle_cmd = np.stack([rows['cmd_' + joint[0]] for joint in ARM], axis=1)
    bounds = np.array([joint[3] for joint in ARM])
    movement = np.linalg.norm(arm - arm[0], axis=1)
    displacement = x[-1] - x[0]
    times = rows['solve_ms'][rows['solve_ms'] > 0]
    require(t[0] == 0. and t[-1] <= 25.001 and np.allclose(np.diff(t), .002, atol=1e-8), 'clock')
    require(np.min(np.diff(rows['wall_s'])) >= 0, 'wall_clock')
    require(abs(door[0]) < .01 and abs(lever[0]) < .01, 'initial_latch')
    require(tilt.max() <= 10., 'tilt')
    require(all(rows[k].min() >= 0. for k in ('speed', 'force', 'effort_ratio', 'solve_ms')), 'negative_reading')
    require(contact.max() <= 35., 'overload')
    require(rows['effort_ratio'].max() <= 1.00001, 'actuator_limit')
    require(np.all(np.abs(commands) <= 7.) and np.array_equal(commands[:, :2], commands[:, 2:]), 'wheel_command')
    require(np.all((angle_cmd >= bounds[:, 0]) & (angle_cmd <= bounds[:, 1])), 'joint_command')
    # A stop reanchors the target to the measured pose without commanding motion.
    # Enforce the per-servo limit during motion and a bounded reset on stop.
    delta = np.abs(np.diff(angle_cmd, axis=0))
    stopped = np.isin(phase, ('done', 'failed', 'canceled', 'halt'))
    require(np.all(delta[~stopped[1:]] <= .002 * np.array(ARM_SPEED) + 1e-8), 'servo_rate')
    require(np.all(delta <= .020 * np.array(ARM_SPEED) + 1e-8), 'joint_speed_command')
    require(np.all((arm >= bounds[:, 0] - .02) & (arm <= bounds[:, 1] + .02)), 'joint_limit')
    require(np.all(commands[-1] == 0), 'wheel_stop')
    terminal = np.flatnonzero(stopped)
    if len(terminal):
        require(t[-1] - t[terminal[0]] >= .998 and not commands[terminal].any(), 'terminal_hold')

    if experiment == 'idle':
        require(stages == ['idle'] and t[-1] >= 24.99 and not commands.any() and max(abs(door)) < 3., 'drift')
    elif experiment == 'push_only':
        require(stages == ['idle', 'approach', 'push_only', 'halt'] and max(abs(door)) < 3., 'latch')
        require(max(abs(lever)) < 5. and contact.max() > 1. and latch, 'no_latch_contact')
    elif experiment.startswith('cancel_'):
        stage = experiment.removeprefix('cancel_')
        require(stages == PHASES[:PHASES.index(stage) + 1] + ['canceled'], 'cancel_route')
        require(speed[-1] < .03, 'cancel_stop')
    elif fault:
        require(stages[-1] == 'failed' and 'done' not in stages and max(abs(door)) < 3., 'false_success')
        require(speed[-1] < .03, 'fault_stop')
        if fault == 'blocked':
            require('push' in stages and latch, 'no_blockage')
        if fault == 'missing':
            require('press' in stages and 'push' not in stages and contact.max() == 0., 'missing_handle')
    elif experiment == 'open':
        require(stages == PHASES, 'route')
        require(displacement >= .5 and np.min(wheel[-1] - wheel[0]) * RADIUS > .25, 'no_wheel_motion')
        require(movement.max() > .1, 'no_arm_motion')
        press = np.flatnonzero((lever >= 18.) & (contact > .5) & (phase == 'press'))
        opening = np.flatnonzero(door >= 3.)
        require(len(press) and len(opening) and press[0] < opening[0], 'press_before_open')
        require(np.any((phase == 'push') & (contact > .5) & (door > 45.)), 'no_sustained_push')
        plans = t[rows['solve_ms'] > 0.]
        require(len(times) > 200 and np.allclose(np.diff(plans), .02, atol=1e-7), 'missing_mpc')
        if 'done' in stages:
            done = t[phase == 'done'][0]
            hold = t >= done - 1. - 1e-8
            require(np.min(door[hold]) >= 60. and np.max(abs(lever[hold])) < 5., 'not_open')
            require(max(speed[hold]) < .03 and contact[hold].max() <= .1, 'not_detached_or_stopped')
            # Vertical separation in addition to the force and lever-return checks.
            require(np.min(rows['tool_z'][hold]) > rows['tool_z'][press[0]] + .06 if len(press) else False, 'no_clearance')
    else:
        raise ValueError(f'unknown experiment {experiment}')
    return dict(passed=not errors, errors=errors, stages=stages, duration_s=t[-1],
                wall_s=rows['wall_s'][-1], final_deg=door[-1], max_deg=door.max(),
                max_lever_deg=lever.max(), travel_m=displacement, max_tilt_deg=tilt.max(),
                max_force_n=contact.max(), latch_contact=bool(latch),
                max_keeper_n=None if webots else rows['keeper'].max(),
                max_collision_n=None if webots else rows['collision'].max(),
                peak_effort_ratio=rows['effort_ratio'].max(),
                last_speed_mps=speed[-1], plans=len(times),
                solve_p95_ms=np.percentile(times, 95) if len(times) else None)


def save(path, data):
    path.write_text(json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False) + '\n', encoding='utf-8')


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def mujoco_trial(trial, case, experiment):
    xml, trace = trial / 'scene.xml', trial / 'trace.csv'
    exe = BUILD / 'install/lib/ocs2_wheel_arm_controller/door_trial'
    scene(xml, case)
    command = [str(exe), str(xml), str(trace), experiment]
    meta = dict(case=asdict(case), experiment=experiment, command=command, model_sha256=digest(xml),
                binary_sha256=digest(exe), physics_step_s=.002, mpc_period_s=.020,
                ocs2=(BUILD / 'deps/built').read_text().strip(),
                libraries={f.name: digest(f) for f in (BUILD / 'install/lib').glob('lib*.so')
                           if f.name in ('libwheel_arm_core.so', 'libdoor_sim.so')})
    save(trial / 'run.json', meta)
    with (trial / 'run.log').open('w') as log:
        return subprocess.run(command, stdout=log, stderr=subprocess.STDOUT, timeout=90).returncode


def run(trial, case, experiment, *, webots=False):
    # Reserve the directory before launching either engine. An accidental
    # second run may never replace an earlier trial's metrics.
    trial.mkdir(parents=True)
    if webots:
        from webots_trial import execute
    else:
        execute = mujoco_trial
    fault = 'blocked' if case.blocked else 'missing' if case.missing else None
    code = None
    try:
        code = execute(trial, case, experiment)
        metrics = score(read_trace(trial / 'trace.csv'), experiment, fault, webots=webots)
        if code != (1 if fault else 0):
            metrics['errors'].append('exit_code')
            metrics['passed'] = False
    except (ValueError, OSError, subprocess.SubprocessError, RuntimeError) as error:
        metrics = dict(passed=False, errors=[str(error)])
    metrics['exit_code'] = code
    save(trial / 'metrics.json', metrics)
    print(f"{trial.name:<24} {'PASS' if metrics['passed'] else 'FAIL'}  "
          f"door={metrics.get('final_deg', math.nan):6.2f}°  "
          f"tool={metrics.get('max_force_n', math.nan):5.1f} N  "
          f"{','.join(metrics['errors'])}", flush=True)
    return metrics


def suite(out, *, webots=False, seed=271828):
    start = partial(run, webots=webots)
    results = {'idle': start(out / 'idle', Case(), 'idle')}
    gains = []
    for i, case in enumerate(PAIRS):
        a, b = f'pair{i}_push_only', f'pair{i}_open'
        pair = [(a, 'push_only'), (b, 'open')]
        for label, exp in (pair if i % 2 == 0 else reversed(pair)):
            results[label] = start(out / label, case, exp)
        if results[b]['passed'] and results[a]['passed']:
            gains.append(results[b]['final_deg'] - results[a]['final_deg'])
    for i, case in enumerate(held_out(seed)):
        label = f'holdout{i:02}'
        results[label] = start(out / label, case, 'open')
    for fault in ('blocked', 'missing'):
        results[fault] = start(out / fault, Case(**{fault: True}), 'open')
    for stage in PHASES[1:-1]:
        label = f'cancel_{stage}'
        results[label] = start(out / label, Case(), label)
    ok = all(r['passed'] for r in results.values()) and len(gains) == 5 and np.median(gains) > 55.
    ok = ok and sum(g > 0 for g in gains) >= 4
    save(out / 'suite.json', dict(engine='Webots' if webots else 'MuJoCo', passed=bool(ok),
                                  seed=seed, paired_gain_deg=gains, runs=results))
    print(f"Passed {sum(x['passed'] for x in results.values())}/{len(results)} trials, "
          f"paired median gain {np.median(gains) if gains else math.nan:.2f}°")
    return ok
