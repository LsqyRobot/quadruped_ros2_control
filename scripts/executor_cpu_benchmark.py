#!/usr/bin/env python3
"""A/B benchmark: controller_manager SingleThreadedExecutor vs MultiThreadedExecutor.

Both arms use the same repository-built `quadruped_control_node` executable
(controller_manager 2.54.4 runner with `--executor single|multi`). For each trial
we start the real Go2 MuJoCo stack headlessly, bring the robot to FIXEDSTAND,
then sample once per second during two phases:

  * stand : 8 s in FIXEDSTAND, zero input
  * trot  : 8 s in TROTTING, ly=0.25 forward input

Each sample logs controller / simulator / robot_state_publisher / launch /
whole-stack CPU usage plus host busy% and the controller thread count. Per-second
lines, per-trial logs, summary.json and summary.md are written to the output dir.

CPU units:
  * process values are % of ONE logical CPU core (top-style, 100% = one core)
  * host is % of all logical CPUs
"""
from __future__ import annotations

import argparse
import json
import math
import os
import shutil
import statistics
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
REPO_ROOT = SCRIPT_DIR.parent
sys.path.insert(0, str(REPO_ROOT))
sys.path.insert(0, str(SCRIPT_DIR))

from tests.harness import ARTIFACT_DIR, MujocoStack  # noqa: E402
from cpu_monitor import CpuSampler, NCPU, format_sample  # noqa: E402

SUMMARY_METRICS = ('controller_cpu', 'sim_cpu', 'robot_state_cpu',
                   'control_cpu', 'stack_cpu', 'host_cpu')


def stats(values):
    if not values:
        return None
    ordered = sorted(values)
    n = len(ordered)
    p95 = ordered[min(n - 1, max(0, math.ceil(0.95 * n) - 1))]
    return {
        'n': n,
        'mean': statistics.fmean(ordered),
        'stdev': statistics.stdev(ordered) if n > 1 else 0.0,
        'median': statistics.median(ordered),
        'p95': p95,
        'min': ordered[0],
        'max': ordered[-1],
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--runs', type=int, default=3,
                    help='trials per executor (default: 3; executed in alternating order)')
    ap.add_argument('--executors', default='single,multi',
                    help='comma-separated executor list (default: single,multi)')
    ap.add_argument('--stand-seconds', type=int, default=8,
                    help='seconds sampled in FIXEDSTAND (default: 8)')
    ap.add_argument('--trot-seconds', type=int, default=8,
                    help='seconds sampled in TROTTING forward ly=0.25 (default: 8)')
    ap.add_argument('--output-dir', default=str(REPO_ROOT / 'build' / 'executor_cpu'),
                    help='output directory for logs/summary (default: build/executor_cpu)')
    args = ap.parse_args()

    executors = [e.strip() for e in args.executors.split(',') if e.strip()]
    if not executors or any(e not in ('single', 'multi') for e in executors):
        raise SystemExit('--executors must be a subset of: single,multi')
    if args.runs < 1:
        raise SystemExit('--runs must be >= 1')
    outdir = Path(args.output_dir).expanduser().resolve()
    if outdir in (Path('/'), REPO_ROOT, Path.home()) or outdir.parent == outdir:
        raise SystemExit(f'refusing to clean unsafe output dir: {outdir}')
    if outdir.exists():
        shutil.rmtree(outdir)
    outdir.mkdir(parents=True)
    # The shared read-only odometry probe build lives under build/test_v002.
    ARTIFACT_DIR.mkdir(parents=True, exist_ok=True)

    all_lines = []
    trial_records = []
    started_at = datetime.now(timezone.utc).isoformat()
    print(f'==> executor CPU benchmark: executors={executors} runs={args.runs} '
          f'stand={args.stand_seconds}s trot={args.trot_seconds}s', flush=True)

    trial_index = 0

    def trial_log(lines, message):
        print(message, flush=True)
        lines.append(message)

    for run_idx in range(1, args.runs + 1):
        order = executors if run_idx % 2 == 1 else list(reversed(executors))
        for executor in order:
            trial_index += 1
            trial_id = f'{executor}_run{run_idx}'
            artifacts = outdir / trial_id
            trial_lines = []
            trial = {
                'id': trial_id,
                'executor': executor,
                'run': run_idx,
                'artifact_dir': str(artifacts),
                'samples': [],
                'phases': {},
                'valid': False,
            }
            trial_lines.append('# Go2 controller_manager executor CPU benchmark trial')
            trial_lines.append(f'# trial={trial_id} executor={executor} run={run_idx}')
            trial_lines.append(f'# units: process % = one logical CPU; host % = all {NCPU} CPUs')
            trial_log(trial_lines,
                      f'=== trial {trial_index}/{args.runs * len(executors)}: '
                      f'executor={executor} run={run_idx} ===')
            stack = None
            try:
                stack = MujocoStack(artifacts=artifacts, control_executor=executor)
                t_start = time.monotonic()
                stack.start()
                expected_label = ('SingleThreadedExecutor' if executor == 'single'
                                  else 'MultiThreadedExecutor')
                expected_line = (f'Controller manager executor: {executor} '
                                 f'({expected_label})')
                if expected_line not in stack.ctrl_log.read_text(encoding='utf-8', errors='replace'):
                    raise RuntimeError(f'executor was not activated as expected: {expected_line!r}')
                trial_log(trial_lines, f'startup done in {time.monotonic() - t_start:.1f}s; '
                                       f'state={stack.state()}')
                stack.ensure_fixed_stand()
                stack.send_for(0.3, 0)
                trial_log(trial_lines, f'fixed stand ready; state={stack.state()}')

                sampler = CpuSampler(os.getpgid(stack.ctrl_proc.pid),
                                     os.getpgid(stack.sim_proc.pid))
                phases = [
                    ('stand', args.stand_seconds, 0.0),
                    ('trot', args.trot_seconds, 0.25),
                ]
                for phase, seconds, ly in phases:
                    if phase == 'trot':
                        stack.publish_until_state(4, 'trotting')
                        stack.send_for(0.2, 0)
                    sampler.reset()
                    trial_log(trial_lines,
                              f'--- phase={phase} seconds={seconds} '
                              f'{"ly=0.25 forward" if phase == "trot" else "zero input"} ---')
                    for second in range(1, seconds + 1):
                        stack.send_for(1.0, 0, ly=ly)
                        sample = sampler.sample()
                        sample.update({'executor': executor, 'run': run_idx,
                                       'phase': phase, 'second': second})
                        trial['samples'].append(sample)
                        line = format_sample(
                            sample,
                            prefix=f'[{trial_id} phase={phase} t={second}s] ')
                        trial_log(trial_lines, line)
                    snap = stack.snapshot()
                    expected_state = 'fixed stand' if phase == 'stand' else 'trotting'
                    valid = (stack.state() == expected_state
                             and abs(snap['roll']) < 0.35
                             and abs(snap['pitch']) < 0.35)
                    trial['phases'][phase] = {
                        'seconds': seconds,
                        'valid': valid,
                        'state': stack.state(),
                        'roll': snap['roll'],
                        'pitch': snap['pitch'],
                    }
                    trial_log(trial_lines,
                              f'phase={phase} end: state={stack.state()} '
                              f'roll={snap["roll"]:+.3f} pitch={snap["pitch"]:+.3f} '
                              f'valid={valid}')
                stack.send_for(0.8, 0)
                stack.return_to_fixed_stand()
                trial['end_state'] = stack.state()
                trial['valid'] = all(p['valid'] for p in trial['phases'].values())
                trial_log(trial_lines, f'trial end: state={stack.state()} '
                                       f'valid={trial["valid"]}')
            except Exception as exc:  # noqa: BLE001 - keep the other trials running
                trial['error'] = repr(exc)
                trial_log(trial_lines, f'TRIAL ERROR: {exc!r}')
            finally:
                if stack is not None:
                    try:
                        stack.stop()
                    except Exception as exc:  # noqa: BLE001
                        trial_log(trial_lines, f'stop warning: {exc!r}')
            (outdir / f'{trial_id}.log').write_text('\n'.join(trial_lines) + '\n',
                                                    encoding='utf-8')
            trial_records.append(trial)
            all_lines.extend(trial_lines)
            all_lines.append('')

    finished_at = datetime.now(timezone.utc).isoformat()
    summary = {
        'started_at': started_at,
        'finished_at': finished_at,
        'host_cores': NCPU,
        'runs': args.runs,
        'executors': executors,
        'workload': {
            'stand_seconds': args.stand_seconds,
            'trot_seconds': args.trot_seconds,
            'trot_input': 'ly=0.25 (forward)',
            'sample_interval_target_s': 1.0,
            'phases': ['stand', 'trot'],
        },
        'units': {
            'process': '% of one logical CPU (top-style; 100% = one core)',
            'host': '% of all logical CPUs',
            'controller': 'quadruped_control_node process (controller_manager)',
            'sim': 'unitree_mujoco process group',
            'control': 'controller_manager + robot_state_publisher + ros2 launch group',
            'stack': 'control + sim groups',
        },
        'trials': trial_records,
        'summary': {},
        'comparison': {},
    }

    for executor in executors:
        summary['summary'][executor] = {}
        for phase in ('stand', 'trot'):
            vals = {m: [] for m in SUMMARY_METRICS}
            for trial in trial_records:
                if trial['executor'] != executor or not trial.get('valid', False):
                    continue
                if not trial.get('phases', {}).get(phase, {}).get('valid', False):
                    continue
                for sample in trial['samples']:
                    if sample['phase'] == phase:
                        for m in SUMMARY_METRICS:
                            vals[m].append(sample[m])
            summary['summary'][executor][phase] = {m: stats(vals[m]) for m in SUMMARY_METRICS}

    summary['threads'] = {}
    for executor in executors:
        thread_vals = [s['controller_threads'] for t in trial_records
                       if t['executor'] == executor and t.get('valid', False)
                       for s in t['samples']]
        summary['threads'][executor] = stats([float(v) for v in thread_vals])

    for phase in ('stand', 'trot'):
        summary['comparison'][phase] = {}
        s_single = summary['summary'].get('single', {}).get(phase, {})
        s_multi = summary['summary'].get('multi', {}).get(phase, {})
        for m in SUMMARY_METRICS:
            a = s_single.get(m)
            b = s_multi.get(m)
            if not a or not b:
                continue
            delta = a['mean'] - b['mean']
            summary['comparison'][phase][m] = {
                'single_minus_multi_pct_points': delta,
                'relative_to_multi_percent': (delta / b['mean'] * 100.0) if b['mean'] else None,
            }

    (outdir / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n',
                                         encoding='utf-8')

    md = []
    md.append('# Executor CPU benchmark — single-threaded vs multi-threaded')
    md.append('')
    md.append(f'- started: {started_at}')
    md.append(f'- finished: {finished_at}')
    md.append(f'- host logical CPUs: {NCPU}')
    md.append(f'- trials per executor: {args.runs}; workload: {args.stand_seconds}s FIXEDSTAND + '
              f'{args.trot_seconds}s TROTTING forward (ly=0.25), one sample per second')
    md.append('- units: process/controller/stack = % of one logical CPU; host = % of all CPUs')
    md.append('- same executable for both arms: repository-built `quadruped_control_node` '
              '(controller_manager 2.54.4 runner) with `--executor single|multi`')
    md.append('')
    md.append('## Mean ± sample standard deviation per phase')
    md.append('')
    md.append('| phase | metric | single (n) | multi (n) | single − multi | relative |')
    md.append('|---|---|---:|---:|---:|---:|')
    for phase in ('stand', 'trot'):
        for m in SUMMARY_METRICS:
            a = summary['summary'].get('single', {}).get(phase, {}).get(m)
            b = summary['summary'].get('multi', {}).get(phase, {}).get(m)
            if not a or not b:
                continue
            delta = a['mean'] - b['mean']
            rel_text = f"{delta / b['mean'] * 100.0:+.1f}%" if b['mean'] >= 0.5 else 'n/a'
            md.append(f"| {phase} | {m} | {a['mean']:.2f} ± {a['stdev']:.2f} ({a['n']}) | "
                      f"{b['mean']:.2f} ± {b['stdev']:.2f} ({b['n']}) | "
                      f"{delta:+.2f} pp | {rel_text} |")
    md.append('')
    md.append('## Controller threads (median across samples)')
    md.append('')
    md.append('| executor | controller threads (median / min / max) |')
    md.append('|---|---|')
    for executor in executors:
        st = summary['threads'].get(executor)
        if st:
            md.append(f"| {executor} | {st['median']:.0f} / {st['min']:.0f} / {st['max']:.0f} |")
    md.append('')
    md.append('## Per-second lines')
    md.append('')
    md.append('See the per-trial `*_run*.log` files in this directory and `benchmark.log`.')
    md.append('')
    (outdir / 'summary.md').write_text('\n'.join(md) + '\n', encoding='utf-8')
    (outdir / 'benchmark.log').write_text('\n'.join(all_lines) + '\n', encoding='utf-8')
    print('\n'.join(md), flush=True)

    bad = [t['id'] for t in trial_records if not t.get('valid', False)]
    if bad:
        print(f'INVALID TRIALS: {bad}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
