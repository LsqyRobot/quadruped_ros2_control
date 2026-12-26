#!/usr/bin/env python3
"""One-line-per-second CPU usage logger for the Go2 MuJoCo / ROS2 stack.

The monitor reads Linux /proc directly (no extra Python dependencies).

Units:
  * controller / sim / robot_state / launch / control / stack: percent of ONE
    logical CPU core (like `top`; 100% == one core fully busy).
  * host: percent of all logical CPUs (100% == the whole machine busy).
  * ctrl_threads: number of OS threads in the controller_manager process.

Usage (while the stack is running):
    python3 scripts/cpu_monitor.py                 # auto-detect, 1 line/s until Ctrl+C
    python3 scripts/cpu_monitor.py --duration 30   # stop after 30 s
    python3 scripts/cpu_monitor.py --control-pgid 1234 --sim-pgid 5678

The executor comparison benchmark (scripts/executor_cpu_benchmark.py) imports
CpuSampler and writes the same per-second lines into its logs.
"""
from __future__ import annotations

import argparse
import os
import time
from pathlib import Path

CLK_TCK = os.sysconf('SC_CLK_TCK')
NCPU = os.cpu_count() or 1


def _read_proc(pid: int):
    try:
        stat = Path(f'/proc/{pid}/stat').read_text()
        cmdline = (Path(f'/proc/{pid}/cmdline').read_bytes()
                   .replace(b'\0', b' ').decode('utf-8', errors='replace').strip())
    except OSError:
        return None
    rparen = stat.rfind(')')
    if rparen < 0:
        return None
    fields = stat[rparen + 2:].split()
    try:
        pgrp = int(fields[2])
        ticks = int(fields[11]) + int(fields[12])
        threads = int(fields[17])
    except (IndexError, ValueError):
        return None
    comm = stat[stat.find('(') + 1:rparen]
    return {'pgrp': pgrp, 'ticks': ticks, 'threads': threads,
            'comm': comm, 'cmdline': cmdline}


def _host_stat():
    fields = Path('/proc/stat').read_text().splitlines()[0].split()
    vals = [int(v) for v in fields[1:]]
    total = sum(vals[:8])
    idle = vals[3] + (vals[4] if len(vals) > 4 else 0)
    return total, idle


def _snapshot():
    procs = {}
    for entry in os.scandir('/proc'):
        if entry.name.isdigit():
            info = _read_proc(int(entry.name))
            if info is not None:
                procs[int(entry.name)] = info
    total, idle = _host_stat()
    return {'procs': procs, 'host_total': total, 'host_idle': idle,
            'ts': time.monotonic()}


def _is_controller(info):
    cmd = info['cmdline']
    return ('quadruped_control_node' in cmd or 'ros2_control_node' in cmd)


def auto_discover():
    """Find (control_pgid, sim_pgid) from currently running processes."""
    snap = _snapshot()
    controller = [i for i in snap['procs'].values() if _is_controller(i)]
    sims = [i for i in snap['procs'].values()
            if 'unitree_mujoco' in i['cmdline'] and 'simulate/build' in i['cmdline']]
    if not controller:
        raise SystemExit('no quadruped_control_node/ros2_control_node process found')
    if not sims:
        raise SystemExit('no unitree_mujoco process found')
    return controller[0]['pgrp'], sims[0]['pgrp']


class CpuSampler:
    """Per-second interval CPU sampler for the controller and simulator groups."""

    def __init__(self, control_pgid: int, sim_pgid: int):
        self.control_pgid = int(control_pgid)
        self.sim_pgid = int(sim_pgid)
        self._prev = None

    def reset(self):
        self._prev = _snapshot()

    def sample(self) -> dict:
        cur = _snapshot()
        prev = self._prev if self._prev is not None else cur
        self._prev = cur
        dt = max(1e-6, cur['ts'] - prev['ts'])

        def pct(delta_ticks):
            return max(0.0, delta_ticks) / CLK_TCK / dt * 100.0

        def delta(pid, key='ticks'):
            return cur['procs'].get(pid, {}).get(key, 0) - prev['procs'].get(pid, {}).get(key, 0)

        ctrl_pids = [pid for pid, info in cur['procs'].items()
                     if info['pgrp'] == self.control_pgid]
        controller_pids = [pid for pid in ctrl_pids if _is_controller(cur['procs'][pid])]
        rsp_pids = [pid for pid in ctrl_pids
                    if 'robot_state_publisher' in cur['procs'][pid]['cmdline']]
        sim_pids = [pid for pid, info in cur['procs'].items()
                    if info['pgrp'] == self.sim_pgid]

        controller_cpu = sum(pct(delta(pid)) for pid in controller_pids)
        rsp_cpu = sum(pct(delta(pid)) for pid in rsp_pids)
        control_cpu = sum(pct(delta(pid)) for pid in ctrl_pids)
        sim_cpu = sum(pct(delta(pid)) for pid in sim_pids)
        stack_cpu = control_cpu + sim_cpu
        launch_cpu = max(0.0, control_cpu - controller_cpu - rsp_cpu)

        host_dt_total = cur['host_total'] - prev['host_total']
        host_dt_idle = cur['host_idle'] - prev['host_idle']
        host_cpu = (1.0 - host_dt_idle / host_dt_total) * 100.0 if host_dt_total > 0 else 0.0
        ctrl_threads = sum(cur['procs'][pid]['threads'] for pid in controller_pids)
        return {
            'dt': dt,
            'controller_cpu': controller_cpu,
            'sim_cpu': sim_cpu,
            'robot_state_cpu': rsp_cpu,
            'launch_cpu': launch_cpu,
            'control_cpu': control_cpu,
            'stack_cpu': stack_cpu,
            'host_cpu': host_cpu,
            'controller_threads': ctrl_threads,
            'controller_pids': controller_pids,
        }


def format_sample(sample: dict, prefix: str = '') -> str:
    return (
        f"{prefix}[cpu] t={sample['dt']:.2f}s "
        f"controller={sample['controller_cpu']:5.2f}% "
        f"sim={sample['sim_cpu']:5.2f}% "
        f"rsp={sample['robot_state_cpu']:5.2f}% "
        f"launch={sample['launch_cpu']:5.2f}% "
        f"control={sample['control_cpu']:5.2f}% "
        f"stack={sample['stack_cpu']:5.2f}% "
        f"host={sample['host_cpu']:5.2f}% "
        f"ctrl_threads={sample['controller_threads']}"
    )


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--interval', type=float, default=1.0,
                    help='sampling interval in seconds (default: 1.0)')
    ap.add_argument('--duration', type=float, default=0.0,
                    help='stop after this many seconds (default: 0 = until Ctrl+C)')
    ap.add_argument('--control-pgid', type=int, default=0,
                    help='process group id of ros2 launch/control stack (default: auto)')
    ap.add_argument('--sim-pgid', type=int, default=0,
                    help='process group id of unitree_mujoco (default: auto)')
    args = ap.parse_args()

    ctrl_pgid, sim_pgid = args.control_pgid, args.sim_pgid
    if not ctrl_pgid or not sim_pgid:
        auto_ctrl, auto_sim = auto_discover()
        ctrl_pgid = ctrl_pgid or auto_ctrl
        sim_pgid = sim_pgid or auto_sim
    print(f'# cpu_monitor: control_pgid={ctrl_pgid} sim_pgid={sim_pgid} '
          f'interval={args.interval}s host_cores={NCPU}', flush=True)
    print('# units: process/controller/stack = % of one logical CPU; host = % of all CPUs',
          flush=True)
    sampler = CpuSampler(ctrl_pgid, sim_pgid)
    sampler.reset()
    start = time.monotonic()
    while True:
        time.sleep(args.interval)
        sample = sampler.sample()
        print(format_sample(sample), flush=True)
        if args.duration > 0 and time.monotonic() - start >= args.duration:
            break


if __name__ == '__main__':
    main()
