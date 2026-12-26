# Executor CPU benchmark — single-threaded vs multi-threaded

- started: 2026-12-25T23:25:41.599875+00:00
- finished: 2026-12-25T23:29:19.843395+00:00
- host logical CPUs: 24
- trials per executor: 3; workload: 8s FIXEDSTAND + 8s TROTTING forward (ly=0.25), one sample per second
- units: process/controller/stack = % of one logical CPU; host = % of all CPUs
- same executable for both arms: repository-built `quadruped_control_node` (controller_manager 2.54.4 runner) with `--executor single|multi`

## Mean ± sample standard deviation per phase

| phase | metric | single (n) | multi (n) | single − multi | relative |
|---|---|---:|---:|---:|---:|
| stand | controller_cpu | 35.38 ± 1.84 (24) | 34.83 ± 2.14 (24) | +0.54 pp | +1.6% |
| stand | sim_cpu | 32.94 ± 1.70 (24) | 32.35 ± 1.60 (24) | +0.59 pp | +1.8% |
| stand | robot_state_cpu | 8.65 ± 0.99 (24) | 8.24 ± 0.69 (24) | +0.40 pp | +4.9% |
| stand | control_cpu | 44.02 ± 2.72 (24) | 43.08 ± 2.62 (24) | +0.95 pp | +2.2% |
| stand | stack_cpu | 76.96 ± 4.27 (24) | 75.43 ± 3.94 (24) | +1.53 pp | +2.0% |
| stand | host_cpu | 5.36 ± 3.48 (24) | 5.36 ± 4.29 (24) | +0.00 pp | +0.1% |
| trot | controller_cpu | 39.76 ± 1.99 (24) | 39.67 ± 1.95 (24) | +0.09 pp | +0.2% |
| trot | sim_cpu | 32.56 ± 1.44 (24) | 32.93 ± 1.67 (24) | -0.37 pp | -1.1% |
| trot | robot_state_cpu | 8.36 ± 0.92 (24) | 8.23 ± 0.75 (24) | +0.13 pp | +1.5% |
| trot | control_cpu | 48.12 ± 2.74 (24) | 47.90 ± 2.49 (24) | +0.21 pp | +0.4% |
| trot | stack_cpu | 80.68 ± 4.07 (24) | 80.83 ± 3.97 (24) | -0.15 pp | -0.2% |
| trot | host_cpu | 5.38 ± 3.11 (24) | 5.38 ± 4.24 (24) | +0.01 pp | +0.1% |

## Controller threads (median across samples)

| executor | controller threads (median / min / max) |
|---|---|
| single | 22 / 22 / 22 |
| multi | 45 / 45 / 45 |

## Per-second lines

See the per-trial `*_run*.log` files in this directory and `benchmark.log`.

