#!/usr/bin/env python3
"""Generate MuJoCo scenes with random fallen Go2 poses for the StandUp demo.

Each scene is a copy of the unitree_mujoco Go2 scene whose MjModel keyframe 0
(the stock "home" key) is replaced with a random fallen pose:

  * base position (x, y, z)            -- uniform
  * base orientation roll/pitch/yaw    -- roll 65..180 deg (random sign),
                                          pitch +-35 deg, yaw +-180 deg
  * 12 joint angles                    -- uniform in conservative ranges
                                          hip +-0.7, thigh 0..1.6, calf -2.2..-1.0

The same seed (``--seed + 101 * i``) always yields the same pose.  The three
public demo poses are produced by::

    python3 scripts/tools/gen_fallen_pose_scene.py \
        --seed 20261227 --count 3 --out build/fallen_pose_demo

Why a keyframe instead of joint ``ref`` attributes?  In MuJoCo a hinge joint's
actual angle is ``qpos - ref``; qpos0 is initialised to ``ref``, so putting the
desired angle in ``ref`` leaves the physical joint at zero (this bit us while
building the first version of this demo).  Unitree_mujoco starts with qpos0, so
changing the keyframe alone is not enough either: the demo runner loads key 0
through the simulator GUI ("Load key", via xdotool) before sending StandUp.

The base z is sampled from 0.32..0.48 m.  For a random orientation/joint pose
that penetrates the floor, pass ``--lift`` (metres) to raise the keyframe base;
the three documented demo seeds need no lift (verified with a MuJoCo contact
check: no penetration at key load; robot free-falls/settles during the 0.6 s
PASSIVE damping before stand_up starts).
"""
import argparse
import json
import math
import os
import random
import re
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
DEPS_ROOT = Path(os.environ.get('QUADRUPED_DEPS_ROOT', str(Path.home() / 'quadruped_deps')))
GO2_DIR = DEPS_ROOT / 'unitree_mujoco' / 'unitree_robots' / 'go2'
JOINT_ORDER = [
    'FL_hip_joint', 'FL_thigh_joint', 'FL_calf_joint',
    'FR_hip_joint', 'FR_thigh_joint', 'FR_calf_joint',
    'RL_hip_joint', 'RL_thigh_joint', 'RL_calf_joint',
    'RR_hip_joint', 'RR_thigh_joint', 'RR_calf_joint',
]


def quat_from_euler(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )


def make_pose(seed, index, lift):
    rng = random.Random(seed)
    # Consume one draw before roll to keep the RNG stream that produced the
    # documented v0.0.6 demo seeds (pose_00/01/02); do not "simplify" this
    # without regenerating / re-validating the demo.
    rng.uniform(0.0, 1.0)
    roll = math.radians(rng.choice([-1, 1]) * rng.uniform(65, 180))
    pitch = math.radians(rng.uniform(-35, 35))
    yaw = math.radians(rng.uniform(-180, 180))
    q = quat_from_euler(roll, pitch, yaw)
    x = rng.uniform(-0.25, 0.25)
    y = rng.uniform(-0.25, 0.25)
    z = rng.uniform(0.32, 0.48) + lift
    joints = {}
    for leg in ('FL', 'FR', 'RL', 'RR'):
        joints[f'{leg}_hip_joint'] = round(rng.uniform(-0.7, 0.7), 4)
        joints[f'{leg}_thigh_joint'] = round(rng.uniform(0.0, 1.6), 4)
        joints[f'{leg}_calf_joint'] = round(rng.uniform(-2.2, -1.0), 4)
    return {
        'index': index,
        'seed': seed,
        'mode': 'uniform',
        'base_xyz': [round(x, 4), round(y, 4), round(z, 4)],
        'base_quat_wxyz': [round(v, 6) for v in q],
        'roll_deg': round(math.degrees(roll), 2),
        'pitch_deg': round(math.degrees(pitch), 2),
        'yaw_deg': round(math.degrees(yaw), 2),
        'joints': joints,
    }


def build_scene(pose, out_root):
    if not GO2_DIR.is_dir():
        raise SystemExit(f'unitree_mujoco Go2 model dir not found: {GO2_DIR} '
                         f'(run scripts/setup_env.sh or set QUADRUPED_DEPS_ROOT)')
    d = out_root / f"pose_{pose['index']:02d}"
    d.mkdir(parents=True, exist_ok=True)
    go2 = (GO2_DIR / 'go2.xml').read_text()
    vals = list(pose['base_xyz']) + list(pose['base_quat_wxyz']) + [pose['joints'][j] for j in JOINT_ORDER]
    qpos = ' '.join(f'{v:.7f}' for v in vals)
    # Keep qpos0 (base standing at z=0.445, joints zero) intact: the scene
    # starts safe; the runner clicks "Load key" to apply the random keyframe.
    # Replacing only the stock home key qpos avoids touching joint `ref`.
    pat = re.compile(r'<key name="home" qpos="[^"]*"')
    if not pat.search(go2):
        raise SystemExit('unexpected go2.xml: keyframe "home" not found')
    go2 = pat.sub(f'<key name="home" qpos="{qpos}"', go2, count=1)
    (d / 'go2.xml').write_text(go2)
    (d / 'scene.xml').write_text((GO2_DIR / 'scene.xml').read_text())
    assets = d / 'assets'
    if not assets.exists():
        assets.symlink_to(GO2_DIR / 'assets', target_is_directory=True)
    (d / 'pose.json').write_text(json.dumps(pose, indent=2) + '\n')
    return d / 'scene.xml'


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--seed', type=int, default=20261227,
                    help='base RNG seed; pose i uses seed + 101*i (default 20261227 = v0.0.6 demo)')
    ap.add_argument('--count', type=int, default=3, help='number of random poses to generate')
    ap.add_argument('--out', default=str(REPO / 'build' / 'fallen_pose_demo'),
                    help='output directory (default: build/fallen_pose_demo)')
    ap.add_argument('--lift', type=float, default=0.0,
                    help='optional base-z lift in metres (use if a sampled pose penetrates the floor)')
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    for i in range(args.count):
        pose = make_pose(args.seed + i * 101, i, args.lift)
        scene = build_scene(pose, out)
        print(f"pose_{i:02d}: seed={pose['seed']} roll={pose['roll_deg']:+.2f} "
              f"pitch={pose['pitch_deg']:+.2f} yaw={pose['yaw_deg']:+.2f} "
              f"base_z={pose['base_xyz'][2]:.4f} -> {scene}")


if __name__ == '__main__':
    main()
