"""Integration test for the real keyboard_input node using a pseudo-terminal.

It starts the already-running control stack in FIXEDSTAND, runs the keyboard
node under `script` (a PTY), types the documented startup/walk sequence and
checks FSM transitions plus the resulting base displacement. This exercises the
exact node that a user runs from `scripts/run_keyboard.sh`.
"""
from __future__ import annotations

import os
import shutil
import subprocess
import time
from pathlib import Path

import pytest

from tests.harness import JOINT_ORDER, MujocoStack, normalize_angle
from tests.test_mujoco_e2e import (
    _assert_stand,
    _assert_upright,
    _body_displacement,
    _with_odom,
)

pytestmark = pytest.mark.integration

REPO_ROOT = Path(__file__).resolve().parents[1]


def _send(proc, keys: str, gap: float = 0.05):
    proc.stdin.write(keys.encode())
    proc.stdin.flush()
    time.sleep(gap)


def test_10_keyboard_input_teleop(stack: MujocoStack):
    if shutil.which('script') is None:
        pytest.skip('`script` (util-linux) is required for the keyboard PTY test')
    stack.ensure_fixed_stand()
    before = stack.odometry(0.7)
    snap0 = stack.snapshot()
    before_transitions = len(stack.transitions())
    typescript = stack.artifacts / 'keyboard.typescript'

    cmd = ['script', '-q', '-e', '-c', 'bash scripts/run_keyboard.sh', str(typescript)]
    proc = subprocess.Popen(
        cmd, cwd=str(REPO_ROOT), stdin=subprocess.PIPE,
        stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT,
        env=os.environ.copy())
    assert proc.stdin is not None
    try:
        time.sleep(5.0)             # keyboard node startup + DDS discovery
        _send(proc, '2')
        time.sleep(3.0)             # FIXEDSTAND -> FIXEDDOWN (and settle)
        _send(proc, '2')
        time.sleep(3.0)             # FIXEDDOWN -> FIXEDSTAND
        _send(proc, '4')
        time.sleep(1.0)             # FIXEDSTAND -> TROTTING
        for _ in range(10):         # W x 10 -> ly = 0.5
            _send(proc, 'w', 0.10)
        time.sleep(2.5)             # forward trot
        _send(proc, ' ')
        time.sleep(0.8)             # zero velocity
        _send(proc, '2')
        time.sleep(2.8)             # TROTTING -> FIXEDSTAND
        _send(proc, '\x03', 0.2)    # Ctrl-C to keyboard node
        try:
            proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            proc.terminate()
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=5)
    finally:
        try:
            proc.stdin.close()
        except Exception:
            pass

    assert proc.returncode == 0, f'keyboard node exited with rc={proc.returncode}'
    assert stack.state() == 'fixed stand', f'state after keyboard teleop: {stack.state()}'
    after = stack.odometry(0.8)
    snap = stack.snapshot()
    dxb, dyb = _body_displacement(before, after, snap0['yaw'])
    assert dxb > 0.12, f'keyboard forward trot displacement dx_body={dxb:+.3f} m'
    assert abs(dyb) < 0.25, f'keyboard forward drift dy_body={dyb:+.3f} m'
    _assert_upright(snap, 'keyboard teleop end')
    _assert_stand(stack, 'keyboard teleop end')

    expected = [('fixed stand', 'fixed down'), ('fixed down', 'fixed stand'),
                ('fixed stand', 'trotting'), ('trotting', 'fixed stand')]
    transitions = stack.transitions()[before_transitions:]
    assert transitions == expected, f'unexpected keyboard transitions: {transitions}'
    assert 'Keyboard input node started.' in typescript.read_text(encoding='utf-8', errors='replace')
