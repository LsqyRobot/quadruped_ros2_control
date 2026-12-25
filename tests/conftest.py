"""Pytest session setup for the v0.0.2 MuJoCo test suite."""
from __future__ import annotations

import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))


@pytest.fixture(scope='session')
def stack():
    """Start MuJoCo 4.2.0 + the ROS2 control stack once for the whole session."""
    from tests.harness import MujocoStack

    stack = MujocoStack()
    try:
        stack.start()
    except Exception as exc:  # noqa: BLE001 - surface the original failure clearly
        try:
            stack.stop()
        except Exception:
            pass
        pytest.fail(f'failed to start MuJoCo/ROS2 test stack: {exc}', pytrace=False)
    try:
        yield stack
    finally:
        stack.stop()
