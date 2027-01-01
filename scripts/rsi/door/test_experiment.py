"""Scene contracts and negative tests for the wheel-arm evaluator."""

import os
import subprocess
from xml.etree import ElementTree as ET

import numpy as np
import pytest

from model import ARM, WHEELS, Case, description, scene
from validate import BUILD, held_out, read_trace, run, score


def test_door_has_only_passive_dynamics(tmp_path):
    file = tmp_path / 'scene.xml'
    scene(file)
    root = ET.parse(file)
    assert root.find('worldbody/body/freejoint') is not None
    assert root.find('equality') is None
    assert not any(m.get('joint') in {'lever', 'hinge'} for m in root.find('actuator'))
    assert all(m.get('forcerange') and m.get('ctrlrange') for m in root.find('actuator'))
    lever = root.find(".//body[@name='handle']")
    assert float(lever.find('joint').get('stiffness')) > 0.
    assert {'bolt', 'grip'} <= {g.get('name') for g in lever.findall('geom')}
    assert root.find("worldbody/geom[@name='keeper']") is not None
    assert len(root.findall('actuator/velocity')) == len(WHEELS)
    assert float(root.find('option').get('timestep')) == .002


def test_robot_description_claims_no_legs(tmp_path):
    urdf = tmp_path / 'robot.urdf.in'
    description(urdf)
    root = ET.parse(urdf)
    hardware = root.find('ros2_control/hardware/plugin').text
    assert hardware == 'ocs2_wheel_arm_controller/MujocoSystem'
    joints = root.findall('ros2_control/joint')
    assert {j.get('name') for j in joints} == {j.get('name') for j in root.findall('joint')
                                              if j.get('type') != 'fixed'}
    assert {(j.get('name'), c.get('name')) for j in joints for c in j.findall('command_interface')} == (
        {(w, 'velocity') for w in WHEELS} | {(a[0], 'position') for a in ARM})
    assert all(j.find('state_interface').get('name') == 'position' for j in joints)


def test_holdout_is_reproducible():
    cases = tuple(held_out())
    assert len(set(cases)) == len(cases) == 24
    assert cases == tuple(held_out())
    assert all(.89 <= c.height <= .97 and 8. <= c.mass <= 17. for c in cases)


def test_corrupt_trace_header(tmp_path):
    trace = tmp_path / 'trace.csv'
    trace.write_text('sim_s,phase,sim_s\n0,idle,0\n')
    with pytest.raises(ValueError, match='duplicate'):
        read_trace(trace)


def test_existing_trial_preserved(tmp_path):
    path = tmp_path / 'metrics.json'
    path.write_text('original result')
    with pytest.raises(FileExistsError):
        run(tmp_path, Case(), 'open')
    assert path.read_text() == 'original result'


@pytest.fixture(scope='module')
def completed(tmp_path_factory):
    if str(BUILD / 'install/lib') not in os.getenv('LD_LIBRARY_PATH', '').split(':'):
        pytest.skip('source scripts/wheel_arm_env.sh for the compiled checks')
    path = tmp_path_factory.mktemp('door') / 'nominal'
    result = run(path, Case(), 'open')
    assert result['passed'], result
    return path, read_trace(path / 'trace.csv')


@pytest.mark.parametrize('fault', [
    'wheel_stop', 'no_sustained_push', 'missing_mpc', 'clock', 'not_open', 'press_before_open',
    'unintended_contact', 'actuator_limit', 'servo_rate', 'no_wheel_motion', 'terminal_hold',
])
def test_success_flag_cannot_override_bad_data(completed, fault):
    _, original = completed
    rows = original.copy()
    if fault == 'wheel_stop':
        rows['cmd_FL_foot'][-1] = 1.
    elif fault == 'no_sustained_push':
        rows['force'][rows['phase'] == 'push'] = 0.
    elif fault == 'missing_mpc':
        rows['solve_ms'][np.flatnonzero(rows['solve_ms'])[3]] = 0.
    elif fault == 'clock':
        rows = rows[1:]
    elif fault == 'not_open':
        rows['door'][-1] = rows['q29'][-1] = 0.
    elif fault == 'press_before_open':
        rows['lever'][:] = rows['q30'][:] = 0.
    elif fault == 'unintended_contact':
        rows['collision'][1500] = 1.
    elif fault == 'actuator_limit':
        rows['effort_ratio'][1500] = 1.2
    elif fault == 'servo_rate':
        rows['cmd_arm_yaw'][1500] += .01
    elif fault == 'no_wheel_motion':
        rows['q10'][:] = 0.
    elif fault == 'terminal_hold':
        rows = rows[:-100]
    result = score(rows)
    assert not result['passed'] and fault in result['errors']


def test_nan_is_not_a_pass(completed):
    rows = completed[1].copy()
    rows['force'][1] = np.nan
    with pytest.raises(ValueError, match='non-finite'):
        score(rows)


def test_extra_door_motor_refused(tmp_path, completed):
    root = ET.parse(completed[0] / 'scene.xml')
    ET.SubElement(root.find('actuator'), 'motor', name='invalid', joint='hinge', forcerange='-1 1')
    path = tmp_path / 'bad.xml'
    root.write(path)
    exe = BUILD / 'install/lib/ocs2_wheel_arm_controller/door_trial'
    result = subprocess.run([exe, path, tmp_path / 'bad.csv', 'open'], timeout=5., capture_output=True)
    assert result.returncode == 2 and b'wrong motor count' in result.stderr
