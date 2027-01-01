"""Scene contracts and negative tests for the wheel-arm evaluator."""

import os
import struct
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


def test_arm_covers_are_display_only(tmp_path):
    scene(tmp_path / 'door.xml')
    physics = ET.parse(tmp_path / 'door.xml')
    assert not (tmp_path / 'arm_meshes').exists()
    assert physics.find('asset/mesh') is None
    scene(tmp_path / 'view.xml', meshes=True)
    display = ET.parse(tmp_path / 'view.xml')
    for key in ('actuator', 'contact', 'keyframe'):
        assert ET.tostring(physics.find(key)) == ET.tostring(display.find(key))
    for name in ['mount'] + [j[0] for j in ARM]:
        path = f".//body[@name='{name}']"
        old = physics.find(path)
        new = display.find(path)
        assert new.attrib == old.attrib
        assert [j.attrib for j in new.findall('joint')] == [j.attrib for j in old.findall('joint')]
        shapes = [g for g in new.findall('geom') if not g.get('mesh')]
        assert all(g.get('group') == '3' for g in shapes)
        assert [dict(g.attrib, group='3') for g in old.findall('geom')] == [g.attrib for g in shapes]
    covers = [g for g in display.iter('geom') if g.get('mesh', '').startswith('cover_')]
    assert covers and all([g.get(k) for k in ('group', 'contype', 'conaffinity', 'mass')]
                          == ['2', '0', '0', '0'] for g in covers)


def test_matching_arm_meshes_in_mujoco_and_urdf(tmp_path):
    from arm_visual import TRIANGLE

    scene(tmp_path / 'view.xml', meshes=True)
    description(tmp_path / 'robot.urdf.in')
    display = ET.parse(tmp_path / 'view.xml')
    robot = ET.parse(tmp_path / 'robot.urdf.in')
    prefix = 'package://ocs2_wheel_arm_controller/config/'
    for body in ['base_link'] + [j[0] for j in ARM]:
        link = body if body == 'base_link' else body + '_link'
        meshes = robot.findall(f"link[@name='{link}']/visual/geometry/mesh")
        paths = {m.get('filename')[len(prefix):] for m in meshes if m.get('filename').startswith(prefix)}
        names = {g.get('mesh') for g in display.findall(f".//body[@name='{body}']/geom")
                 if g.get('mesh', '').startswith('cover_')}
        assert paths and paths == {display.find(f"asset/mesh[@name='{n}']").get('file') for n in names}
        for path in paths:
            data = (tmp_path / path).read_bytes()
            count, = struct.unpack_from('<I', data, 80)
            assert count and len(data) == 84 + count * 50
            triangles = np.frombuffer(data, dtype=TRIANGLE, offset=84)
            assert np.max(np.abs(triangles['vertices'])) < .5
            assert np.allclose(np.linalg.norm(triangles['normal'], axis=1), 1.)


def test_visible_tool_faces_match_collision_boxes(tmp_path):
    """The lower pad presses down. The vertical pad pushes in the wrist's +X direction."""
    from arm_visual import TRIANGLE

    scene(tmp_path / 'physics.xml')
    scene(tmp_path / 'view.xml', meshes=True)
    wrist = ET.parse(tmp_path / 'physics.xml').find(".//body[@name='wrist_roll']")
    vertices = np.fromfile(tmp_path / 'arm_meshes/wrist_roll_turquoise.stl',
                           dtype=TRIANGLE, offset=84)['vertices'].reshape(-1, 3)
    inside = np.zeros(len(vertices), dtype=bool)
    for name, axis, direction in [('finger', 2, -1.), ('palm', 0, 1.)]:
        geom = wrist.find(f"geom[@name='{name}']")
        center = np.fromstring(geom.get('pos'), sep=' ')
        half_size = np.fromstring(geom.get('size'), sep=' ')
        in_box = np.all(np.abs(vertices - center) <= half_size + 1.e-7, axis=1)
        inside |= in_box
        face = center[axis] + direction * half_size[axis]
        touching = vertices[in_box & np.isclose(vertices[:, axis], face, rtol=0., atol=1.e-7)]
        # The grip can touch either outer edge, including the corners.
        assert len(touching) and np.ptp(touching[:, 1]) == pytest.approx(2 * half_size[1])
        tip_axis = 0 if name == 'finger' else 2
        tip = center[tip_axis] - direction * half_size[tip_axis]
        corners = touching[np.isclose(touching[:, tip_axis], tip, rtol=0., atol=1.e-7)]
        assert len(corners) and np.ptp(corners[:, 1]) == pytest.approx(2 * half_size[1])
    assert inside.all()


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


def test_video_rejects_a_different_scene_or_experiment(tmp_path, completed):
    pytest.importorskip('PIL.Image')
    from film import load_trial

    trial, original = completed
    rows, _ = load_trial(trial, 'open')
    assert np.array_equal(rows, original)
    with pytest.raises(ValueError, match='invalid trial'):
        load_trial(trial, 'push_only')
    for name in ('run.json', 'trace.csv'):
        (tmp_path / name).write_bytes((trial / name).read_bytes())
    scene(tmp_path / 'scene.xml', Case(blocked=True))
    with pytest.raises(ValueError, match='invalid trial'):
        load_trial(tmp_path, 'open')


def test_extra_door_motor_refused(tmp_path, completed):
    root = ET.parse(completed[0] / 'scene.xml')
    ET.SubElement(root.find('actuator'), 'motor', name='invalid', joint='hinge', forcerange='-1 1')
    path = tmp_path / 'bad.xml'
    root.write(path)
    exe = BUILD / 'install/lib/ocs2_wheel_arm_controller/door_trial'
    result = subprocess.run([exe, path, tmp_path / 'bad.csv', 'open'], timeout=5., capture_output=True)
    assert result.returncode == 2 and b'wrong motor count' in result.stderr
