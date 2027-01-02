"""Independent rigid-body rollout of the fixed-base reference in Webots R2025a."""

import os
from pathlib import Path
import signal
import subprocess
import time
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from assets import LAB
from motion import HOME


def values(v):
    return ' '.join(f'{x:.15g}' for x in v)


def vector(element, key):
    return np.fromstring(element.get(key), sep=' ')


def axis_angle(matrix):
    axis = Rotation.from_matrix(matrix).as_rotvec()
    angle = np.linalg.norm(axis)
    return values([*axis/angle, angle]) if angle > 1.e-10 else '0 0 1 0'


def transform(node):
    return vector(node, 'pos'), Rotation.from_quat(np.roll(vector(node, 'quat'), -1)).as_matrix()


def world(robot, output):
    """Use the same link parameters, no MuJoCo runtime or state during Webots integration."""
    folder = LAB / 'models' / robot
    xml = ET.parse(folder / 'scene.xml')
    meshes = {m.get('name'): os.path.relpath(folder / m.get('file'), output.parent)
              for m in xml.findall('asset/mesh')}
    q = np.deg2rad(HOME[robot])

    def shape(node):
        geometry = node.find('geom')
        if geometry is None:
            return ''
        p, r = transform(geometry)
        path = meshes[geometry.get('mesh')]
        return (f'Pose {{ translation {values(p)} rotation {axis_angle(r)} '
                f'children [ Shape {{ geometry Mesh {{ url [ "{path}" ] }} }} ] }}')

    def child(node, i, offset, rotation):
        if node is None:
            return f'DEF ARM_TCP Solid {{ name "tool0" translation {values(offset)} rotation {axis_angle(rotation)} }}'
        p, r = transform(node)
        p, r = offset + rotation @ p, rotation @ r
        joint = node.find('joint')
        if joint is None:
            return child(node.find('body'), i, p, r)
        name = joint.get('name')
        axis = vector(joint, 'axis')
        initial = r @ Rotation.from_rotvec(axis*q[i]).as_matrix()
        inertial = node.find('inertial')
        # ODE has no joint armature. Approximate it by an isotropic addition to link inertia.
        moment = vector(inertial, 'fullinertia')
        moment[:3] += float(joint.get('armature'))
        motor = xml.find(f"actuator/motor[@name='{name}']")
        torque = vector(motor, 'ctrlrange')[1]
        nested = child(node.find('body'), i+1, np.zeros(3), np.eye(3))
        return f"""
HingeJoint {{
  jointParameters HingeJointParameters {{
    position {q[i]} anchor {values(p)} axis {values(r @ axis)} dampingConstant {joint.get('damping')}
  }}
  device [
    RotationalMotor {{ name "{name}" maxVelocity 10 maxTorque {torque} sound "" }}
    PositionSensor {{ name "read_{name}" }}
  ]
  endPoint Solid {{
    name "{node.get('name')}" translation {values(p)} rotation {axis_angle(initial)}
    children [ {shape(node)} {nested} ]
    boundingObject Pose {{ translation {inertial.get('pos')} children [ Sphere {{ radius 0.022 }} ] }}
    physics Physics {{
      density -1 mass {inertial.get('mass')} centerOfMass [ {inertial.get('pos')} ]
      inertiaMatrix [ {values(moment[:3])}, {values(moment[3:])} ]
    }}
  }}
}}"""

    start = xml.find('worldbody/body/body')
    content = child(start, 0, np.zeros(3), np.eye(3))
    output.write_text(f"""#VRML_SIM R2025a utf8
WorldInfo {{ basicTimeStep 2 gravity 9.81 CFM 0.00000001 ERP 0.2 }}
Viewpoint {{ position 1.2 -1.3 1.1 orientation 0.55 0.25 0.79 1.46 }}
Background {{ skyColor [0.78 0.84 0.90] }}
DirectionalLight {{ direction 0.4 0.5 -1 }}
Solid {{ name "bench" translation 0 0 -0.05 boundingObject Box {{ size 4 4 0.1 }} }}
Robot {{
  name "industrial_arm" controller "<extern>" supervisor TRUE
  children [ {content} ]
}}
""", encoding='utf8')


def execute(robot, folder):
    home = Path(os.getenv('WEBOTS_HOME', '/usr/local/webots'))
    if not all((home / name).is_file() for name in ('webots', 'webots-controller')):
        raise RuntimeError('WEBOTS_HOME 应指向 Webots R2025a')
    folder = folder.resolve()
    (folder / 'worlds').mkdir(parents=True)
    file = folder / 'worlds' / (robot + '.wbt')
    world(robot, file)
    port = int(os.getenv('ARM_WEBOTS_PORT', '18752'))
    arg = f'--port={port}'
    env = dict(os.environ, WEBOTS_HOME=str(home))
    server = [str(home/'webots'), '--batch', '--no-rendering', '--minimize', '--mode=fast',
              arg, '--stdout', '--stderr', str(file)]
    client = [str(home/'webots-controller'), '--protocol=ipc', arg, '--robot-name=industrial_arm',
              str(Path(__file__).with_name('webots_control.py').resolve()), robot, str(folder)]
    log = folder / 'webots.log'
    report = folder / 'controller.log'
    with log.open('w') as stdout, report.open('w') as control_log:
        process = subprocess.Popen(server, env=env, start_new_session=True, stdout=stdout, stderr=subprocess.STDOUT)
        try:
            end = time.monotonic()+35
            while f"port {port} targeting robot named 'industrial_arm'" not in log.read_text(errors='replace'):
                if process.poll() is not None or time.monotonic() > end:
                    raise RuntimeError(f'Webots 未就绪，请查看 {log}')
                time.sleep(.1)
            code = subprocess.run(client, stdout=control_log, stderr=subprocess.STDOUT, timeout=120, env=env)
            if code.returncode or not (folder/'metrics.json').exists():
                raise RuntimeError(f'Webots 验证失败，请查看 {report}')
            process.wait(timeout=12)
            print(robot, (folder/'metrics.json').read_text(), flush=True)
        finally:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGTERM)
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
