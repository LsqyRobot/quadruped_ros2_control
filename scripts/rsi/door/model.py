"""Generate the independent AS2-W + six-axis tool and a mechanically latched door."""

import math
from dataclasses import dataclass
from pathlib import Path
from xml.etree import ElementTree as ET

ROOT = Path(__file__).resolve().parents[3]
ROBOT = ROOT / 'descriptions/unitree/as2w_description'
ARM = (  # name, local origin, axis, limits, initial angle, servo kp, kv, torque
    ('arm_yaw', (.065, 0, .205), (0, 0, 1), (-1.8, 1.8), 0, 650, 32, 35),
    ('shoulder', (0, 0, 0), (0, -1, 0), (-.5, 2.5), 1.5, 800, 40, 45),
    ('elbow', (.4, 0, 0), (0, -1, 0), (-2.7, -.15), -2., 650, 24, 35),
    ('wrist_pitch', (.37, 0, 0), (0, -1, 0), (-2.4, 2.4), .5, 210, 5, 12),
    ('wrist_yaw', (0, 0, 0), (0, 0, 1), (-2.1, 2.1), 0, 160, 4, 10),
    ('wrist_roll', (0, 0, 0), (1, 0, 0), (-2.8, 2.8), 0, 100, 3, 8),
)
ARM_SPEED = (1.2, 1.2, 1.5, 1.5, 1.6, 1.6)
WHEELS = ('FL_foot', 'FR_foot', 'RL_foot', 'RR_foot')
STANCE = {'hip': 0., 'thigh': .74, 'calf': -1.48}
RADIUS = .086
HEIGHT = .424 * math.cos(STANCE['thigh']) + RADIUS
HINGE_Y = .68
INK = (.10, .15, .20, 1)
IVORY = (.72, .78, .82, 1)
GOLD = (.98, .53, .095, 1)
TEAL = (.06, .42, .42, 1)


@dataclass(frozen=True)
class Case:
    x: float = 0.
    y: float = 0.
    yaw: float = 0.
    distance: float = 1.6
    height: float = .93
    mass: float = 12.
    damping: float = 2.8
    friction: float = .45
    spring: float = 1.6
    grip: float = .95
    blocked: bool = False
    missing: bool = False


def fmt(v):
    if isinstance(v, (tuple, list)):
        return ' '.join(map(fmt, v))
    return f'{v:.10g}' if isinstance(v, float) else str(v)


def add(parent, tag, **attrs):
    return ET.SubElement(parent, tag, {key: fmt(v) for key, v in attrs.items()})


def geom(body, name, kind, size, color, **attrs):
    return add(body, 'geom', type=kind, size=size, name=name, rgba=color, **attrs)


def decorative(body, name, kind, size, color, **attrs):
    return geom(body, name, kind, size, color, contype=0, conaffinity=0, mass=0, **attrs)


def chassis(world, assets, actuators, case, meshes):
    """Carry over the actual joint tree, axes, masses, tensors and effort limits."""
    urdf = ET.parse(ROBOT / 'as2w.urdf')
    bodies = {}
    home = [case.x, case.y, HEIGHT + .001, math.cos(case.yaw / 2), 0, 0, math.sin(case.yaw / 2)]
    base = add(world, 'body', name='base_link', pos=home[:3], quat=home[3:7])
    add(base, 'freejoint', name='floating_base')
    bodies['base_link'] = base
    for joint in urdf.findall('joint'):
        name = joint.get('name')
        parent = bodies[joint.find('parent').get('link')]
        origin = joint.find('origin')
        b = add(parent, 'body', name=name, pos=origin.get('xyz'), euler=origin.get('rpy'))
        bodies[name] = b
        if joint.get('type') == 'fixed':
            continue
        limits = joint.find('limit')
        effort = float(limits.get('effort'))
        axis = joint.find('axis').get('xyz')
        servo = dict(name=name, joint=name, forcerange=(-effort, effort))
        if name in WHEELS:
            add(b, 'joint', name=name, axis=axis, armature=.002)
            add(actuators, 'velocity', kv=4., ctrlrange=(-7, 7), **servo)
            home.append(0.)
        else:
            bounds = (limits.get('lower'), limits.get('upper'))
            add(b, 'joint', name=name, axis=axis, range=bounds, armature=.025)
            add(actuators, 'position', kp=1800, kv=35, ctrlrange=bounds, **servo)
            home.append(STANCE[name.split('_')[1]])

    for link in urdf.findall('link'):
        name = link.get('name')
        b = bodies[name]
        inertia = link.find('inertial/inertia')
        center = link.find('inertial/origin').get('xyz')
        full = [inertia.get('i' + key) for key in ('xx', 'yy', 'zz', 'xy', 'xz', 'yz')]
        add(b, 'inertial', pos=center, mass=link.find('inertial/mass').get('value'), fullinertia=full)
        if meshes:
            mesh = link.find('visual/geometry/mesh').get('filename')
            add(assets, 'mesh', name=name, file=ROBOT / mesh)
            color = IVORY if name.endswith(('thigh', 'hip')) or name == 'base_link' else INK
            add(b, 'geom', type='mesh', mesh=name, rgba=color, contype=0, conaffinity=0, group=2)
        # Small convex collision hulls. Separate adjacent motor housings are merged.
        params = dict(contype=1, conaffinity=2 | 4 | 8, group=3 if meshes else 0)
        color = (0, 0, 0, 0) if meshes else INK
        if name == 'base_link':
            geom(b, name, 'box', (.251, .093, .067), color, pos=(.065, 0, .005), **params)
        elif name in WHEELS:
            geom(b, name, 'cylinder', (RADIUS, .023), color, pos=center, euler=(math.pi / 2, 0, 0),
                 friction=(case.grip, .003, .0002), priority=1, **params)
        elif name.endswith(('thigh', 'calf')):
            geom(b, name, 'capsule', .027, color, fromto=(0, 0, 0, 0, 0, -.212), **params)
        elif name.endswith('hip'):
            geom(b, name, 'sphere', .04, color, **params)
        elif name == 'JT128':
            geom(b, name, 'sphere', .043, color, **params)
    return base, home


def arm(base, actuators, home):
    # Custom research arm. The distal contact pad has an inverted L cross section.
    arm_contacts = dict(contype=2, conaffinity=1 | 2 | 4 | 8)
    mount = add(base, 'body', name='mount')
    geom(mount, 'pedestal', 'cylinder', (.065, .046), INK, pos=(.065, 0, .116),
         mass=.48, contype=1, conaffinity=4 | 8)
    b = base
    for i, (name, offset, axis, bounds, rest, kp, kv, torque) in enumerate(ARM):
        b = add(b, 'body', name=name, pos=offset)
        add(b, 'joint', name=name, axis=axis, range=bounds, armature=.012 if i < 3 else .004)
        add(actuators, 'position', name=name, joint=name, kp=kp, kv=kv,
            ctrlrange=bounds, forcerange=(-torque, torque))
        home.append(rest)
        if i in (1, 2):
            span = .40 if i == 1 else .37
            geom(b, f'link{i}', 'capsule', .033, IVORY, fromto=(0, 0, 0, span, 0, 0), mass=.9 if i == 1 else .62, **arm_contacts)
            decorative(b, f'stripe{i}', 'box', (span * .28, .034, .009), TEAL, pos=(span / 2, 0, 0))
            decorative(b, f'motor{i}', 'cylinder', (.047, .047), INK, euler=(math.pi / 2, 0, 0))
            decorative(b, f'cap{i}', 'cylinder', (.032, .049), GOLD, euler=(math.pi / 2, 0, 0))
        elif i == 5:
            geom(b, 'wrist', 'capsule', .023, INK, fromto=(0, 0, 0, .087, 0, -.015), mass=.18, **arm_contacts)
            geom(b, 'finger', 'box', (.046, .027, .012), IVORY, pos=(.144, 0, -.04), mass=.06, **arm_contacts)
            geom(b, 'palm', 'box', (.012, .027, .045), (.065, .72, .72, 1), pos=(.102, 0, -.059), mass=.05, **arm_contacts)
            add(b, 'site', name='tool', pos=(.155, 0, -.04), size=.002, rgba=(0, 0, 0, 0))
        else:
            geom(b, name, 'sphere', .04 if i == 0 else .032, TEAL, mass=.22 if i == 0 else .12, **arm_contacts)


def arm_display(path, assets, base):
    """Attach covers to the actual joints in the render-only scene."""
    from arm_visual import FINISH, export_arm

    for finish, (rgba, specular, shine) in FINISH.items():
        add(assets, 'material', name='arm_' + finish, rgba=rgba, specular=specular, shininess=shine)
    bodies = {b.get('name'): b for b in base.iter('body')}
    for name in ['mount'] + [joint[0] for joint in ARM]:
        for shape in bodies[name].findall('geom'):
            shape.set('group', '3')
    for name, finish, file in export_arm(Path(path).parent / 'arm_meshes', ARM):
        mesh = 'cover_' + name + '_' + finish
        add(assets, 'mesh', name=mesh, file='arm_meshes/' + file, inertia='convex')
        add(bodies[name], 'geom', type='mesh', mesh=mesh, material='arm_' + finish,
            contype=0, conaffinity=0, group=2, mass=0)


def door(world, case):
    """Passive bolt on the same rigid body as the handle. No release event or equality."""
    x, y, z = case.distance, HINGE_Y, case.height
    wall = (.69, .74, .76, 1)
    for index, dy in enumerate((.064, -1.095)):
        # Casing leaves an opening for the moving bolt and its keeper.
        for side, (lo, hi) in enumerate(((0, z - .13), (z + .18, 2.10))):
            geom(world, f'post{index}_{side}', 'box', (.065, .039, (hi - lo) / 2), wall, pos=(x, y + dy, (hi + lo) / 2))
    geom(world, 'hinge_jamb', 'box', (.065, .039, .155), wall, pos=(x, y + .064, z + .025))
    geom(world, 'strike_jamb', 'box', (.065, .025, 1.05), wall, pos=(x, y - 1.154, 1.05))
    geom(world, 'strike_mount', 'box', (.016, .012, .070), INK, pos=(x + .030, y - 1.125, z))
    for i, h in enumerate((.28, 1.75)):
        decorative(world, f'hinge_plate{i}', 'box', (.014, .024, .048), INK, pos=(x, y + .019, h))
    geom(world, 'lintel', 'box', (.065, .61, .044), wall, pos=(x, y - .52, 2.14))
    geom(world, 'keeper', 'box', (.016, .032, .070 if not case.blocked else .17), INK, pos=(x + .030, y - 1.082, z))
    leaf = add(world, 'body', name='door', pos=(x, y, 0))
    add(leaf, 'joint', name='hinge', axis=(0, 0, 1), range=(0, 1.55), damping=case.damping, frictionloss=case.friction)
    geom(leaf, 'leaf', 'box', (.020, .517, 1.025), (.105, .395, .43, 1), pos=(0, -.52, 1.041), mass=case.mass)
    for i, h in enumerate((.4, 1.54)):
        decorative(leaf, f'panel{i}', 'box', (.002, .326, .29 if i == 0 else .339),
                   (.12, .48, .48, 1), pos=(-.021, -.52, h))
    decorative(leaf, 'hinge_pin', 'cylinder', (.014, 1.035), INK, pos=(0, 0, 1.045))
    geom(leaf, 'rose', 'cylinder', (.04, .033), INK, pos=(-.045, -.82, z), euler=(0, math.pi / 2, 0), mass=.12)
    lever = add(leaf, 'body', name='handle', pos=(0, -.82, z))
    add(lever, 'joint', name='lever', axis=(-1, 0, 0), range=(0, .61), stiffness=case.spring,
        damping=.12, armature=.004)
    geom(lever, 'bolt', 'box', (.010, .142, .010), GOLD, pos=(0, -.142, 0), mass=.07)
    geom(lever, 'spindle', 'cylinder', (.019, .051), INK, pos=(-.051, 0, 0), euler=(0, math.pi / 2, 0), mass=.045)
    if not case.missing:
        geom(lever, 'grip', 'capsule', .017, GOLD, fromto=(-.102, 0, 0, -.102, .202, 0),
             mass=.075, friction=(.6, .002, .0001))


def scene(path, case=Case(), meshes=False):
    root = ET.Element('mujoco', model='AS2-W mobile manipulator')
    add(root, 'compiler', angle='radian', eulerseq='XYZ', autolimits='true')
    add(root, 'option', timestep=.002, integrator='implicitfast', cone='elliptic', iterations=60, impratio=5)
    default = add(root, 'default')
    add(default, 'geom', solref=(.008, 1), solimp=(.95, .99, .001), friction=(.65, .004, .0002),
        contype=4, conaffinity=15)
    add(default, 'joint', solreflimit=(.006, 1))
    visual = add(root, 'visual')
    add(visual, 'global', offwidth=1280, offheight=720, azimuth=129, elevation=-17)
    add(visual, 'headlight', ambient=(.40, .42, .46), diffuse=(.36, .36, .36), specular=(.09, .09, .09))
    assets = add(root, 'asset')
    add(assets, 'texture', type='skybox', builtin='gradient', rgb1=(.46, .61, .71), rgb2=(.94, .95, .95), width=256, height=1024)
    add(assets, 'texture', type='2d', name='tile', builtin='checker', rgb1=(.63, .68, .73), rgb2=(.59, .64, .69), width=256, height=256)
    add(assets, 'material', name='floor', texture='tile', texrepeat=(2, 2), texuniform='true')
    world = add(root, 'worldbody')
    add(world, 'light', pos=(-.5, -.8, 4), dir=(.55, .32, -1), type='directional', diffuse=(.51, .49, .46), specular=(.13, .13, .13))
    add(world, 'geom', name='floor', type='plane', pos=(0, 0, 0), size=(0, 0, .05), material='floor', contype=8)
    actuators = add(root, 'actuator')
    base, home = chassis(world, assets, actuators, case, meshes)
    arm(base, actuators, home)
    if meshes:
        arm_display(path, assets, base)
    door(world, case)
    # Adjacent collinear wrist housings share one physical pivot.
    contacts = add(root, 'contact')
    for first, second in (('elbow', 'wrist_yaw'), ('elbow', 'wrist_roll'), ('wrist_pitch', 'wrist_roll')):
        add(contacts, 'exclude', body1=first, body2=second)
    add(add(root, 'keyframe'), 'key', name='home', qpos=home + [0., 0.],
        ctrl=[0. if actuator.tag == 'velocity' else q for actuator, q in zip(actuators, home[7:])])
    ET.indent(root)
    ET.ElementTree(root).write(path, encoding='utf-8')


def description(path):
    """URDF for ros2_control. The simulated mechanics live in the MJCF, including the door."""
    from arm_visual import FINISH, export_arm

    root = ET.parse(ROBOT / 'as2w.urdf').getroot()
    # KDL cannot carry the inertia of a root link. Use a massless TF root.
    add(root, 'link', name='base')
    fixed = add(root, 'joint', name='base_to_trunk', type='fixed')
    add(fixed, 'parent', link='base')
    add(fixed, 'child', link='base_link')
    for mesh in root.iter('mesh'):
        mesh.set('filename', (ROBOT / mesh.get('filename')).as_uri())
    parent = 'base_link'
    for i, (name, offset, axis, bounds, _, _, _, torque) in enumerate(ARM):
        child = name + '_link'
        add(root, 'link', name=child)
        joint = add(root, 'joint', name=name, type='revolute')
        add(joint, 'parent', link=parent)
        add(joint, 'child', link=child)
        add(joint, 'origin', xyz=offset)
        add(joint, 'axis', xyz=axis)
        add(joint, 'limit', lower=bounds[0], upper=bounds[1], effort=torque,
            velocity=ARM_SPEED[i])
        parent = child

    for name, finish, file in export_arm(Path(path).parent / 'arm_meshes', ARM):
        link = name if name == 'base_link' else name + '_link'
        visual = add(root.find(f"link[@name='{link}']"), 'visual')
        add(add(visual, 'geometry'), 'mesh',
            filename='package://ocs2_wheel_arm_controller/config/arm_meshes/' + file)
        add(add(visual, 'material', name=name + '_' + finish), 'color', rgba=FINISH[finish][0])

    control = add(root, 'ros2_control', name='WheelArmSim', type='system')
    hardware = add(control, 'hardware')
    add(hardware, 'plugin').text = 'ocs2_wheel_arm_controller/MujocoSystem'
    add(hardware, 'param', name='scene_path').text = '@DOOR_SCENE@'
    for joint in root.findall('joint'):
        if joint.get('type') == 'fixed':
            continue
        name = joint.get('name')
        entry = add(control, 'joint', name=name)
        if name in WHEELS:
            add(entry, 'command_interface', name='velocity')
        elif name in {a[0] for a in ARM}:
            add(entry, 'command_interface', name='position')
        add(entry, 'state_interface', name='position')
    sensor = add(control, 'sensor', name='scene')
    for field in ('time', 'base_x', 'base_y', 'base_yaw', 'base_z', 'pitch', 'roll', 'speed',
                  'door', 'lever', 'force', 'collision', 'hinge_x', 'hinge_y', 'handle_z'):
        add(sensor, 'state_interface', name=field)
    ET.indent(root)
    ET.ElementTree(root).write(path, encoding='utf-8')


if __name__ == '__main__':
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--turn-scenes', action='store_true', help='generate friction sweep for gtest')
    options = parser.parse_args()
    options.output.mkdir(parents=True, exist_ok=True)
    if options.turn_scenes:
        for grip in range(75, 111):
            scene(options.output / f'{grip}.xml', Case(grip=grip / 100.))
    else:
        description(options.output / 'robot.urdf.in')
        scene(options.output / 'door.xml')
