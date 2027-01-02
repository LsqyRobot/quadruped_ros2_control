"""Convert the verified six-axis URDFs to separate dynamics and display scenes."""

import os
import struct
import zipfile
from io import BytesIO
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from assets import LAB, ROBOTS, prepare, save_bytes

# The ROS-Industrial IRB 120 model specifies effort=0 on all six joints.
# These are experiment settings in Nm, not ABB ratings. Never patch the URDF.
ABB_SIM_EFFORT = (65., 65., 40., 12., 10., 7.)
ARMATURE = (.045, .05, .035, .01, .009, .006)
TRIANGLE = np.dtype([('normal', '<f4', 3), ('v', '<f4', (3, 3)), ('flags', '<u2')])


def fmt(x):
    if isinstance(x, (np.ndarray, tuple, list)):
        return ' '.join(fmt(i) for i in x)
    return f'{x:.14g}' if isinstance(x, float) else str(x)


def add(node, tag, **kwargs):
    return ET.SubElement(node, tag, {k: fmt(v) for k, v in kwargs.items()})


def xyz(element, field='xyz'):
    if element is None:
        return np.zeros(3)
    return np.fromstring(element.get(field, '0 0 0'), sep=' ')


def origin(element):
    ref = element.find('origin')
    q = Rotation.from_euler('xyz', xyz(ref, 'rpy')).as_quat()
    return dict(pos=xyz(ref), quat=np.roll(q, 1))


def chain(robot):
    incoming = {joint.find('child').get('link'): joint for joint in robot.findall('joint')}
    link = 'tool0'
    result = []
    while link != 'base_link':
        if link not in incoming or len(result) >= len(incoming):
            raise ValueError('missing tool path')
        joint = incoming[link]
        if joint.get('type') not in ('fixed', 'revolute'):
            raise ValueError('unexpected joint type')
        result.append((joint, robot.find(f"link[@name='{link}']")))
        link = joint.find('parent').get('link')
    if sum(j.get('type') == 'revolute' for j, _ in result) != 6:
        raise ValueError('expected six revolute joints')
    return list(reversed(result))


def inertial(body, link):
    inert = link.find('inertial')
    if inert is None:
        return
    inertia = inert.find('inertia')
    i = np.array([[float(inertia.get('i' + min(a, b) + max(a, b))) for a in 'xyz'] for b in 'xyz'])
    frame = inert.find('origin')
    r = Rotation.from_euler('xyz', xyz(frame, 'rpy')).as_matrix()
    i = r @ i @ r.T
    add(body, 'inertial', mass=inert.find('mass').get('value'), pos=xyz(frame),
        fullinertia=[i[0, 0], i[1, 1], i[2, 2], i[0, 1], i[0, 2], i[1, 2]])


def write_stl(path, triangles):
    vertices = triangles.astype('<f4')
    normal = np.cross(vertices[:, 1] - vertices[:, 0], vertices[:, 2] - vertices[:, 0])
    length = np.linalg.norm(normal, axis=1)
    use = length > 1.e-13
    facets = np.zeros(use.sum(), dtype=TRIANGLE)
    if not len(facets) or not np.isfinite(vertices).all():
        raise ValueError(f'invalid triangles in {path}')
    facets['v'] = vertices[use]
    facets['normal'] = normal[use] / length[use, None]
    save_bytes(path, struct.pack('<80sI', b'UR5 Collada to STL in metres', len(facets)) + facets.tobytes())


def visuals(folder, visual):
    """Preserve DAE node transforms and material partitions, with brighter display lighting."""
    file = visual.find('geometry/mesh').get('filename')
    if file.endswith('.stl'):
        rgba = np.fromstring(visual.find('material/color').get('rgba'), sep=' ')
        yield file, ((.99, .318, .056, 1.) if rgba[0] > .5 else (.16, .19, .22, 1.))
        return
    import collada

    obj = collada.Collada(str(folder / file))
    if obj.assetInfo.upaxis != 'Z_UP' or obj.assetInfo.unitmeter != 1.:
        raise ValueError(f'Unexpected DAE units/axis in {file}')
    groups = {}
    for node in obj.scene.objects('geometry'):
        for part in node.primitives():
            r, g, b, _ = part.material.effect.diffuse
            if b > 1.25 * r:
                color = (.27, .67, .92, 1.)
            elif g < .11:
                color = (.16, .21, .27, 1.)
            elif g < .25:
                color = (.59, .65, .71, 1.)
            else:
                color = (.88, .91, .96, 1.)
            groups.setdefault(color, []).append(part.vertex[part.vertex_index])
    for i, (color, faces) in enumerate(groups.items()):
        name = f'converted/{(folder / file).stem}-{i}.stl'
        write_stl(folder / name, np.concatenate(faces))
        yield name, color


def geometry(folder, assets, body, link, display):
    name = body.get('name')
    collision = link.find('collision')
    if collision is not None:
        mesh = collision.find('geometry/mesh')
        mesh_name = f'collision_{name}'
        add(assets, 'mesh', name=mesh_name, file=mesh.get('filename'), inertia='convex')
        add(body, 'geom', name=mesh_name, type='mesh', mesh=mesh_name, **origin(collision),
            group=3 if display else 0, friction=(.7, .003, .0002))
    if display:
        for v, visual in enumerate(link.findall('visual')):
            for k, (file, color) in enumerate(visuals(folder, visual)):
                part = f'visual_{name}_{v}_{k}'
                add(assets, 'mesh', name=part, file=file, inertia='convex')
                add(body, 'geom', type='mesh', mesh=part, material='paint', rgba=color,
                    group=2, contype=0, conaffinity=0, mass=0, **origin(visual))


def stage(world, assets, root):
    view = add(root, 'visual')
    add(view, 'global', offwidth=1280, offheight=960)
    add(view, 'headlight', ambient=(.40, .41, .44), diffuse=(.34, .34, .34), specular=(.11, .11, .11))
    add(assets, 'material', name='paint', specular=.42, shininess=.53)
    add(assets, 'texture', type='skybox', builtin='gradient', rgb1=(.34, .46, .59), rgb2=(.91, .93, .95),
        width=256, height=1024)
    add(assets, 'texture', name='grid', type='2d', builtin='flat', mark='edge',
        rgb1=(.75, .80, .85), markrgb=(.63, .69, .75), width=256, height=256)
    add(assets, 'material', name='bench', texture='grid', texrepeat=(5, 5), texuniform='true',
        specular=.05, shininess=.12)
    add(world, 'light', pos=(1.2, -1.6, 3), dir=(-.42, .65, -1), type='directional',
        diffuse=(.56, .55, .52), specular=(.24, .24, .24))
    add(world, 'light', pos=(-1, 1.1, 1.5), dir=(.4, -.3, -.85), type='directional', castshadow='false',
        diffuse=(.26, .28, .31), specular=(.1, .1, .1))
    accent = (.08, .15, .20, 1.)
    # The mounting plate is the visual continuation of the z=0 work surface.

    def plate(x, y, radius, height, rgba):
        add(world, 'geom', type='cylinder', size=(radius, height / 2), pos=(x, y, .0007 - height / 2),
            rgba=rgba, contype=0, conaffinity=0, group=2)

    plate(0, 0, .165, .04, accent)
    for i in range(8):
        a = (i + .5) * np.pi / 4
        add(world, 'geom', type='cylinder', size=(.007, .002), pos=(.15*np.cos(a), .15*np.sin(a), .002),
            rgba=(.74, .80, .84, 1.), contype=0, conaffinity=0, group=2)


def generate(folder, robot, display):
    xml = ET.parse(folder / (robot + '.urdf'))
    root = ET.Element('mujoco', model=robot)
    add(root, 'compiler', angle='radian', autolimits='true')
    add(root, 'option', timestep=.002, integrator='implicitfast', cone='elliptic')
    assets, world = add(root, 'asset'), add(root, 'worldbody')
    if display:
        stage(world, assets, root)
    add(world, 'geom', name='table', type='plane', size=(0, 0, .05),
        **({'material': 'bench'} if display else {}))
    actuation = add(root, 'actuator')
    contacts = add(root, 'contact')
    body = add(world, 'body', name='base_link')
    base = xml.find("link[@name='base_link']")
    inertial(body, base)
    geometry(folder, assets, body, base, display)
    previous = 'base_link'
    for joint, link in chain(xml):
        name = link.get('name')
        body = add(body, 'body', name=name, **origin(joint))
        inertial(body, link)
        geometry(folder, assets, body, link, display)
        if joint.get('type') == 'revolute':
            idx = len(actuation)
            key = joint.get('name')
            limits = joint.find('limit')
            limit = float(limits.get('effort'))
            if robot == 'irb120' and limit == 0:
                limit = ABB_SIM_EFFORT[idx]
            if limit <= 0:
                raise ValueError('unknown effort limit')
            add(body, 'joint', name=key, type='hinge', axis=xyz(joint.find('axis')),
                range=(limits.get('lower'), limits.get('upper')), armature=ARMATURE[idx], damping=.06)
            add(actuation, 'motor', name=key, joint=key, ctrlrange=(-limit, limit), forcerange=(-limit, limit))
            # Adjacent links share a bearing, including the first joint on the fixed base.
            add(contacts, 'exclude', body1=previous, body2=name)
        if link.find('collision') is not None:
            previous = name
    add(body, 'site', name='tcp', type='sphere', size=.007, rgba=(.02, .88, .69, 1.))
    ET.indent(root)
    save_bytes(folder / ('view.xml' if display else 'scene.xml'), ET.tostring(root, encoding='utf-8'))


def archive(folder, name):
    """Package only the known files and their relative dependencies."""
    model = folder / 'models' / name
    files = {name + '.urdf', 'scene.xml', 'view.xml', 'SOURCE.txt', 'LICENSE-' + ROBOTS[name]}
    if name == 'irb120':
        files.add('LICENSE-abb_resources')
    for description, field in [(name+'.urdf', 'filename'), ('scene.xml', 'file'), ('view.xml', 'file')]:
        files.update(mesh.get(field) for mesh in ET.parse(model / description).iter('mesh'))
    buf = BytesIO()
    with zipfile.ZipFile(buf, 'w', compression=zipfile.ZIP_DEFLATED) as output:
        for rel in sorted(files):
            if not (model / rel).resolve().is_relative_to(model.resolve()):
                raise ValueError(f'Mesh outside model: {rel}')
            item = zipfile.ZipInfo(name + '/' + rel)
            item.external_attr = 0o100644 << 16
            output.writestr(item, (model / rel).read_bytes(), compress_type=zipfile.ZIP_DEFLATED)
    save_bytes(folder / 'models' / (name + '.zip'), buf.getvalue())


def build(folder, offline=False):
    prepare(folder, offline)
    for name in ROBOTS:
        for display in (False, True):
            generate(folder / 'models' / name, name, display)
        archive(folder, name)
        print(f'{name}: {folder / "models" / name}')


if __name__ == '__main__':
    build(LAB, os.getenv('ARM_LAB_OFFLINE') == '1')
