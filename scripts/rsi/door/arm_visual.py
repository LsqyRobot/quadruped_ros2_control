"""Display meshes of the research arm, in the six actual joint frames.

Dimensions here are millimetres. Mesh vertices are exported in metres. Nothing in
this file supplies inertia, collision geometry, state or commands to the solver.
"""

import math
import struct
from collections import defaultdict
from pathlib import Path

import numpy as np

# Paint, anodized drive covers, exposed metal, rubber and status strips.
FINISH = {
    'orange': ((1., .345, .048, 1.), .36, .43),
    'graphite': ((.125, .156, .185, 1.), .44, .40),
    'steel': ((.71, .77, .80, 1.), .72, .58),
    'rubber': ((.041, .060, .075, 1.), .10, .24),
    'turquoise': ((.08, .82, .77, 1.), .31, .35),
}
TRIANGLE = np.dtype([('normal', '<f4', 3), ('vertices', '<f4', (3, 3)), ('attribute', '<u2')])


def rounded(width, height, radius):
    """Counterclockwise section of a casting, including the four corner fillets."""
    r = min(radius, width / 2 - .01, height / 2 - .01)
    angle = np.linspace(0., math.pi / 2, 6) + np.arange(4)[:, None] * (math.pi / 2)
    u = np.array([1, -1, -1, 1])[:, None] * (width / 2 - r) + r * np.cos(angle)
    v = np.array([1, 1, -1, -1])[:, None] * (height / 2 - r) + r * np.sin(angle)
    return np.column_stack((u.ravel(), v.ravel()))


class Part:
    def __init__(self):
        self.facets = defaultdict(list)

    def loft(self, color, axis, origin, sections):
        """Join successive cross sections, then cap both ends with a triangle fan."""
        rings = np.asarray([np.column_stack((np.full(len(uv), position), uv))
                            for position, uv in sections])
        rings = np.roll(rings, 'xyz'.index(axis), axis=2) + np.asarray(origin)
        left, right = rings[:-1], rings[1:]
        next_left, next_right = np.roll(left, -1, axis=1), np.roll(right, -1, axis=1)
        faces = self.facets[color]
        for a, b, c in ((left, next_left, next_right), (left, next_right, right)):
            faces.append(np.stack((a, b, c), axis=2).reshape(-1, 3, 3))
        for ring in (rings[0, ::-1], rings[-1]):
            center = np.broadcast_to(np.mean(ring, axis=0), ring.shape)
            faces.append(np.stack((center, ring, np.roll(ring, -1, axis=0)), axis=1))

    def turn(self, color, axis, origin, profile, sides=40):
        angle = np.arange(sides) * (2 * math.pi / sides)
        unit = np.column_stack((np.cos(angle), np.sin(angle)))
        self.loft(color, axis, origin, [(u, unit * radius) for u, radius in profile])

    def box(self, color, axis, origin, length, width, height, radius=2., bevel=1.):
        if radius == 0:
            corners = np.array([(1, 1), (-1, 1), (-1, -1), (1, -1)]) * (width / 2, height / 2)
            self.loft(color, axis, origin, [(-length / 2, corners), (length / 2, corners)])
            return
        edge = min(bevel, length / 3, height / 4, width / 4, radius / 2)
        end = rounded(width - 2 * edge, height - 2 * edge, radius - edge)
        full = rounded(width, height, radius)
        r = length / 2
        self.loft(color, axis, origin, [(-r, end), (-r + edge, full), (r - edge, full), (r, end)])

    def meshes(self):
        for finish, blocks in self.facets.items():
            vertices = (np.concatenate(blocks) * .001).astype('<f4')
            normals = np.cross(vertices[:, 1] - vertices[:, 0], vertices[:, 2] - vertices[:, 0])
            length = np.linalg.norm(normals, axis=1)
            if not np.all(length > 1.e-12):
                raise ValueError('degenerate arm facet')
            facets = np.zeros(len(vertices), dtype=TRIANGLE)
            facets['normal'] = normals / length[:, None]
            facets['vertices'] = vertices
            yield finish, struct.pack('<80sI', b'AS2-W six-axis arm', len(vertices)) + facets.tobytes()


def pedestal(fixed, yaw):
    # Bridge plate over the spine, a fixed drive and a moving slew ring.
    fixed.box('graphite', 'z', (65, 0, 76), 16, 192, 154, 19, 3)
    for x in (-11, 141):
        for y in (-58, 58):
            fixed.turn('steel', 'z', (x, y, 84), [(0, 8), (4, 8), (5, 7)], 12)
            fixed.turn('rubber', 'z', (x, y, 89), [(0, 4), (.4, 4)], 6)
    axis = (65, 0, 0)
    fixed.turn('steel', 'z', axis, [(84, 75), (87, 75), (91, 70), (92, 66)])
    fixed.turn('graphite', 'z', axis, [(91, 68), (95, 69), (117, 69), (119, 67)])
    fixed.turn('turquoise', 'z', axis, [(105, 69.3), (110, 69.3)])
    fixed.turn('rubber', 'z', axis, [(118, 65), (125, 65)])
    yaw.turn('steel', 'z', (0, 0, 0), [(-82, 66), (-79, 70), (-75, 70)])
    yaw.turn('orange', 'z', (0, 0, 0), [(-75, 70), (-65, 70), (-53, 64), (-46, 53)])


def drive(housing, rotor, x, radius, half_width, *, shoulder=False):
    """Two fork cheeks and a concentric reducer. The output index turns with the child."""
    for side in (-1, 1):
        def disk(part, finish, profile, offset=(0, 0), sides=40):
            rings = sorted((side * y, r) for y, r in profile)
            pivot = x if part is housing else 0
            part.turn(finish, 'y', (pivot + offset[0], 0, offset[1]), rings, sides)

        r, w = radius, half_width
        if shoulder:
            housing.box('orange', 'y', (x, side * (w - 11), -28), 22, 98, 107, 21, 4)
        else:
            housing.box('orange', 'y', (x - r * .73, side * (w - 9), 0), 18, r * 1.68, r * 1.97, 18, 4)
        disk(housing, 'orange', [(w - 22, r * .91), (w - 19, r), (w - 4, r), (w, r - 4)])
        disk(housing, 'rubber', [(w, r * .86), (w + 3, r * .86)])
        disk(housing, 'steel', [(w + 3, r * .81), (w + 6, r * .81), (w + 8, r * .76)])
        disk(rotor, 'graphite', [(w + 8, r * .69), (w + 12, r * .69), (w + 15, r * .59)])
        disk(rotor, 'rubber', [(w + 15, r * .43), (w + 16, r * .43)])
        disk(rotor, 'steel', [(w + 16, r * .32), (w + 17, r * .32), (w + 18, r * .28)])
        rotor.box('turquoise', 'y', (0, side * (w + 18.5), 0), 1.6, 4, r * .43, 1.8)
        for i in range(6):
            theta = (i + .5) * math.pi / 3
            loc = r * .55 * math.cos(theta), r * .55 * math.sin(theta)
            disk(rotor, 'steel', [(w + 15, r * .062), (w + 16.2, r * .062)], loc, 8)


def link(body, span, root, tip):
    """Tapered cast shell, recesses for the cable race and end yoke."""
    # x, full width across the arm, depth in the plane of rotation.
    large = span > 380
    width = 76 if large else 61
    end = span - tip
    sections = [(0, width - 20, root * 1.58), (13, width - 18, root * 1.78),
                (root, width - 15, root * 1.85), (root + 28, width, root * 1.57),
                (end - 47, width - 6, tip * 1.37), (end - 18, width - 3, tip * 1.59),
                (end, width + 1, tip * 1.62), (end + 5, width - 4, tip * 1.44)]
    body.loft('orange', 'x', (0, 0, 0), [(x, rounded(w, d, 16)) for x, w, d in sections])
    body.turn('graphite', 'y', (0, 0, 0), [(-width/2 + 8, root * .87), (width/2 - 8, root * .87)])
    start, stop = root + 19, end - 25
    for side in (-1, 1):
        # The covers taper together with the link. A recessed black channel
        # and a short silver strip make the direction of the link visible.
        for color, inset, depth, height in (('graphite', 0, 0, 39), ('rubber', 13, 2, 21)):
            body.loft(color, 'x', (0, 0, 0), [
                (x, rounded(9, h, 4) + (side * (width / 2 + depth - delta), 0))
                for x, h, delta in [(start + inset, height * .61, 6),
                                    (start + inset + 13, height, 2),
                                    (stop - inset - 10, height * .69, 5),
                                    (stop - inset, height * .37, 7)]])
        body.box('steel', 'y', (start + 49, side * (width / 2 + 4), 0), 2, 5, 47, 2)
        body.box('turquoise', 'y', (start + 86, side * (width / 2 + 4), 0), 2, 5, 15, 2)
    for i in range(3):
        body.box('graphite', 'x', (start + 22 + i * 12, 0, -root * .74 + i), 6, width * .64, 8, 3)


def wrist(pitch, yaw, roll):
    # Intersecting pitch, yaw and roll axes. The last output carries a fixed
    # L-shaped tool, with the same two working surfaces as finger and palm.
    pitch.turn('graphite', 'y', (0, 0, 0), [(-21, 25), (-15, 31), (15, 31), (21, 25)])
    pitch.turn('steel', 'z', (0, 0, 0), [(-32, 19), (-29, 22), (29, 22), (32, 19)])
    for side in (-1, 1):
        yaw.turn('graphite', 'z', (0, 0, side * 34), [(-3, 18), (3, 18)])
        yaw.turn('turquoise', 'z', (0, 0, side * 37), [(-1, 13), (1, 13)])
    yaw.turn('graphite', 'x', (0, 0, 0), [(0, 24), (21, 31), (35, 31), (40, 28)])
    yaw.turn('orange', 'x', (0, 0, 0), [(32, 31), (34, 32), (48, 32), (50, 30)])
    roll.turn('rubber', 'x', (0, 0, 0), [(48, 27), (56, 27)])
    roll.turn('steel', 'x', (0, 0, 0), [(54, 28), (57, 30), (63, 30), (66, 27)])
    roll.turn('graphite', 'x', (0, 0, 0), [(66, 26), (72, 26), (75, 23)])
    for i in range(8):
        theta = i * math.pi / 4
        roll.turn('rubber', 'x', (0, 26.4 * math.cos(theta), 26.4 * math.sin(theta)),
                  [(64, 1.9), (66, 1.9)], 6)
    roll.loft('steel', 'x', (0, 0, 0), [
        (x, rounded(width, height, 6) + (0, z))
        for x, z, width, height in [(72, 0, 39, 38), (80, -3, 44, 39),
                                   (96, -23, 49, 38), (111, -28, 49, 31)]])
    roll.box('graphite', 'x', (102, 0, -57), 22, 53, 86, 5)
    roll.box('steel', 'x', (144, 0, -36), 92, 53, 16, 3)
    # MuJoCo contacts the outer edges at y = ±27 mm. Leave the pads square
    # all the way to these edges, at z = -52 mm and x = 114 mm respectively.
    roll.box('turquoise', 'x', (151, 0, -48), 78, 54, 8, radius=0)
    roll.box('turquoise', 'x', (111, 0, -77), 6, 54, 54, radius=0)
    for x in (133, 173):
        for y in (-16, 16):
            roll.turn('rubber', 'z', (x, y, -28), [(0, 4), (.5, 4)], 16)
            roll.turn('graphite', 'z', (x, y, -28), [(.4, 2.8), (.8, 2.8)], 6)
    for side in (-1, 1):
        roll.box('steel', 'y', (102, side * 26.5, -63), 1.1, 63, 16, 5)
        for z in (-39, -84):
            roll.turn('graphite', 'y', (102, side * 27.5, z), [(-.6, 3.6), (.6, 3.6)], 6)
        for x in range(127, 186, 8):
            roll.box('graphite', 'y', (x, side * 26.5, -36), .8, 8, 3, 1)


def export_arm(directory, joints):
    """Generate one binary STL per body and surface finish for MuJoCo and RViz."""
    directory = Path(directory)
    directory.mkdir(exist_ok=True, parents=True)
    parts = {name: Part() for name in ['base_link'] + [joint[0] for joint in joints]}
    fixed, yaw, upper, fore, pitch, swivel, roll = parts.values()
    upper_length = 1000 * joints[2][1][0]
    fore_length = 1000 * joints[3][1][0]
    pedestal(fixed, yaw)
    drive(yaw, upper, 0, 63, 56, shoulder=True)
    link(upper, upper_length, 63, 54)
    drive(upper, fore, upper_length, 54, 49)
    link(fore, fore_length, 54, 40)
    drive(fore, pitch, fore_length, 40, 40)
    wrist(pitch, swivel, roll)
    for name, part in parts.items():
        for finish, data in part.meshes():
            filename = f'{name}_{finish}.stl'
            path = directory / filename
            if not path.exists() or path.read_bytes() != data:
                path.write_bytes(data)
            yield name, finish, filename
