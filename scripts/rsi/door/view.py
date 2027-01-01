"""Read-only MuJoCo views of simulator measurements. No connection to control inputs."""

import ctypes
import math
from contextlib import contextmanager

import numpy as np

from model import HINGE_Y
from validate import BUILD

LABEL = dict(idle='就绪', manual='手动', approach='驶近把手', press='下压把手', push='随门推进',
             release='抬臂脱离', settle='停稳确认', done='开门完成', canceled='已取消', failed='已中止')


@contextmanager
def renderer(xml, quality=True):
    path = BUILD / 'install/lib/libdoor_view.so'
    if not path.is_file():
        raise RuntimeError('libdoor_view.so missing. Build with EGL development headers installed.')
    library = ctypes.CDLL(str(path))
    ptr, integer, string = ctypes.c_void_p, ctypes.c_int, ctypes.c_char_p
    vector = np.ctypeslib.ndpointer(dtype=np.float64, ndim=1, flags='C_CONTIGUOUS')
    pixels = np.ctypeslib.ndpointer(dtype=np.uint8, ndim=3, flags='C_CONTIGUOUS')
    library.door_view_create.argtypes = [string, integer, string, ctypes.c_size_t]
    library.door_view_create.restype = ptr
    library.door_view_destroy.argtypes = [ptr]
    library.door_view_destroy.restype = None
    library.door_view_draw.argtypes = [ptr, vector, integer, vector, integer, integer, pixels]
    library.door_view_draw.restype = integer
    error = ctypes.create_string_buffer(2048)
    view = library.door_view_create(str(xml).encode(), quality, error, len(error))
    if not view:
        raise RuntimeError(error.value.decode())

    def draw(qpos, camera, width, height):
        qpos = np.ascontiguousarray(qpos, dtype=np.float64)
        camera = np.ascontiguousarray(camera, dtype=np.float64)
        if camera.shape != (6,) or not np.isfinite(camera).all() or not np.isfinite(qpos).all():
            raise ValueError('invalid scene data')
        rgb = np.empty((height, width, 3), dtype=np.uint8)
        if not library.door_view_draw(view, qpos, len(qpos), camera, width, height, rgb):
            raise RuntimeError('invalid view or frame size')
        return rgb[::-1].copy()

    try:
        yield draw
    finally:
        library.door_view_destroy(view)


def positions(state):
    """Reconstruct the simulated freejoint pose and the joint tree from a ROS snapshot."""
    x, y, z, roll, pitch, yaw = state.base_xyz_rpy
    cr, cp, cy = (math.cos(a / 2) for a in (roll, pitch, yaw))
    sr, sp, sy = (math.sin(a / 2) for a in (roll, pitch, yaw))
    q = [x, y, z, cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
         cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy]
    for i, wheel in enumerate(state.wheel_position):
        q.extend(state.stance_position[3 * i:3 * i + 3])
        q.append(wheel)
    q.extend(state.arm_position)
    q.extend([state.door_angle, state.handle_angle])
    return q


def overview(q, case):
    # Watch from the hinge side so the near post never crosses the wrist.
    # The door angle, not playback time, controls the orbit.
    fraction = min(1., max(0., q[-2] / math.radians(66.)))
    centre = q[0] + .18 + .305 * min(1.70, max(0., case.distance - q[0]))
    y = q[1] - min(.2, max(-.2, q[1]))
    approach = min(1., max(0., q[0] / .93))
    return (centre, y + .03 + .045 * fraction, .56, 3.10 - .38 * approach + .20 * fraction,
            -58 + 39 * fraction, -15 - 12 * fraction)


def arm_detail(q, case):
    # Centre the view on the turntable and arm. Keep following a manually
    # driven base, even if the operator turns away from the door.
    w, x, y, z = q[3:7]
    yaw = math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))
    pan = yaw + q[23]
    fraction = min(1., max(0., q[-2] / math.radians(66.)))
    return (q[0] + .065 * math.cos(yaw) + .19 * math.cos(pan),
            q[1] + .065 * math.sin(yaw) + .19 * math.sin(pan),
            q[2] + .4, 1.48 + .10 * fraction, -59 + 40 * fraction + math.degrees(yaw),
            -11 - 8 * fraction)


def detail(q, case):
    a = q[-2]
    return (case.distance - .119 * math.cos(a) + .713 * math.sin(a),
            HINGE_Y - .119 * math.sin(a) - .713 * math.cos(a),
            case.height + .02 - .066 * math.sin(q[-1]), .69, -58 + math.degrees(a), -18)
