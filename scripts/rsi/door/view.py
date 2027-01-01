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
    # Keep the camera on the near side of the jamb during the push. Follow
    # the chassis if the operator drives outside the approach area.
    fraction = min(1., max(0., q[-2] / math.radians(66.)))
    centre = q[0] + .48 * max(-1., min(1.70, case.distance - q[0]))
    return (centre, .04 + q[1] - min(.2, max(-.2, q[1])), .74,
            3.65 - .45 * min(1., max(0., q[0])) + .19 * fraction, 58 - 73 * fraction, -20 - 15 * fraction)


def detail(q, case):
    a = q[-2]
    return (case.distance - .119 * math.cos(a) + .713 * math.sin(a),
            HINGE_Y - .119 * math.sin(a) - .713 * math.cos(a),
            case.height + .016 - .066 * math.sin(q[-1]), .66, 31 + math.degrees(a), -7)
