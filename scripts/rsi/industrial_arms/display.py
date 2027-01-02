"""Display a measured configuration using an independent MuJoCo model."""

import numpy as np

from assets import LAB

CAMERA = {
    'ur5': [.234, .004, .318, 1.34, 135., -23.],
    'irb120': [.175, 0., .35, 1.46, 224., -23.],
}
EMPTY = np.empty((0, 3))


class Renderer:
    def __init__(self, robot, w, h, quality=False):
        try:
            from industrial_arm_view import View
        except ImportError as exc:
            raise RuntimeError('需要 EGL 开发库并重新构建才能显示图像，数值测试可用 --demo') from exc
        self.view = View(str(LAB / 'models' / robot / 'view.xml'), w, h, quality)
        self.camera = np.array(CAMERA[robot])

    def draw(self, q, path=EMPTY, trail=EMPTY, target=None, axes=True):
        goal = target if target is not None else np.zeros(3)
        rgb = self.view.draw(q, self.camera, path, trail, goal, axes)
        return np.ascontiguousarray(rgb[::-1])
