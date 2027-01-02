"""Cartesian and joint references. No playback or pre-solved joints in Cartesian MPC."""

from dataclasses import dataclass
from time import perf_counter

import numpy as np
from scipy.spatial.transform import Rotation

import industrial_arm_native as native
from assets import LAB

# Both home poses leave space for the arm to swing above the table.
HOME = {'ur5': [-12, -90, 98, -98, -90, 0], 'irb120': [0, 10, 10, 0, 45, 0]}
LABEL = {'ur5': 'Universal Robots UR5', 'irb120': 'ABB IRB 120-3/0.58'}
DT, N = native.PERIOD, native.SAMPLES
SETTLE = round(.8 / DT)


def checked(value, size):
    value = np.asarray(value, dtype=float)
    if value.shape != (size,) or not np.isfinite(value).all():
        raise ValueError(f'需要 {size} 个有限数值')
    return value


def axis_angle(r):
    return Rotation.from_matrix(np.array(r)).as_rotvec()


def distance(a, b):
    return np.linalg.norm(a.p - b.p), np.linalg.norm(axis_angle(a.r @ b.r.T))


def blend(duration, cruise=False):
    t = np.linspace(0., 1., int(np.ceil(duration / DT)) + 1)
    if not cruise:
        return t**3 * (10 - 15*t + 6*t**2)
    # Cosine acceleration for the first and last 15 percent.
    ramp = .15
    x = np.minimum(t, 1. - t)
    s = np.where(x < ramp, .5 * (x - ramp / np.pi * np.sin(np.pi*x/ramp)), x - ramp/2)
    s /= 1 - ramp
    return np.where(t < .5, s, 1. - s)


def packed(p, r):
    return np.column_stack([p, r.reshape(-1, 9)])


@dataclass
class Plan:
    name: str
    reference: np.ndarray  # Each row is q, or p followed by the row-major tool0 axes.

    @property
    def joints(self):
        return self.reference.shape[1] == 6

    @property
    def end(self):
        return len(self.reference) - 1

    def horizon(self, i):
        return self.reference[np.minimum(i + np.arange(N), self.end)]

    def pose(self, model, i):
        row = self.reference[min(i, self.end)]
        if self.joints:
            tcp = model.fk(row)
            return tcp.p, tcp.r
        return row[:3], row[3:].reshape(3, 3)

    def path(self, model):
        if self.joints:
            return np.array([model.fk(q).p for q in self.reference])
        return self.reference[:, :3]


def joint_plan(state, goal):
    delta = checked(goal, 6) - state.q
    if np.max(np.abs(delta)) > 16:
        raise ValueError('单关节变化超出两款机械臂的运动范围')
    duration = max(.7, 1.9*np.max(np.abs(delta)) / .85)
    return Plan('joint', state.q + blend(duration)[:, None]*delta)


def pose_plan(state, p, r):
    start = state.tcp
    dp = checked(p, 3) - start.p
    if r.shape != (3, 3) or not np.allclose(r.T @ r, np.eye(3), atol=1.e-7) or abs(np.linalg.det(r)-1.) > 1.e-7:
        raise ValueError('工具姿态无效')
    dr = axis_angle(r @ start.r.T)
    if np.linalg.norm(dp) > .40 or np.linalg.norm(dr) > np.pi/2 + 1.e-8:
        raise ValueError('单次移动上限为 400 mm 和 90°')
    duration = max(.8, 1.9*np.linalg.norm(dp)/.13, 1.9*np.linalg.norm(dr)/.58)
    s = blend(duration)[:, None]
    return Plan('pose', packed(start.p + s*dp, Rotation.from_rotvec(s*dr).as_matrix() @ start.r))


def relative_plan(state, delta):
    """Base-frame [mm, mm, mm, degrees about X, Y, Z]."""
    delta = checked(delta, 6)
    r = Rotation.from_euler('xyz', delta[3:], degrees=True).as_matrix()
    return pose_plan(state, state.tcp.p + .001*delta[:3], r @ state.tcp.r)


def curve(state, robot, shape='eight', scale=1., duration=12., direction=1):
    if shape not in ('eight', 'circle') or not .15 <= scale <= 1.25 or not 3 <= duration <= 30 or direction not in (1, -1):
        raise ValueError('轨迹参数超出试验范围')
    phase = 2*np.pi*direction*blend(duration, cruise=True)
    s, c = np.sin(phase), np.cos(phase)
    a = scale * (1. if robot == 'ur5' else .77)
    if shape == 'eight':
        d = np.column_stack([.037*(c-1), .186*s, .104*np.sin(2*phase)])
    else:
        # A lower circle brings IRB 120 joint 5 close to a wrist singularity.
        radius = .123 if robot == 'ur5' else .105
        d = radius * np.column_stack([np.zeros_like(s), s, c-1])
    rot = np.column_stack([11*s, 8*np.sin(2*phase), 23*s]) * scale
    return Plan(shape, packed(state.tcp.p + d*a, Rotation.from_rotvec(np.deg2rad(rot)).as_matrix() @ state.tcp.r))


def feasibility(model, plant, state, plan):
    """Reject implausible targets using a disposable KDL IK branch and scratch contacts.

    The returned control reference remains purely Cartesian for all tool moves.
    """
    if not np.isfinite(plan.reference).all() or plan.end < 1:
        raise ValueError('目标为空或包含无效数值')
    last = 0
    q = state.q.copy()
    for i in [*range(1, plan.end, 4), plan.end]:
        if plan.joints:
            guess = plan.reference[i]
        else:
            p, r = plan.pose(model, i)
            guess = q.copy()
            for _ in range(12):
                fk = model.fk(guess)
                error = np.r_[p-fk.p, axis_angle(r @ fk.r.T)]
                if np.linalg.norm(error) < 1.e-6:
                    break
                jac = model.jacobian(guess)
                step = np.linalg.lstsq(jac, error, rcond=1.e-5)[0]
                guess += np.clip(step, -.12, .12)
            else:
                raise ValueError(f'目标不可达或接近奇异姿态，采样点 {i}')
        if min((guess-model.lower).min(), (model.upper-guess).min()) < .04:
            raise ValueError(f'目标过于接近关节角限，采样点 {i}')
        if np.any(np.abs(guess-q) > model.speed * DT*(i-last)*.95):
            raise ValueError(f'预计关节速度过大，请减小步幅或延长时间，采样点 {i}')
        if plant.probe(guess).contacts:
            raise ValueError(f'预测有碰撞，采样点 {i}')
        q, last = guess, i


class Arm:
    """One fixed-base controller and one torque-driven plant per instance."""

    def __init__(self, robot, initial=None):
        self.robot = robot
        folder = LAB / 'models' / robot
        self.home = np.deg2rad(HOME[robot])
        self.model = native.Model(str(folder / (robot + '.urdf')))
        self.plant = native.Plant(str(folder / 'scene.xml'), self.model, self.home if initial is None else initial)
        self.mpc = native.Mpc(self.model)
        self.state = self.plant.read()
        self.plan = None
        self.tick = self.solves = 0
        self.solve_ms = 0.
        self.fault = ''
        self.rate = np.zeros(6)
        self.result = None

    @property
    def busy(self):
        return self.plan is not None

    def start(self, plan):
        if self.fault:
            raise RuntimeError(self.fault)
        feasibility(self.model, self.plant, self.state, plan)
        self.stop()
        self.plan = plan

    def stop(self):
        self.plan = None
        self.tick = 0
        self.mpc.reset()
        self.plant.brake()
        self.rate = np.zeros(6)

    def advance(self, disturbance=None):
        if self.fault:
            raise RuntimeError(self.fault)
        self.solve_ms = 0.
        try:
            if self.busy:
                ref = self.plan.horizon(self.tick)
                start = perf_counter()
                self.rate = self.mpc.solve(self.state.time, self.state.q, ref)
                self.solve_ms = (perf_counter()-start)*1000
                self.solves += 1
            self.applied_rate = self.rate
            self.result = self.plant.step(self.rate, np.zeros(6) if disturbance is None else disturbance)
            self.state = self.result.state
            if self.result.contacts or self.result.margin < 0 or np.any(self.result.velocity > self.model.velocity):
                raise RuntimeError('检测到接触或关节超限，已暂停仿真')
            if self.busy:
                self.tick += 1
                if self.tick >= self.plan.end + SETTLE:
                    p, r = self.plan.pose(self.model, self.plan.end)
                    if (np.linalg.norm(p-self.state.tcp.p) > .004 or
                            np.linalg.norm(axis_angle(r @ self.state.tcp.r.T)) > np.deg2rad(1) or
                            (self.plan.joints and np.max(np.abs(self.state.q-self.plan.reference[-1])) > .01)):
                        raise RuntimeError('到达时间已过，目标误差仍过大，已暂停仿真')
                    self.stop()
            return self.state
        except (RuntimeError, ValueError) as exc:
            self.stop()
            self.fault = str(exc)
            raise
