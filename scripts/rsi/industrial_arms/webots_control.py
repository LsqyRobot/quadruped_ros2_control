"""External Webots controller. Torque commands only. Feedback comes from Webots sensors."""

from pathlib import Path
from types import SimpleNamespace
import sys
from time import perf_counter

import numpy as np
from controller import Supervisor

from motion import HOME, LAB, DT, SETTLE, axis_angle, curve, native
from scene import ARMATURE
from trials import metrics, save, tracks

H = .002


def track(sim, robot, folder):
    model = native.Model(str(LAB / 'models' / robot / (robot + '.urdf')))
    mpc = native.Mpc(model)
    motors = [sim.getDevice(n) for n in model.names]
    sensors = [sim.getDevice('read_' + n) for n in model.names]
    limits = np.array([m.getMaxTorque() for m in motors])
    for sensor in sensors:
        sensor.enable(2)
    tcp = sim.getFromDef('ARM_TCP')
    root = sim.getSelf()
    q = np.deg2rad(HOME[robot])
    demand = q.copy()
    v = np.zeros(6)
    plan = curve(SimpleNamespace(tcp=model.fk(q)), robot)
    count = plan.end+SETTLE
    errors = [0.]
    angles = [0.]
    rows = []
    clipped = contacts = 0
    peak_velocity = peak_torque = max_fk = max_angle = 0.
    margin = np.inf
    start = perf_counter()
    for i in range(count):
        rate = mpc.solve(sim.getTime(), q, plan.horizon(i))
        for _ in range(round(DT/H)):
            dyn = model.dynamics(q, v)
            accel = 2500.*(demand-q) + 100.*(rate-v)
            torque = dyn.bias + dyn.mass @ accel + ARMATURE*accel
            peak_torque = max(peak_torque, np.max(np.abs(torque)/limits))
            clipped += int(np.any(np.abs(torque) > limits))
            for motor, tau in zip(motors, np.clip(torque, -limits, limits)):
                motor.setTorque(float(tau))
            demand += H*rate
            if sim.step(2) == -1:
                raise RuntimeError('Webots stopped before the end of the trajectory')
            prev = q
            q = np.array([sensor.getValue() for sensor in sensors])
            v = (q-prev)/H
            margin = min(margin, (model.upper-q).min(), (q-model.lower).min())
            peak_velocity = max(peak_velocity, np.max(np.abs(v)/model.velocity))
            if not np.isfinite(q).all() or margin < 0 or peak_velocity > 1:
                raise RuntimeError(f'Webots joint limit, q={q}, dq={v}, t={sim.getTime()}')
        p = np.array(tcp.getPosition())
        r = np.array(tcp.getOrientation()).reshape(3, 3)
        fk = model.fk(q)
        max_fk = max(max_fk, np.linalg.norm(p-fk.p)*1000)
        max_angle = max(max_angle, np.rad2deg(np.linalg.norm(axis_angle(r @ fk.r.T))))
        contacts += len(root.getContactPoints(True))
        goal, axes = plan.pose(model, i+1)
        errors.append(np.linalg.norm(p-goal)*1000)
        angles.append(np.rad2deg(np.linalg.norm(axis_angle(r @ axes.T))))
        rows.append([sim.getTime(), *q, *v, *torque, *p, *goal, errors[-1], angles[-1]])
    report = metrics(errors, angles, plan.end)
    report.update(sim_s=sim.getTime(), wall_s=perf_counter()-start, solves=count, min_margin_rad=margin,
                  max_velocity_ratio=peak_velocity, max_torque_ratio=peak_torque, clipped=clipped,
                  contacts=contacts, max_fk_mm=max_fk, max_fk_deg=max_angle)
    report['pass'] = bool(tracks(report) and clipped == 0 and contacts == 0
                          and abs(count*DT-sim.getTime()) < 1.e-6 and max_fk < .1 and max_angle < .01)
    save(folder / 'metrics.json', report)
    header = ['t'] + [f'{x}{i}' for x in ('q', 'v', 'tau') for i in range(1, 7)]
    header += ['x', 'y', 'z', 'ref_x', 'ref_y', 'ref_z', 'error_mm', 'error_deg']
    np.savetxt(folder/'trace.csv', rows, header=','.join(header), delimiter=',', comments='')
    print(report, flush=True)
    return int(not report['pass'])


if __name__ == '__main__':
    supervisor = Supervisor()
    result = 1
    try:
        result = track(supervisor, sys.argv[1], Path(sys.argv[2]))
    finally:
        supervisor.simulationQuit(result)
        supervisor.step(2)
    sys.exit(result)
