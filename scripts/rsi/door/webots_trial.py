"""Convert the scene once, then drive an independent Webots R2025a ODE simulation."""

import os
import signal
import subprocess
import time
from dataclasses import asdict
from pathlib import Path

from model import Case, scene
from validate import BUILD, digest, save


def check_installation():
    home = Path(os.getenv('WEBOTS_HOME', '/usr/local/webots'))
    binaries = BUILD / 'install/lib/ocs2_wheel_arm_controller'
    controller = binaries / 'door_webots'
    if not controller.is_file():
        raise RuntimeError('Rebuild the wheel-arm overlay with WEBOTS_HOME pointing to Webots R2025a')
    if not all((home / name).is_file() for name in ('webots', 'webots-controller')):
        raise RuntimeError('WEBOTS_HOME must point to Webots R2025a')
    return home, binaries, controller


def execute(out, case=Case(), mode='open'):
    home, binaries, controller = check_installation()
    out = out.resolve()
    (out / 'worlds').mkdir(parents=True)
    xml = out / 'scene.xml'
    scene(xml, case)
    world = out / 'worlds/door.wbt'
    subprocess.run([binaries / 'door_world', xml, world], check=True)
    env = dict(os.environ, WEBOTS_HOME=str(home))
    port_number = int(os.getenv('WHEEL_ARM_WEBOTS_PORT', '18743'))
    port = f'--port={port_number}'
    server = [str(home / 'webots'), '--batch', '--no-rendering', '--minimize', '--mode=fast',
              port, '--stdout', '--stderr', str(world)]
    command = [str(home / 'webots-controller'), '--protocol=ipc', port, '--robot-name=wheel_arm',
               str(controller), str(out / 'trace.csv'), mode]
    save(out / 'run.json', dict(case=asdict(case), experiment=mode, model_sha256=digest(world),
                                binary_sha256=digest(controller), server=server, command=command,
                                ocs2=(BUILD / 'deps/built').read_text().strip(),
                                core_sha256=digest(BUILD / 'install/lib/libwheel_arm_core.so'),
                                physics_step_s=.002, mpc_period_s=.020))
    logfile = out / 'webots.log'
    with logfile.open('w') as server_log, (out / 'run.log').open('w') as trial_log:
        process = subprocess.Popen(server, env=env, start_new_session=True, stdout=server_log,
                                   stderr=subprocess.STDOUT)
        try:
            end = time.monotonic() + 30.
            ready = f"port {port_number} targeting robot named 'wheel_arm'"
            while ready not in logfile.read_text(errors='replace'):
                if process.poll() is not None or time.monotonic() > end:
                    raise RuntimeError(f'Webots not ready, see {logfile}')
                time.sleep(.1)
            result = subprocess.run(command, stdout=trial_log, stderr=subprocess.STDOUT,
                                    timeout=100, env=env)
            process.wait(timeout=10)
            return result.returncode
        finally:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGTERM)
                try:
                    process.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
