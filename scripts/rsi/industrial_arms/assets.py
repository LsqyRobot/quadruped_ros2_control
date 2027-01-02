"""Fetch pinned model inputs. Expand only verified Xacro and build portable URDFs."""

import hashlib
import json
import os
import subprocess
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from tempfile import TemporaryDirectory
from xml.etree import ElementTree as ET

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
LAB = Path(os.environ.get('ARM_LAB_DIR', ROOT / 'build/rsi/industrial_arms')).resolve()
ROBOTS = {'ur5': 'ur_description', 'irb120': 'abb_irb120_support'}
LOCK = json.loads((HERE / 'assets.lock.json').read_text(encoding='utf-8'))


def sha(data):
    return hashlib.sha256(data).hexdigest()


def fetch_one(job):
    path, url, expected, offline = job
    if path.is_file():
        data = path.read_bytes()
    else:
        if offline:
            raise FileNotFoundError(f'Offline asset missing: {path}')
        data = subprocess.check_output([
            'curl', '--fail', '--silent', '--show-error', '--proto', '=https', '--location',
            '--retry', '3', '--connect-timeout', '15', '--max-time', '120', url])
    if sha(data) != expected:
        raise ValueError(f'SHA-256 mismatch: {path}. Move this file aside to fetch it again.')
    if not path.exists():
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open('xb') as output:
            output.write(data)


def obtain(folder, offline=False):
    jobs = []
    for name, source in LOCK.items():
        base = 'https://raw.githubusercontent.com/{upstream}/{revision}/{prefix}'.format(**source)
        for rel, digest in source['files'].items():
            jobs.append((folder / name / rel, base + rel, digest, offline))
    with ThreadPoolExecutor(max_workers=4) as pool:
        list(pool.map(fetch_one, jobs))
    print(f'{len(jobs)} 个上游文件通过 SHA-256 核验', flush=True)


def expand(sources, robot):
    """Use a process-local package index. No robot driver or system ROS package is installed."""
    with TemporaryDirectory() as tmp:
        share = Path(tmp) / 'share'
        index = share / 'ament_index/resource_index/packages'
        index.mkdir(parents=True)
        for name in LOCK:
            (index / name).touch()
            (share / name).symlink_to(sources / name, target_is_directory=True)
        env = dict(os.environ, AMENT_PREFIX_PATH=tmp + os.pathsep + os.getenv('AMENT_PREFIX_PATH', ''))
        macro = (HERE / 'ur5.urdf.xacro' if robot == 'ur5'
                 else sources / ROBOTS[robot] / 'urdf/irb120_3_58.xacro')
        xml = ET.fromstring(subprocess.check_output(['xacro', str(macro)], env=env))
    if xml.find('ros2_control') is not None or xml.find('transmission') is not None:
        raise ValueError('Expected a model without hardware interfaces')
    if robot == 'irb120':
        # Give KDL an inertialess root. Keep the manufacturer's base frame unchanged.
        ET.SubElement(xml, 'link', name='world')
        anchor = ET.SubElement(xml, 'joint', name='world_to_base', type='fixed')
        ET.SubElement(anchor, 'parent', link='world')
        ET.SubElement(anchor, 'child', link='base_link')
    return xml


def save_bytes(path, data):
    if not path.exists() or path.read_bytes() != data:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)


def prepare(folder, offline=False):
    sources = folder / 'sources'
    obtain(sources, offline)
    for robot, package in ROBOTS.items():
        dest = folder / 'models' / robot
        xml = expand(sources, robot)
        for element in xml.iter('mesh'):
            uri = element.get('filename')
            rel = uri.removeprefix(f'package://{package}/')
            if rel not in LOCK[package]['files'] or not rel.startswith('meshes/'):
                raise ValueError(f'Unexpected asset {uri}')
            save_bytes(dest / rel, (sources / package / rel).read_bytes())
            element.set('filename', rel)
        ET.indent(xml)
        save_bytes(dest / (robot + '.urdf'), ET.tostring(xml, encoding='utf-8', xml_declaration=True))
        for name in ([package] if robot == 'ur5' else [package, 'abb_resources']):
            save_bytes(dest / f'LICENSE-{name}', (sources / name / 'LICENSE').read_bytes())
        origin = LOCK[package]
        line = ('Expanded URDF for fixed-base simulation. Relative mesh paths, no driver.\n'
                'Source files and meshes from https://github.com/{upstream}/tree/{revision}/{prefix}\n'
                'Use the supplied LICENSE files for the upstream terms.\n'
                'scene.xml is the MuJoCo dynamics model. view.xml adds display meshes.\n'
                'Added simulation inertia, damping and motor settings are for testing only.\n').format(**origin)
        if robot == 'irb120':
            line += ('ABB common materials from https://github.com/{upstream}/tree/{revision}/{prefix}\n'
                     'URDF efforts are zero. Simulation caps are 65 65 40 12 10 7 Nm. These are not ABB ratings.\n'
                     ).format(**LOCK['abb_resources'])
        save_bytes(dest / 'SOURCE.txt', line.encode())


if __name__ == '__main__':
    prepare(LAB, os.getenv('ARM_LAB_OFFLINE') == '1')
