"""Render dashboard, arm and comparison videos from measured 500 Hz physics traces."""

import json
import math
import subprocess
from contextlib import contextmanager
from functools import lru_cache
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from model import Case, scene
from validate import PHASES, digest, read_trace, score
from view import LABEL, arm_detail, detail, overview, renderer

SIZE = (1600, 900)
ARM_SIZE = (1280, 720)
WHITE, MUTE, MINT, AMBER = '#f5f9fb', '#a4b9c7', '#48ebca', '#ffbb54'
NAVY, SLATE, GRID = '#0d1d29', '#162d3b', '#35505f'


@lru_cache(maxsize=None)
def font(size, style):
    base = Path('/usr/share/fonts/truetype')
    file = 'droid/DroidSansFallbackFull.ttf' if style == 'zh' else f'dejavu/DejaVuSans{style}.ttf'
    return ImageFont.truetype(str(base / file), size)


def caption_writer(canvas):
    def write(x, y, s, size=24, color=WHITE, style='zh', anchor='lm'):
        canvas.text((x, y), str(s), font=font(size, style), fill=color, anchor=anchor)

    return write


def dashboard(draw, rows, index, case, q):
    r = rows[index]
    t, phase = r['sim_s'], r['phase']
    image = Image.new('RGB', SIZE, NAVY)
    image.paste(Image.fromarray(draw(q, overview(q, case), 1000, 682)), (24, 92))
    camera, camera_title = ((arm_detail, '机械臂特写') if phase in ('idle', 'approach', 'done')
                            else (detail, '把手特写'))
    image.paste(Image.fromarray(draw(q, camera(q, case), 534, 350)), (1042, 92))
    canvas = ImageDraw.Draw(image)
    write = caption_writer(canvas)

    canvas.rectangle((24, 26, 30, 65), fill=MINT)
    write(48, 45, 'AS2-W', 36, MINT, '-Bold')
    write(211, 44, '轮臂协同开门', 36)
    write(503, 48, 'OCS2   /   MuJoCo', 24, MUTE, '')
    write(1092, 45, LABEL[phase], 32, MINT)
    write(1306, 46, '仿真时间', 21, MUTE)
    write(1574, 46, f'{t:05.2f} s', 31, WHITE, 'Mono', 'rm')
    for x, title in ((42, '轮臂全景'), (1060, camera_title)):
        canvas.rounded_rectangle((x, 110, x + 123, 152), radius=6, fill=NAVY)
        write(x + 61, 130, title, 23, anchor='mm')

    canvas.rectangle((1042, 456, 1575, 773), fill=SLATE)
    metrics = [('门角', f"{abs(math.degrees(r['door'])):.1f}°", MINT),
               ('把手下压', f"{abs(math.degrees(r['lever'])):.1f}°", AMBER),
               ('接触力', f"{r['force']:.1f} N", WHITE)]
    for col, (label, value, color) in enumerate(metrics):
        x = 1068 + col * 175
        write(x, 490, label, 22, color)
        write(x, 534, value, 33, color, '-Bold')
    duration = rows['sim_s'][-1]
    x0, x1, y0 = 1112, 1545, 701
    scale = 1.80
    for deg in (0, 30, 60):
        y = y0 - scale * deg
        canvas.line((x0, y, x1, y), GRID, 2)
        write(x0 - 12, y, f'{deg}°', 18, MUTE, '', 'rm')
    xs = x0 + rows['sim_s'][:index+1] * ((x1 - x0) / duration)
    for field, color in (('door', MINT), ('lever', AMBER)):
        ys = y0 - np.degrees(rows[field][:index+1]) * scale
        canvas.line(list(zip(xs[::5], ys[::5])) + [(xs[-1], ys[-1])], color, 3)
        x, y = xs[-1], ys[-1]
        canvas.ellipse((x-5, y-5, x+5, y+5), fill=color)
    write(1068, 739, '底盘前移', 21, MUTE)
    write(1179, 740, f"{r['q0'] - rows['q0'][0]:.2f} m", 23, WHITE, 'Mono')
    write(1320, 739, '车速', 21, MUTE)
    write(1391, 740, f"{r['speed']:.2f} m/s", 23, WHITE, 'Mono')

    # Each phase segment fills from its actual first sample up to the next transition.
    stages = PHASES[1:]
    times = [rows['sim_s'][np.flatnonzero(rows['phase'] == key)[0]] for key in stages] + [duration]
    for n, key in enumerate(stages):
        x = 24 + n * 261
        progress = np.clip((t - times[n]) / (times[n+1] - times[n]), 0., 1.)
        color = MINT if t >= times[n] else MUTE
        canvas.rectangle((x, 803, x + 244, 808), fill=GRID)
        if progress > 0:
            canvas.rectangle((x, 803, x + 244 * progress, 808), fill=MINT)
        write(x + 12, 850, f'0{n+1}', 22, color, 'Mono')
        write(x + 61, 848, LABEL[key], 26, WHITE if phase == key else color)
    return image


@contextmanager
def encoder(path, size):
    width, height = size
    command = ['ffmpeg', '-v', 'error', '-nostdin', '-n', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
               '-s', f'{width}x{height}', '-framerate', '25', '-i', '-', '-an', '-c:v', 'libx264', '-crf', '17',
               '-threads', '3', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(path)]
    with subprocess.Popen(command, stdin=subprocess.PIPE) as process:
        yield process.stdin
    if process.returncode:
        raise RuntimeError(f'ffmpeg encoding failed for {path}')


def load_trial(trial, experiment):
    meta = json.loads((trial / 'run.json').read_text(encoding='utf-8'))
    rows = read_trace(trial / 'trace.csv')
    if (meta['experiment'] != experiment or digest(trial / 'scene.xml') != meta['model_sha256']
            or not score(rows, experiment)['passed']):
        raise ValueError(f'unsuccessful or invalid trial: {trial}')
    return rows, meta


def film(trial):
    rows, meta = load_trial(trial, 'open')
    case = Case(**meta['case'])
    xml = trial / 'view.xml'
    scene(xml, case, meshes=True)
    output = trial / 'open_door.mp4'
    closeup = trial / 'arm_closeup.mp4'
    samples = {0}
    for phase, fraction in [('press', .92), ('push', .78), ('done', .5)]:
        ids = np.flatnonzero(rows['phase'] == phase)
        samples.add(20 * round(ids[int(fraction * len(ids))] / 20))
    with renderer(xml) as draw, encoder(output, SIZE) as main, encoder(closeup, ARM_SIZE) as arm:
        for index in range(0, len(rows), 20):
            q = [rows[index][f'q{i}'] for i in range(31)]
            image = dashboard(draw, rows, index, case, q)
            main.write(image.tobytes())
            arm.write(draw(q, arm_detail(q, case), *ARM_SIZE).tobytes())
            if index in samples:
                image.save(trial / f"t{index/500:05.2f}.png")
    print(output)
    print(closeup)


def comparison(out):
    """Compare the two clock-aligned runs. Mark the shorter recording's last frame."""
    a, first = load_trial(out / 'push_only', 'push_only')
    b, second = load_trial(out / 'open', 'open')
    for key in ('case', 'model_sha256', 'binary_sha256', 'libraries', 'physics_step_s', 'mpc_period_s'):
        if first[key] != second[key]:
            raise ValueError(f'unmatched trials: {key}')
    case = Case(**first['case'])
    xml = out / 'view.xml'
    scene(xml, case, meshes=True)
    output = out / 'latch_comparison.mp4'
    labels = dict(LABEL, push_only='直接前推', halt='停止前推')
    with renderer(xml) as draw, encoder(output, SIZE) as stream:
        for index in range(0, max(len(a), len(b)), 20):
            image = Image.new('RGB', SIZE, NAVY)
            canvas = ImageDraw.Draw(image)
            write = caption_writer(canvas)
            write(24, 45, 'AS2-W', 36, MINT, '-Bold')
            write(188, 44, '开门对照试验', 36)
            write(1576, 48, 'OCS2   /   MuJoCo     500 Hz', 24, MUTE, '', 'rm')
            for x, title, color, rows in ((24, '直接推把手', AMBER, a), (810, '先下压再推', MINT, b)):
                r = rows[min(index, len(rows) - 1)]
                q = [r[f'q{i}'] for i in range(31)]
                canvas.rectangle((x, 92, x + 765, 808), fill=SLATE)
                canvas.rectangle((x, 92, x + 765, 96), fill=color)
                write(x + 22, 133, title, 29, color)
                state = '试验结束，保留末帧' if index >= len(rows) else labels[r['phase']]
                write(x + 375, 133, state, 23, WHITE, anchor='mm')
                write(x + 744, 134, f"{r['sim_s']:.3f} s", 24, MUTE, 'Mono', 'rm')
                image.paste(Image.fromarray(draw(q, arm_detail(q, case), 766, 530)), (x, 170))
                values = (('门角', f"{abs(math.degrees(r['door'])):.2f}°"),
                          ('把手下压', f"{abs(math.degrees(r['lever'])):.1f}°"),
                          ('工具接触力', f"{r['force']:.1f} N"),
                          ('门闩挡块受力', f"{r['keeper']:.1f} N"))
                for i, (label, value) in enumerate(values):
                    col = x + 28 + 183 * i
                    write(col, 728, label, 21, MUTE)
                    write(col, 770, value, 31, color if i == 0 else WHITE, '-Bold')
            write(24, 852, '两次使用相同的门和初始姿态。门和把手均无电机，门闩随把手转动。', 23, MUTE)
            stream.write(image.tobytes())
    print(output)
