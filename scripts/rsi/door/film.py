"""Two synchronized views and measurements from a successful 500 Hz physics trace."""

import json
import math
import subprocess
from functools import lru_cache
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from model import Case, scene
from validate import PHASES, read_trace, score
from view import LABEL, detail, overview, renderer

SIZE = (1600, 900)
WHITE, MUTE, MINT, AMBER = '#f5f9fb', '#a4b9c7', '#48ebca', '#ffbb54'
NAVY, SLATE, GRID = '#0d1d29', '#162d3b', '#35505f'


@lru_cache(maxsize=None)
def font(size, style):
    base = Path('/usr/share/fonts/truetype')
    file = 'droid/DroidSansFallbackFull.ttf' if style == 'zh' else f'dejavu/DejaVuSans{style}.ttf'
    return ImageFont.truetype(str(base / file), size)


def dashboard(draw, rows, index, case):
    r = rows[index]
    t, phase = r['sim_s'], r['phase']
    q = [r[f'q{i}'] for i in range(31)]
    image = Image.new('RGB', SIZE, NAVY)
    image.paste(Image.fromarray(draw(q, overview(q, case), 1000, 682)), (24, 92))
    image.paste(Image.fromarray(draw(q, detail(q, case), 534, 350)), (1042, 92))
    canvas = ImageDraw.Draw(image)

    def write(x, y, s, size=24, color=WHITE, style='zh', anchor='lm'):
        canvas.text((x, y), str(s), font=font(size, style), fill=color, anchor=anchor)

    canvas.rectangle((24, 26, 30, 65), fill=MINT)
    write(48, 45, 'AS2-W', 36, MINT, '-Bold')
    write(211, 44, '轮臂协同开门', 36)
    write(503, 48, 'OCS2   /   MuJoCo', 24, MUTE, '')
    write(1092, 45, LABEL[phase], 32, MINT)
    write(1306, 46, '仿真时间', 21, MUTE)
    write(1574, 46, f'{t:05.2f} s', 31, WHITE, 'Mono', 'rm')
    for x, title in ((42, '轮臂全景'), (1060, '把手特写')):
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


def film(trial):
    rows = read_trace(trial / 'trace.csv')
    if not score(rows)['passed']:
        raise ValueError('unsuccessful or invalid trace')
    case = Case(**json.loads((trial / 'run.json').read_text(encoding='utf-8'))['case'])
    xml = trial / 'view.xml'
    scene(xml, case, meshes=True)
    output = trial / 'open_door.mp4'
    command = ['ffmpeg', '-v', 'error', '-nostdin', '-y', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
               '-s', '1600x900', '-framerate', '25', '-i', '-', '-an', '-c:v', 'libx264', '-crf', '17',
               '-threads', '4', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(output)]
    samples = {0}
    for phase, fraction in [('press', .92), ('push', .78), ('done', .5)]:
        ids = np.flatnonzero(rows['phase'] == phase)
        samples.add(20 * round(ids[int(fraction * len(ids))] / 20))
    with renderer(xml) as draw, subprocess.Popen(command, stdin=subprocess.PIPE) as process:
        try:
            for index in range(0, len(rows), 20):
                image = dashboard(draw, rows, index, case)
                process.stdin.write(image.tobytes())
                if index in samples:
                    image.save(trial / f"t{index/500:05.2f}.png")
        finally:
            process.stdin.close()
    if process.returncode:
        raise RuntimeError('ffmpeg encoding failed')
    print(output)
