"""Render only the measured states from the corresponding timestamped trial."""

import json
from functools import lru_cache
from pathlib import Path
import subprocess

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from display import Renderer
from motion import DT, LABEL, SETTLE

WIDTH, HEIGHT = 1920, 1080
FPS = 25
DARK, WHITE, MUTED, GREEN = '#101d2b', '#f3f8fc', '#afc3d4', '#5de3bc'
BLUE, ORANGE = '#77caff', '#ff9253'


@lru_cache(maxsize=24)
def font(size, style):
    folder = Path('/usr/share/fonts/truetype')
    name = {'cn': 'droid/DroidSansFallbackFull.ttf', 'reg': 'dejavu/DejaVuSans.ttf',
            'bold': 'dejavu/DejaVuSans-Bold.ttf', 'num': 'dejavu/DejaVuSansMono.ttf'}[style]
    return ImageFont.truetype(str(folder / name), size)


def label(draw, x, y, text, size, color=WHITE, style='cn', anchor='lm'):
    draw.text((x, y), text, fill=color, font=font(size, style), anchor=anchor)


def chart(draw, x, y, data, i, accent):
    # Same physical scale for both robots. A fit to the reference keeps the chart legible for small jogs.
    ref = data['target'][:, 1:3]
    center = (ref.min(axis=0) + ref.max(axis=0))/2
    scale = min(235 / max(.37, np.ptp(ref[:, 0])), 116 / max(.21, np.ptp(ref[:, 1])))

    def points(array):
        return list(map(tuple, ((array-center)*[scale, -scale] + [x, y]).round().astype(int)))

    draw.line(points(ref), '#506884', width=4)
    track = points(data['p'][:i+1, 1:3])
    if i:
        draw.line(track, fill=GREEN, width=4, joint='curve')
    tx, ty = track[-1]
    draw.ellipse((tx-6, ty-6, tx+6, ty+6), fill=accent)
    label(draw, x, y+77, 'Y / Z    ·    tool0', 17, MUTED, 'reg', 'mm')


class Movie:
    def __init__(self, runs):
        self.runs = runs
        self.tile = WIDTH//len(runs)
        self.panels = {}
        self.height = 720
        for robot, run in runs.items():
            info = json.loads((run / 'run.json').read_text())
            report = json.loads((run / 'metrics.json').read_text())
            if not info['active'] or not report['pass'] or info['robot'] != robot:
                raise ValueError('视频只使用通过验证的对应控制记录')
            with np.load(run / 'trace.npz') as f:
                data = {k: f[k] for k in ('q', 'p', 'target', 't', 'error_mm', 'error_deg', 'tau')}
            if self.panels and not np.allclose(self.times, data['t']):
                raise ValueError('两侧时间戳不一致')
            self.times = data['t']
            self.panels[robot] = (Renderer(robot, self.tile - 2, self.height, True), data)
        self.stride = round(1 / (FPS*DT))
        if abs(self.stride*DT*FPS - 1.) > 1.e-9:
            raise ValueError('录像必须按整数步采样')

    def frame(self, i):
        frame = Image.new('RGB', (WIDTH, HEIGHT), DARK)
        draw = ImageDraw.Draw(frame)
        label(draw, 46, 54, 'OCS2', 44, GREEN, 'bold')
        label(draw, 221, 54, '六轴机械臂末端跟踪', 36)
        label(draw, 750, 54, 'MuJoCo    /    MPC  50 Hz    /    SERVO  500 Hz', 24, MUTED, 'num')
        label(draw, 1870, 54, f'{self.times[i]:05.2f}  /  {self.times[-1]:.2f} s', 26, WHITE, 'num', 'rm')
        for k, (robot, (view, data)) in enumerate(self.panels.items()):
            offset = self.tile*k
            color = BLUE if robot == 'ur5' else ORANGE
            ref = data['target'][:-SETTLE]
            rgb = view.draw(data['q'][i], ref, data['p'][:i+1], data['target'][i], axes=True)
            frame.paste(Image.fromarray(rgb), (offset+1, 103))
            label(draw, offset+32, 147, LABEL[robot], 31, DARK, 'bold')
            draw.rectangle((offset+33, 178, offset+116, 184), fill='#1977b6' if robot == 'ur5' else '#e56821')
            p = 1000 * data['p'][i]
            label(draw, offset+42, 866, '工具位置', 23, MUTED)
            label(draw, offset+162, 866, 'X / Y / Z    (mm)', 20, MUTED, 'reg')
            label(draw, offset+42, 918, '   '.join(f'{x:6.1f}' for x in p), 32, WHITE, 'num')
            for col, (title, key, fmt) in enumerate([('位置误差', 'error_mm', '.3f'), ('姿态误差', 'error_deg', '.3f')]):
                x = offset+42+col*302
                label(draw, x, 984, title, 23, MUTED)
                value = format(data[key][i], fmt) + (' mm' if col == 0 else '°')
                label(draw, x+118, 984, value, 25, color, 'num')
            chart(draw, offset+self.tile-177, 922, data, i, color)
        draw.line([(0, 1031), (WIDTH, 1031)], '#2a4156', width=4)
        draw.line([(0, 1031), (round(WIDTH*i/(len(self.times)-1)), 1031)], GREEN, width=4)
        label(draw, 46, 1056, '固定基座仿真　｜　虚线为目标轨迹　｜　绿色为实测轨迹', 19, MUTED)
        label(draw, 1874, 1056, 'base_link    /    tool0', 18, MUTED, 'num', 'rm')
        return frame

    def segment(self, output, indices, preview):
        command = ['ffmpeg', '-nostdin', '-hide_banner', '-loglevel', 'error', '-n',
                   '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{WIDTH}x{HEIGHT}', '-r', str(FPS),
                   '-i', '-', '-an', '-c:v', 'libx264', '-threads', '3', '-crf', '16', '-pix_fmt', 'yuv420p',
                   str(output)]
        with subprocess.Popen(command, stdin=subprocess.PIPE) as encoder:
            for i in indices:
                frame = self.frame(i)
                if i == (int(len(self.times)*.86)//self.stride)*self.stride:
                    frame.save(preview, quality=95)
                encoder.stdin.write(frame.tobytes())
            encoder.stdin.close()
            if encoder.wait():
                raise RuntimeError('FFmpeg 编码失败')

    def encode(self, basename):
        basename.parent.mkdir(parents=True, exist_ok=True)
        output = basename.with_suffix('.mp4')
        if output.exists():
            raise FileExistsError(output)
        parts = next(iter(self.runs.values())).parent / (basename.name + '-parts')
        parts.mkdir(exist_ok=True)
        preview = basename.with_suffix('.jpg')
        names = []
        for start in range(0, len(self.times), 2*FPS*self.stride):
            end = min(start + 2*FPS*self.stride, len(self.times))
            part = parts / f'{start:04d}.mp4'
            if not part.exists():
                from uuid import uuid4
                tmp = parts / f'incomplete-{uuid4().hex}.mp4'
                self.segment(tmp, range(start, end, self.stride), preview)
                tmp.rename(part)
            names.append(f"file '{part.name}'")
            print(f'仿真时间 {self.times[end-1]:.2f} / {self.times[-1]:.2f} s', flush=True)
        listing = parts / 'files.txt'
        listing.write_text('\n'.join(names)+'\n')
        subprocess.run(['ffmpeg', '-nostdin', '-loglevel', 'error', '-n', '-f', 'concat',
                        '-i', str(listing), '-c', 'copy', '-movflags', '+faststart', str(output)], check=True)
        return output
