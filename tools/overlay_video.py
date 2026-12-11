#!/usr/bin/env python3
"""Add a perception window under the two Webots camera windows of a recorded drive. Nothing else in the video changes.
python3 tests/overlay_video.py <movie.mp4> <run dir> <out.mp4>
Boxes, distances and planner state are the ones the board LOGGED during that very drive (nothing is re-run); the picture
under them is the movie's own left-camera window at the frame the board's result was made from (movie time = sim time)."""

import bisect
import json
import subprocess
import sys

import cv2
import numpy as np

movie, run, out = sys.argv[1:4]
X, Y, W, H, BAR = 0, 669, 640, 352, 59  # below the depth window (it ends at y 668)
CAM = (3, 3, 572, 314)  # inside the camera window's frame, x0 y0 x1 y1
jl = lambda f: [json.loads(l) for l in open(f'{run}/{f}.jsonl') if l.endswith('\n')]
S, G = jl('planner'), jl('gt')
D = sorted((s['det'] for s in S if s.get('det')), key=lambda d: d['arrived'])
arrived, tick, gt = [d['arrived'] for d in D], [s['t'] for s in S], [g['t'] for g in G]
cap = cv2.VideoCapture(movie)
fps = cap.get(cv2.CAP_PROP_FPS)
frames = []  # the camera window of every frame, for looking back
while True:
    ok, f = cap.read()
    if not ok:
        break
    frames.append(cv2.resize(f[CAM[1] : CAM[3], CAM[0] : CAM[2]], (W, H), interpolation=cv2.INTER_CUBIC))
cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
size = int(cap.get(3)), int(cap.get(4))
ff = subprocess.Popen(
    [
        'ffmpeg',
        '-v',
        'error',
        '-y',
        '-f',
        'rawvideo',
        '-pix_fmt',
        'bgr24',
        '-s',
        f'{size[0]}x{size[1]}',
        '-r',
        str(fps),
        '-i',
        '-',
        '-c:v',
        'libx264',
        '-preset',
        'slow',
        '-crf',
        '18',
        '-pix_fmt',
        'yuv420p',
        '-movflags',
        '+faststart',
        out,
    ],
    stdin=subprocess.PIPE,
)
COLOR = {'person': (80, 255, 80), 'car': (0, 200, 255), 'truck': (0, 200, 255), 'bus': (0, 200, 255)}


def bonnet(b):  # the car's own hood, which the planner ignores
    return b[1] >= 262 and b[2] > 250


def text(img, s, xy, scale=0.5, color=(255, 255, 255), back=True):
    if back:
        (w, h), _ = cv2.getTextSize(s, cv2.FONT_HERSHEY_SIMPLEX, scale, 1)
        cv2.rectangle(img, (xy[0] - 2, xy[1] - h - 3), (xy[0] + w + 2, xy[1] + 3), (0, 0, 0), -1)
    cv2.putText(img, s, xy, cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)


i = 0
while True:
    ok, f = cap.read()
    if not ok:
        break
    t = i / fps
    k = bisect.bisect_right(arrived, t) - 1  # the newest result the planner had at this moment
    if k >= 0:
        d = D[k]
        view = frames[min(max(int(round(d['stamp'] * fps)), 0), len(frames) - 1)].copy()
        used = []
        for cls, box, z in sorted(d['objs'], key=lambda o: o[1][0]):
            x, y, w, h = (int(round(v)) for v in box)
            if bonnet((x, y, w, h)):
                continue
            c = COLOR.get(cls, (200, 200, 200))
            cv2.rectangle(view, (x, y), (x + w, y + h), c, 2)
            label = f'{cls} {z:.1f} m' if z is not None else f'{cls} ? m'
            wide = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.45, 1)[0][0] + 8
            ly, lx = max(y - 5, 44), min(max(x, 2), W - wide)
            while any(abs(ly - py) < 17 and lx < px + pw and px < lx + wide for px, py, pw in used):
                ly -= 17  # keep labels of nearby boxes apart (upwards: off the objects)
                if ly < 40:
                    ly = y + h + 15
            used.append((lx, ly, wide))
            text(view, label, (lx, ly), 0.45, c)
    else:
        view = np.zeros((H, W, 3), np.uint8)
    text(view, 'RDK X5 perception: boxes + stereo distance', (8, 18), 0.55)
    bar = np.full((BAR, W, 3), 22, np.uint8)
    j = bisect.bisect_right(tick, t) - 1
    if j >= 0:
        s, v = S[j], G[max(bisect.bisect_right(gt, t) - 1, 0)]['v']
        state = s.get('state', s['reason'])
        sc = {'DRIVE': (80, 255, 80), 'SLOW': (0, 220, 255), 'STOP_WAIT': (60, 90, 255), 'FAULT': (60, 60, 255)}.get(
            state, (255, 255, 255)
        )
        text(bar, f'Planner: {state}', (10, 23), 0.62, sc, False)
        gap = s.get('gap')
        text(
            bar,
            f'Car speed {max(v, 0) * 3.6:4.1f} km/h   command {s["speed"] * 3.6:4.1f} km/h',
            (250, 23),
            0.5,
            back=False,
        )
        ahead = f'{gap:.1f} m' if isinstance(gap, (int, float)) and gap < 60 else 'clear'
        text(bar, f'Gap to nearest object in our path (from bumper): {ahead}', (10, 47), 0.5, back=False)
    panel = np.vstack([view, bar])
    f[Y : Y + H + BAR, X : X + W] = panel[: size[1] - Y]
    cv2.rectangle(f, (X, Y), (X + W - 1, min(Y + H + BAR, size[1]) - 1), (255, 200, 0), 1)
    ff.stdin.write(f.tobytes())
    i += 1
ff.stdin.close()
assert ff.wait() == 0 and i == len(frames), (i, len(frames))
print(f'{out}: {i} frames at {fps:g} fps, {len(D)} board results drawn')
