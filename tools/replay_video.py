#!/usr/bin/env python3
"""A highlight video from logged board-in-the-loop drives: each clip is replayed in Webots (no board, no traffic simulator), filmed from a drone and
from the car's camera, and drawn over with what the board logged.   sim/scenarios/hidden.sh python3 tools/replay_video.py <out folder> [clip ...]"""

import math
import os
import pathlib
import subprocess
import sys

import cv2
import numpy as np

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'tools'))
import replay_overlay as O  # noqa: E402

sys.path.insert(0, str(ROOT / 'sim/scenarios'))
from town_suite import ZEBRA_TRIGGER_M  # noqa: E402

FPS, SPEED = 24, 2.0
# drive folder (sim/data/drive), sim seconds from and to, caption, extra environment of the replay
CLIPS = {
    'left_turn': ('1210_233603_town', 0.0, 72.0, 'Waits for the left arrow, turns, and drives on', {}),
    'zebra': ('1211_000557_town', 2.0, 28.0, 'Stops for a person on the crossing, then goes on', {'HIL_ZEBRA': str(ZEBRA_TRIGGER_M)}),
    'right_turn': ('1210_233450_town', 0.0, 32.0, 'Turns right into the correct lane', {}),
    'replan': ('1210_235822_town', 6.0, 84.0, 'Waits, turns and takes another way', {}),
    'follow': ('1210_233927_town', 20.0, 92.0, 'Follows a slower vehicle and queues behind it', {}),
}


def frame_times(gt, start, end):
    """Sim time of every video frame. A long stand (a red light) is shortened to its first and last two seconds."""
    stands, since = [], None
    for g in gt:
        if g['v'] < 0.1 and since is None:
            since = g['t']
        elif g['v'] >= 0.1 and since is not None:
            stands.append((since, g['t']))
            since = None
    if since is not None:
        stands.append((since, gt[-1]['t']))
    cut = [(a + 2.0, b - 2.0) for a, b in stands if b - a > 5.0]
    times = np.arange(max(start, 0.02), min(end, gt[-1]['t']), SPEED / FPS)
    return [float(t) for t in times if not any(a < t < b for a, b in cut)]


def replay_world(front):
    """The town without its traffic simulator, the car moved by nobody, plus a camera robot that does the moving and filming."""
    world = (ROOT / 'sim/worlds/rdk_town.wbt').read_text()
    world = world[: world.index('SumoInterface {')] + world[world.index('\n}\n', world.index('SumoInterface {')) + 3 :]
    car = world.index('DEF WEBOTS_VEHICLE0')
    world = world[:car] + world[car:].replace('controller "ros_bridge"', 'controller "<none>"', 1)
    w, h, fov = (O.E.WIDTH, O.E.HEIGHT, math.radians(O.E.HFOV_DEG)) if front else (O.W, O.H, 1.0)
    world += (f'Robot {{\n  translation 0 0 150\n  name "top view"\n  children [ Camera {{ name "top" width {w} height {h} fieldOfView {fov:.5f} '
              f'near {0.1 if front else 1} antiAliasing TRUE }} ]\n  controller "still_cam"\n  supervisor TRUE\n}}\n')
    path = ROOT / 'sim/worlds' / f'_replay_{"front" if front else "full"}.wbt'
    path.write_text(world)
    return path


def render(name, out):
    folder, start, end, caption, env = CLIPS[name]
    drive = O.Drive(ROOT / 'sim/data/drive' / folder, [], out / name, caption)
    drive.times = frame_times(drive.gt, start, end)
    for view in ('full', 'front'):
        shots = out / name / view
        shots.mkdir(parents=True, exist_ok=True)
        if len(list(shots.glob('*.jpg'))) == len(drive.times):
            continue
        (out / name / 'times').write_text(' '.join(f'{t:.4f}' for t in drive.times))
        world = replay_world(view == 'front')
        run = dict(os.environ, GT=str(drive_file(folder)), TIMES=str(out / name / 'times'), SHOT_DIR=str(shots), **env)
        run.update({'FRONT': '1'} if view == 'front' else {})
        with open(out / name / f'{view}.log', 'w') as log:
            subprocess.run(['webots', '--mode=fast', '--batch', '--no-rendering', '--stdout', '--stderr', str(world)], env=run, stdout=log, stderr=log, timeout=3600)
        world.unlink()
        world.with_name(f'.{world.stem}.wbproj').unlink(missing_ok=True)
        got = len(list(shots.glob('*.jpg')))
        if got != len(drive.times):
            raise SystemExit(f'{name} {view}: {got} of {len(drive.times)} frames, see {out / name / view}.log')
        print(name, view, got, 'frames', flush=True)
    return drive


def drive_file(folder):
    return ROOT / 'sim/data/drive' / folder / 'gt.jsonl'


def card(lines):
    img = np.full((O.H, O.W, 3), O.DARK, np.uint8)
    y = O.H // 2 - 60 * (len(lines) - 1)
    for text, size, colour in lines:
        (tw, _), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_DUPLEX, size, 2)
        O.text(img, text, ((O.W - tw) // 2, y), size, colour)
        y += 120
    return img


def main(out, names):
    out = pathlib.Path(out).resolve()
    drives = [render(name, out) for name in names]
    movie = out / 'reel.mp4'
    ff = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'bgr24', '-s', f'{O.W}x{O.H}', '-r', str(FPS), '-i', '-',
                           '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '21', '-movflags', '+faststart', str(movie)], stdin=subprocess.PIPE)
    intro = card([('PARALLAX', 3.0, O.CYAN), ('A self-driving car in simulation. Its brain is a real D-Robotics RDK X5.', 1.2, O.WHITE),
                  ('Every clip: a drive the board made, replayed and drawn with what it logged.', 0.9, (190, 180, 170))])
    ending = card([('21 of 21 scenarios passed, board in the loop', 1.6, O.WHITE), ('4.2 km, 0 collisions, 106 ms median from image to command', 1.3, O.CYAN),
                   ('github.com/omgajjar1976/rdk-x5-parallax', 1.1, (190, 180, 170))])
    for _ in range(3 * FPS):
        ff.stdin.write(intro.tobytes())
    for drive in drives:
        memory = {}
        for n, cam in enumerate(drive.camera_poses()):
            ff.stdin.write(drive.draw(n, cam, memory).tobytes())
    for _ in range(4 * FPS):
        ff.stdin.write(ending.tobytes())
    ff.stdin.close()
    ff.wait()
    print(movie, 'seconds', round(7 + sum(len(d.times) for d in drives) / FPS, 1))


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2:] or list(CLIPS))
