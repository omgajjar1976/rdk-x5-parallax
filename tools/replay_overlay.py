"""Draws what the RDK X5 logged during a drive onto its replay: its lane fit, the cars and people it detected (with its distances), the signal state
it believed, and its camera view with its boxes. Used by tools/replay_video.py."""

import bisect
import json
import math
import pathlib
import sys

import cv2
import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent / 'sim'))
import ego_car as E  # noqa: E402

W, H = 1920, 1080
FX = W / 2 / math.tan(0.5)
CFX = E.WIDTH / 2 / math.tan(math.radians(E.HFOV_DEG) / 2)
D, HGT, PITCH = 24.0, 12.0, 0.30
GREEN, RED, AMBER, WHITE, CYAN, DARK = (90, 220, 70), (60, 60, 235), (40, 180, 255), (245, 245, 245), (235, 215, 50), (22, 18, 14)
LAMP = {'red': RED, 'amber': AMBER, 'green': GREEN}


class Drive:
    def __init__(self, folder, times, shots, caption):
        rows = lambda name: [json.loads(line) for line in open(folder / name) if line.startswith('{')]
        self.gt, self.plan = rows('gt.jsonl'), rows('planner.jsonl')
        self.ts, self.pt = [g['t'] for g in self.gt], [r['t'] for r in self.plan]
        self.times, self.shots, self.caption = times, shots, caption
        self.yaws = [self.gt[0]['yaw']]
        for g in self.gt[1:]:
            self.yaws.append(self.yaws[-1] + math.atan2(math.sin(g['yaw'] - self.yaws[-1]), math.cos(g['yaw'] - self.yaws[-1])))
        self.rerouted = next((r['t'] for r in self.plan if 'traffic' in str((r.get('map') or {}).get('note'))), None)

    def pose(self, t):
        i = min(max(bisect.bisect_right(self.ts, t) - 1, 0), len(self.ts) - 2)
        f = min(max((t - self.ts[i]) / (self.ts[i + 1] - self.ts[i] or 1), 0.0), 1.0)
        return self.gt[i]['x'] + f * (self.gt[i + 1]['x'] - self.gt[i]['x']), self.gt[i]['y'] + f * (self.gt[i + 1]['y'] - self.gt[i]['y']), self.yaws[i] + f * (self.yaws[i + 1] - self.yaws[i])


    def camera_poses(self):
        """The drone's pose at every saved frame, stepped exactly as the controller did (10 ms steps)."""
        out, cam_yaw, n, k = [], None, 0, 0
        while n < len(self.times):
            k += 1
            t = k * 0.01
            x, y, yaw = self.pose(t)
            cam_yaw = yaw if cam_yaw is None else cam_yaw + (1 - math.exp(-0.01 / 0.9)) * (yaw - cam_yaw)
            if t >= self.times[n] - 1e-9:
                out.append((t, x, y, yaw, cam_yaw))
                n += 1
        return out


    def draw(self, index, cam, memory):
        t, x, y, yaw, cyaw = cam
        img = cv2.imread(str(self.shots / 'full' / f'{index:05d}.jpg'))
        front = cv2.imread(str(self.shots / 'front' / f'{index:05d}.jpg'))
        r = self.plan[min(max(bisect.bisect_right(self.pt, t) - 1, 0), len(self.plan) - 1)]
        project = projector(x, y, cyaw)
        c, s = math.cos(yaw), math.sin(yaw)

        def world(fwd, left):
            return x + c * fwd - s * left, y + s * fwd + c * left

        # the lane the board follows
        lane = r.get('lane')
        if lane and r.get('junction') != 'crossing':
            c0, c1, c2, half = lane
            sides = []
            for side in (half, -half):
                pts = [project(*world(f, c0 + c1 * f + c2 * f * f + side), 0.03) for f in np.arange(4.5, 26.0, 1.5)]
                sides.append([p for p in pts if p])
            if len(sides[0]) > 2 and len(sides[1]) > 2:
                layer = img.copy()
                cv2.fillPoly(layer, [np.array(sides[0] + sides[1][::-1])], GREEN, cv2.LINE_AA)
                img = cv2.addWeighted(layer, 0.30, img, 0.70, 0)
                for side in sides:
                    cv2.polylines(img, [np.array(side)], False, GREEN, 5, cv2.LINE_AA)
        # the cars the board detects: its distance, placed on the car of the replay that stands there
        i = min(max(bisect.bisect_right(self.ts, t) - 1, 0), len(self.ts) - 1)
        others = {a['id']: a for a in self.gt[i]['actors'] if a['id'] != 'HIL_BOX' and (not a['id'].startswith('HIL') or a['id'] == 'HIL_PED_ZEBRA')}
        for cls, b, z in real_objects(r):
            if z is None or z > 60 or cls not in ('car', 'truck', 'bus', 'person'):
                continue
            ex, ey = world(1.72 + z, 0.04 + (E.WIDTH / 2 - (b[0] + b[2] / 2)) * z / CFX)
            same = [a for a in others.values() if a['id'].startswith('HIL_PED') == (cls == 'person')]
            best = min(same, key=lambda a: math.hypot(a['x'] + 1.4 * math.cos(a['yaw']) - ex, a['y'] + 1.4 * math.sin(a['yaw']) - ey), default=None)
            if best and math.hypot(best['x'] + 1.4 * math.cos(best['yaw']) - ex, best['y'] + 1.4 * math.sin(best['yaw']) - ey) < 4.0 + 0.12 * z:
                memory[best['id']] = (t, cls, z)
        for name, (seen, cls, z) in list(memory.items()):
            a = others.get(name)
            if a is None or t - seen > 0.6:
                continue
            ac, as_ = math.cos(a['yaw']), math.sin(a['yaw'])
            tall, size = (1.8, ((0.35, 0.35), (0.35, -0.35), (-0.35, -0.35), (-0.35, 0.35))) if name.startswith('HIL_PED') else (1.6, ((3.85, 1.07), (3.85, -1.07), (-1.04, -1.07), (-1.04, 1.07)))
            corners = [project(a['x'] + ac * f - as_ * w, a['y'] + as_ * f + ac * w, h) for h in (0.0, tall) for f, w in size]
            if any(p is None for p in corners):
                continue
            for k in range(4):
                for a1, b1 in ((k, (k + 1) % 4), (k + 4, (k + 1) % 4 + 4), (k, k + 4)):
                    cv2.line(img, corners[a1], corners[b1], CYAN, 2, cv2.LINE_AA)
            u = min(p[0] for p in corners)
            v = min(p[1] for p in corners) - 10
            label = f'{cls.upper()}  {z:.0f} m'
            (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_DUPLEX, 0.75, 2)
            cv2.rectangle(img, (u, v - th - 10), (u + tw + 12, v + 4), CYAN, -1)
            text(img, label, (u + 6, v - 4), 0.75, (20, 20, 20), 2)
        # the board's camera, with its boxes
        pw, ph = 640, 292  # the bottom rows are the car's own bonnet
        view = front.copy()
        for cls, b, z in real_objects(r):
            cv2.rectangle(view, (b[0], b[1]), (b[0] + b[2], b[1] + b[3]), CYAN, 2)
            text(view, f'{cls} {z:.0f}m' if z else cls, (b[0], b[1] - 5), 0.45, CYAN, 1)
        for lx, ly, lw, lh, colour in r.get('lamps') or []:
            col = {1: RED, 2: AMBER, 3: GREEN}.get(colour, WHITE)
            cv2.rectangle(view, (lx - 2, ly - 2), (lx + lw + 2, ly + lh + 2), col, 2)
        view = view[:ph]
        x0, y0 = W - pw - 30, 30
        panel(img, x0 - 8, y0 - 8, W - 22, y0 + ph + 46, 0.85)
        img[y0 : y0 + ph, x0 : x0 + pw] = view
        text(img, "Car's camera + what the RDK X5 detects", (x0 + 6, y0 + ph + 32), 0.72, WHITE, 1)
        # signal tracker
        panel(img, 30, H - 250, 560, H - 30)
        text(img, 'SIGNAL', (52, H - 208), 0.8, (190, 180, 170), 1)
        text(img, 'lamps: camera', (200, H - 208), 0.55, (190, 180, 170), 1)
        light = r.get('light') if r.get('junction') in ('approach', 'waiting') else None  # past the line the next signal's time would be shown
        for k, name in enumerate(('red', 'amber', 'green')):
            cv2.circle(img, (82 + k * 64, H - 155), 25, LAMP[name] if light == name else (60, 54, 50), -1, cv2.LINE_AA)
        told = r.get('signal') if light else None
        if told:
            text(img, f'{told[0]}  {told[1]:.0f} s', (270, H - 137), 1.1, LAMP.get(told[0], WHITE))
            text(img, 'timetable', (270, H - 175), 0.55, (190, 180, 170), 1)
        state = {'waiting': 'Stopped: waiting for green', 'approach': 'Approaching the junction', 'crossing': 'Crossing the junction'}.get(r.get('junction'), 'Cruising in lane')
        near = r.get('near') or []
        if r.get('state') == 'STOP_WAIT' and near and near[0] == 'person':
            state = 'Stopped for a person'
        elif r.get('state') == 'SLOW' and near and near[0] in ('car', 'truck', 'bus'):
            state = 'Following a slower vehicle'
        if r.get('reason') == 'arrived':
            state = 'Destination reached'
        if r.get('indicator') in ('left', 'right'):
            state += f'  ({r["indicator"]} indicator)'
        text(img, state, (52, H - 95), 0.75)
        i = min(max(bisect.bisect_right(self.ts, t) - 1, 0), len(self.ts) - 1)
        text(img, f'{self.gt[i]["v"] * 3.6:.0f} km/h', (52, H - 52), 0.9, CYAN)
        # title
        panel(img, 30, 30, 640, 130)
        text(img, 'PARALLAX  |  D-Robotics RDK X5', (50, 74), 0.95)
        text(img, 'replay of a board-in-the-loop drive, simulated town, 2x', (50, 112), 0.6, (190, 180, 170), 1)
        caption = self.caption
        if self.rerouted is not None and self.rerouted <= t < self.rerouted + 8:
            caption = 'Traffic report, road ahead blocked: new route planned'
        (tw, th), _ = cv2.getTextSize(caption, cv2.FONT_HERSHEY_DUPLEX, 1.1, 2)
        x1 = max(590, (W - tw) // 2)
        panel(img, x1 - 24, H - 105, min(x1 + tw + 24, W - 20), H - 35, 0.85)
        text(img, caption, (x1, H - 58), 1.1)
        return img


def projector(x, y, cyaw):
    px, py = x - D * math.cos(cyaw), y - D * math.sin(cyaw)
    c, s, cp, sp = math.cos(cyaw), math.sin(cyaw), math.cos(PITCH), math.sin(PITCH)

    def project(wx, wy, wz):
        dx, dy, dz = wx - px, wy - py, wz - HGT
        fwd, left = c * dx + s * dy, -s * dx + c * dy
        xc, zc = cp * fwd - sp * dz, sp * fwd + cp * dz
        if xc < 1.0:
            return None
        return int(W / 2 - FX * left / xc), int(H / 2 - FX * zc / xc)

    return project


def text(img, s, org, size, colour=WHITE, thick=2):
    cv2.putText(img, s, org, cv2.FONT_HERSHEY_DUPLEX, size, colour, thick, cv2.LINE_AA)


def panel(img, x0, y0, x1, y1, alpha=0.72):
    roi = img[y0:y1, x0:x1]
    img[y0:y1, x0:x1] = cv2.addWeighted(roi, 1 - alpha, np.full_like(roi, DARK), alpha, 0)


def real_objects(r):
    """The board's detections of that moment, without its own bonnet."""
    return [(c, b, z) for c, b, z in ((r.get('det') or {}).get('objs') or []) if b[2] < 400 and b[1] + b[3] < E.HEIGHT - 8]
