#!/usr/bin/env python3
"""Parallax dashboard: one window that shows what the car sees, measures, decides and how fast, next to the simulator's truth.
Runs on the LAPTOP only, as a subscriber: nothing is added to the board's work and no extra images cross the link.
Start it with tools/dashboard.sh (it sets up ROS and the DDS link). Keys: q quit | r record on/off | s screenshot | p freeze | f full screen.
Recording is OFF unless asked for (--record or key r), stops by itself after --max-record-min (default 5) and is a plain mp4."""
import argparse
import collections
import json
import os
import re
import signal
import subprocess
import sys
import threading
import time

import cv2
import numpy as np
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from ai_msgs.msg import PerceptionTargets
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, Empty, Float32, String

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'src'))
sys.path.insert(0, os.path.join(HERE, '..', 'sim', 'scenarios'))
from dash_logic import box_xywh, match_truth, nearest_row, parse_xwd, path_in_car, stats, top_down  # noqa: E402
from planner_logic import is_bonnet  # noqa: E402
from lane_geom import LaneTracker, X_MAX, X_MIN, Y_MAX, centre_y  # noqa: E402

import dash_ui as ui                                                       # noqa: E402

WINDOW = 'Parallax'
W, H = 1920, 1080
KEEP_S = 20.0


class Dash(Node):
    def __init__(self, gt_path):
        super().__init__('parallax_dashboard', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.lock = threading.Lock()
        self.sim_t, self.clock_pts = 0.0, collections.deque(maxlen=200)
        self.K = None                                   # fx, cx, cy
        self.frames = collections.OrderedDict()         # image stamp -> left BGR
        self.depth, self.right = None, None
        self.dets = None                                # (stamp, [dict])
        self.lanes = collections.deque(maxlen=60)      # lane messages, matched to the shown image by stamp
        self.state = {}
        self.cmd = None                                 # speed, steer actually sent (after the safety node)
        self.estop = False
        self.speed = 0.0
        self.perf = collections.deque(maxlen=400)       # (wall, dict)
        self.delay = collections.deque(maxlen=400)      # (wall, image-to-command ms in simulator time)
        self.spd = collections.deque(maxlen=400)
        self.cmdspd = collections.deque(maxlen=400)
        self.gt = []                                    # gt.jsonl rows
        self.errs = collections.deque(maxlen=500)       # measured - true distance, metres
        self.table = []
        self.webots, self.use_webots = None, False
        self.last_img_wall = 0.0
        self.create_subscription(Clock, '/clock', self.on_clock, 10)
        self.create_subscription(Image, '/hil/stereo/nv12/image_raw', self.on_nv12, qos_profile_sensor_data)
        self.create_subscription(Image, '/hil/stereo/left/image_raw', self.on_bgr, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/hil/stereo/left/camera_info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, '/hil/ground_truth/depth', self.on_depth, qos_profile_sensor_data)
        self.create_subscription(PerceptionTargets, '/stereo_yolo/detections', self.on_dets, 10)
        self.create_subscription(String, '/stereo_yolo/lane', lambda m: self.lanes.append(json.loads(m.data)), 10)
        self.create_subscription(String, '/stereo_yolo/perf', self.on_perf, 10)
        self.create_subscription(String, '/hil/planner/state', lambda m: setattr(self, 'state', json.loads(m.data)), 10)
        self.create_subscription(AckermannDriveStamped, '/hil/cmd_drive', self.on_cmd, 1)
        self.create_subscription(Float32, '/hil/ego/speed', self.on_speed, 10)
        # as the safety node: true latches (false does not release), only the reset topic clears it
        self.create_subscription(Bool, '/hil/estop', lambda m: setattr(self, 'estop', self.estop or m.data), 10)
        self.create_subscription(Empty, '/hil/estop_reset', lambda m: setattr(self, 'estop', False), 10)
        self.gt_path = gt_path
        if gt_path:
            threading.Thread(target=self.tail_gt, daemon=True).start()

    # ---- inputs
    def on_clock(self, m):
        self.sim_t = m.clock.sec + m.clock.nanosec * 1e-9
        self.clock_pts.append((time.monotonic(), self.sim_t))

    def on_info(self, m):
        self.K = (m.k[0], m.k[2], m.k[5])

    def keep(self, stamp, bgr):
        self.last_img_wall = time.monotonic()
        self.frames[stamp] = bgr
        while len(self.frames) > 30:
            self.frames.popitem(last=False)

    def on_nv12(self, m):
        yuv = np.frombuffer(m.data, np.uint8).reshape(m.height * 3 // 2, m.width)
        bgr = cv2.cvtColor(yuv, cv2.COLOR_YUV2BGR_NV12)
        self.right = bgr[m.height // 2:].copy()
        self.keep(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, bgr[:m.height // 2].copy())

    def on_bgr(self, m):
        if time.monotonic() - self.last_img_wall > 1.0:      # only when no NV12 pair is arriving
            self.keep(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)[:, :, :3].copy())

    def on_depth(self, m):
        d = np.frombuffer(m.data, np.float32).reshape(m.height, m.width)
        self.depth = d.copy()

    def on_dets(self, m):
        out = []
        for t in m.targets:
            r = t.rois[0]
            a = {x.type: x.value for x in t.attributes}
            out.append({'name': t.type, 'box': (r.rect.x_offset, r.rect.y_offset, r.rect.x_offset + r.rect.width, r.rect.y_offset + r.rect.height),
                        'conf': r.confidence, 'z': a.get('distance_m', float('nan')), 'patches': int(a.get('patches', 0))})
        stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.gt and self.K:
            g = nearest_row(self.gt, stamp)
            for d in out:
                tr = match_truth(g, d['box'], d['z'], self.K[0], self.K[1]) if g and abs(g['t'] - stamp) < 0.15 else None
                d['truth'] = tr
                if tr and d['z'] == d['z']:
                    self.errs.append((tr[1], d['z'] - tr[1]))
        self.dets = (stamp, out)

    def on_perf(self, m):
        self.perf.append((time.monotonic(), json.loads(m.data)))

    def on_cmd(self, m):
        self.cmd = (m.drive.speed, m.drive.steering_angle)
        stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.delay.append((time.monotonic(), 1e3 * (self.sim_t - stamp)))
        self.cmdspd.append((time.monotonic(), m.drive.speed))

    def on_speed(self, m):
        self.speed = m.data
        self.spd.append((time.monotonic(), m.data))

    def tail_gt(self):
        f = None
        while True:
            if f is None and os.path.exists(self.gt_path):
                f = open(self.gt_path)
            line = f.readline() if f else ''
            if line.endswith('\n'):
                self.gt.append(json.loads(line))
                del self.gt[:-1500]
            else:
                if f and line:
                    f.seek(f.tell() - len(line))
                time.sleep(0.03)

    # ---- the window capture of Webots (optional, a few frames a second)
    def capture_webots(self):
        wid, found = None, 0.0
        while True:
            try:
                if time.monotonic() - found > 5:
                    tree = subprocess.run(['xwininfo', '-root', '-tree'], capture_output=True, text=True, timeout=3).stdout
                    best = 0
                    for ln in tree.splitlines():
                        m = re.search(r'(\d+)x(\d+)\+', ln)
                        if m and 'webots-bin' in ln and int(m[1]) * int(m[2]) > best:
                            best, wid = int(m[1]) * int(m[2]), ln.split()[0]
                    found = time.monotonic()
                if wid:
                    img = parse_xwd(subprocess.run(['xwd', '-silent', '-id', wid], capture_output=True, timeout=3).stdout)
                    self.webots = None if img is None else np.ascontiguousarray(img)
            except (subprocess.SubprocessError, OSError):
                self.webots = None
            time.sleep(0.4)

    truth_path = None

    def load_truth(self):
        try:
            from lane_score import route_path
            self.truth_path = route_path()
        except Exception as e:                           # no sumo net or no scoring modules: the panel just stays empty
            print('dashboard: no true lane,', e)

    def truth_lane(self, g):
        """True lane centre ahead of the car, in the frame of the measured lane."""
        out = path_in_car(self.truth_path, g)
        return out[(out[:, 0] > X_MIN - 1) & (out[:, 0] < X_MAX + 1)]

    # ---- drawing (all in 1920x1080; the look is in dash_ui.py)
    def hero(self, c, bgr, dets, fit):
        """The camera image with the measured lane and every detection on it."""
        x, y, w, h = c.card(12, 168, 1088, 628, 'What the car sees', 'lane region from the lane fit, no segmentation network')
        base = bgr.copy()
        if fit and self.K:
            fx, cx, cy = self.K
            sides = []
            for sgn in (-1, 1):
                pts = []
                for xm in np.linspace(X_MIN, X_MAX, 30):
                    lat, z = centre_y(fit, xm) + sgn * fit[3], xm - 1.72
                    pts.append((cx - fx * (lat - 0.04) / z, cy + fx * 1.70 / z))
                sides.append(np.array(pts))
            shade = base.copy()
            cv2.fillPoly(shade, [np.vstack([sides[0], sides[1][::-1]]).astype(np.int32)], ui.GREEN)
            base = cv2.addWeighted(shade, 0.22, base, 0.78, 0)
            for side in sides:
                cv2.polylines(base, [side.astype(np.int32)], False, ui.GREEN, 2, cv2.LINE_AA)
        placed = c.image(base, x, y, w, h)
        if not placed:
            return
        s, ox, oy = placed
        used = []                                           # label boxes already placed, so they do not cover each other
        for d in sorted(dets, key=lambda d: d['box'][0]):
            x0, y0, x1, y1 = (int(v * s) for v in d['box'])
            x0, x1, y0, y1 = x0 + ox, x1 + ox, y0 + oy, y1 + oy
            if is_bonnet(box_xywh(d['box'])):                         # the planner ignores the car's own bonnet: so does the truth table
                cv2.rectangle(c.img, (x0, y0), (x1, y1), ui.FAINT, 1, cv2.LINE_AA)
                c.text(x0 + 8, y0 + 18, f"{d['name']}: own bonnet, ignored", 13, ui.DIM)
                continue
            z = d['z']
            col = ui.DIM if z != z else ui.GREEN if z > 12 else ui.AMBER if z > 6 else ui.RED
            arm = max(6, min(20, (x1 - x0) // 3, (y1 - y0) // 3))
            cv2.rectangle(c.img, (x0, y0), (x1, y1), col, 1, cv2.LINE_AA)
            for px, py, dx, dy in ((x0, y0, 1, 1), (x1, y0, -1, 1), (x0, y1, 1, -1), (x1, y1, -1, -1)):   # corner brackets
                cv2.line(c.img, (px, py), (px + dx * arm, py), col, 4, cv2.LINE_AA)
                cv2.line(c.img, (px, py), (px, py + dy * arm), col, 4, cv2.LINE_AA)
            main = f"{d['name']}  {z:.1f} m" if z == z else f"{d['name']}  ? m"
            true = f"true {d['truth'][1]:.1f}" if d.get('truth') else ''
            lw = int(c.width(main, 16, 'b') + (c.width(true, 13) + 10 if true else 0)) + 16
            lx, ly = min(x0, ox + w - lw - 4), max(oy + 2, y0 - 28)
            while any(lx < b[2] and lx + lw > b[0] and ly < b[3] and ly + 24 > b[1] for b in used) and ly > oy + 28:
                ly -= 27
            used.append((lx, ly, lx + lw, ly + 24))
            c.rect(lx, ly, lw, 24, col, 5)
            c.text(lx + 8, ly + 12, main, 16, ui.BLACK, 'b', 'lm')
            if true:
                c.text(lx + lw - 8, ly + 13, true, 13, ui.BLACK, 'r', 'rm')

    def eyes(self, c, bgr):
        names = ('Left camera', 'Webots window' if self.use_webots else 'Right camera', 'Depth: simulator truth')
        depth = None
        if self.depth is not None:
            dm = np.where(np.isfinite(self.depth), np.clip(self.depth, 0, 40), 40)
            depth = cv2.applyColorMap((255 - dm / 40 * 255).astype(np.uint8), cv2.COLORMAP_TURBO)
        images = (bgr, self.webots if self.use_webots else self.right, depth)
        for i, (name, img) in enumerate(zip(names, images)):
            x, y, w, h = c.card(12 + 367 * i, 808, 354, 260, name, 'not used by the car' if i == 2 else '')
            c.image(img, x, y, w, h, 'Webots window not found' if i == 1 and self.use_webots else 'no image')

    def top_view(self, c, bgr, fit, g, dets):
        err = None
        if fit and g and self.truth_path is not None:
            pts = self.truth_lane(g)
            ahead = pts[(pts[:, 0] > 7) & (pts[:, 0] < 12)]
            if len(ahead):
                err = centre_y(fit, ahead[:, 0].mean()) - ahead[:, 1].mean()
        note = 'no lane' if not fit else '' if err is None else f'error at 7-12 m: {100 * err:+.0f} cm'
        x, y, w, h = c.card(1112, 168, 392, 400, 'Lane from above', note,
                            ui.AMBER if not fit else ui.RED if err is not None and abs(err) >= 0.3 else ui.GREEN)
        if not self.K:
            c.image(None, x, y, w, h - 28)
            return
        fx, cx, cy = self.K
        if not hasattr(self, 'tracker'):
            self.tracker = LaneTracker(fx, fx, cx, cy, 1.70, 1.72, 0.04)
        tr = self.tracker
        top = top_down(tr, cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY))
        ridge = cv2.morphologyEx(top, cv2.MORPH_TOPHAT, tr.kernel)
        S = 18.6                                            # px per metre
        vw, vh = int(2 * Y_MAX * S), int((X_MAX - X_MIN) * S)
        view = cv2.cvtColor(cv2.resize(top, (vw, vh)), cv2.COLOR_GRAY2BGR) // 3
        view[cv2.resize(ridge, (vw, vh)) > 40] = ui.AMBER

        def to_px(xm, ym):
            return int((Y_MAX - ym) * S), int(vh - (xm - X_MIN) * S)
        if g and self.truth_path is not None:
            pts = self.truth_lane(g)
            if len(pts) > 1:
                cv2.polylines(view, [np.array([to_px(a, b) for a, b in pts], np.int32)], False, ui.VIOLET, 5, cv2.LINE_AA)
        if fit:
            for off in (0, fit[3], -fit[3]):
                p = [to_px(a, centre_y(fit, a) + off) for a in np.linspace(X_MIN, X_MAX, 40)]
                cv2.polylines(view, [np.array(p, np.int32)], False, ui.GREEN, 1 if off else 2, cv2.LINE_AA)
        for d in dets:
            if d['z'] == d['z'] and X_MIN <= d['z'] + 1.72 <= X_MAX and not is_bonnet(box_xywh(d['box'])):
                u = (d['box'][0] + d['box'][2]) / 2
                cv2.circle(view, to_px(d['z'] + 1.72, -(u - cx) * d['z'] / fx + 0.04), 7, ui.ACC, -1, cv2.LINE_AA)
        c.image(view, x, y, w, h - 28)
        lx = x + 4
        for label, col in (('measured', ui.GREEN), ('true (sim)', ui.VIOLET), ('paint found', ui.AMBER), ('objects', ui.ACC)):
            c.rect(lx, y + h - 15, 10, 10, col, 3)
            c.text(lx + 15, y + h - 6, label, 12, ui.DIM)
            lx += int(c.width(label, 12)) + 32

    def metrics(self, now):
        P = [(t, p) for t, p in self.perf if now - t <= KEEP_S]
        D = [(t, v) for t, v in self.delay if now - t <= KEEP_S]
        tot, d = [p['total_ms'] for _, p in P], [v for _, v in D]
        w = [(t, s) for t, s in self.clock_pts if now - t <= 5]
        return {'P': P, 'D': D,
                'perception': float(np.median(tot)) if tot else None, 'perception95': float(np.percentile(tot, 95)) if tot else None,
                'delay': float(np.median(d)) if d else None, 'delay95': float(np.percentile(d, 95)) if d else None,
                'fps': (len(P) - 1) / (P[-1][0] - P[0][0]) if len(P) > 2 and P[-1][0] > P[0][0] else None,
                'rtf': (w[-1][1] - w[0][1]) / (w[-1][0] - w[0][0]) if len(w) > 2 and w[-1][0] > w[0][0] else None}

    def verdict(self):
        """-> (state, reason, colour) of the planner."""
        reason = self.state.get('reason', '-')
        if self.estop:
            return 'E-STOP', reason, ui.RED
        col = ui.RED if reason in ('brake', 'stop', 'estop', 'no lane') else ui.GREEN if reason in ('clear', 'cruise') else ui.AMBER
        return self.state.get('state', 'waiting'), reason, col if self.state else ui.FAINT

    def header(self, c, m):
        c.text(16, 44, 'PARALLAX', 30, ui.INK, 'b')
        x = 28 + c.width('PARALLAX', 30, 'b')
        c.rect(x, 20, 2, 28, ui.ACC, 1)
        c.text(x + 16, 41, 'stereo perception · planning · safety   |   D-Robotics RDK X5', 16, ui.DIM, 'm')
        state, reason, col = self.verdict()
        label = f'{state}  ·  {reason}'
        c.pill(1904 - int(c.width(label, 17, 'b')) - 24, 34, label, col, size=17, h=36)
        c.text(1560, 41, f'sim time {self.sim_t:6.1f} s', 15, ui.DIM, 'm', 'rs')
        num = lambda v, f='{:.0f}': '–' if v is None else f.format(v)
        gap = self.state.get('gap')
        tiles = (('Perception', num(m['perception']), 'ms', f"95th {num(m['perception95'])} ms", ui.INK),
                 ('Image to command', num(m['delay']), 'ms', f"95th {num(m['delay95'])} ms", ui.INK),
                 ('Frame rate', num(m['fps'], '{:.1f}'), '/s', 'perception results', ui.INK),
                 ('Simulation speed', num(m['rtf'], '{:.2f}'), '×', '1.00 = real time', ui.INK),
                 ('Car speed', f'{3.6 * self.speed:.1f}', 'km/h', f"wants {3.6 * self.state.get('speed', 0):.0f}", ui.ACC),
                 ('Gap ahead', num(gap, '{:.1f}'), 'm' if gap is not None else '', 'in our lane', ui.INK))
        for i, (label, value, unit, sub, color) in enumerate(tiles):
            c.tile(12 + 317 * i, 68, 305, 88, label, value, unit, sub, color)

    def decision(self, c):
        x, y, w, h = c.card(1516, 820, 392, 248, 'Planner and safety')
        state, reason, col = self.verdict()
        c.text(x + 6, y + 34, state, 30, col, 'b')
        c.pill(x + w - int(c.width(reason, 14, 'b')) - 28, y + 23, reason, col, size=14)
        steer = float(np.degrees(self.state.get('steer', 0) or 0))
        near = self.state.get('near')
        rows = (('Speed sent to the car', f'{3.6 * (self.cmd[0] if self.cmd else 0):.1f} km/h'),
                ('Nearest object in lane', '–' if not near else f"{near[0]}  {'?' if near[2] is None else f'{near[2]:.1f}'} m"),
                ('E-stop', 'ACTIVE' if self.estop else 'not pressed'),
                ('Steering', f"{abs(steer):.1f}° {'left' if steer > 0.05 else 'right' if steer < -0.05 else ''}"))
        for i, (k, v) in enumerate(rows):
            yy = y + 68 + 28 * i
            c.text(x + 6, yy, k, 14, ui.DIM)
            c.text(x + w - 6, yy, v, 15, ui.INK, 'm', 'rs')
        by, mid = y + h - 16, x + w // 2
        c.rect(x + 6, by, w - 12, 8, ui.CARD2, 4)
        end = mid - int(np.clip(steer / 20.0, -1, 1) * (w / 2 - 8))       # left steer fills leftwards
        c.rect(min(mid, end), by, max(3, abs(end - mid)), 8, ui.ACC, 3)

    def truth_panel(self, c):
        x, y, w, h = c.card(1516, 168, 392, 400, 'Distance vs truth', 'truth shown only, never used')
        cols = (x + 6, x + 192, x + 272, x + w - 6)
        for cx_, name, anchor in zip(cols, ('object', 'measured', 'true', 'error'), ('ls', 'rs', 'rs', 'rs')):
            c.text(cx_, y + 14, name, 12, ui.FAINT, 'm', anchor)
        shown = [d for d in (self.dets[1] if self.dets else []) if not is_bonnet(box_xywh(d['box']))][:7]
        if not self.gt_path:
            c.text(x + w / 2, y + 90, 'no truth file (real hardware has none)', 14, ui.FAINT, 'r', 'ms')
        elif not shown:
            c.text(x + w / 2, y + 90, 'no objects in view', 14, ui.FAINT, 'r', 'ms')
        for i, d in enumerate(shown):
            yy, z, tr = y + 40 + 25 * i, d['z'], d.get('truth')
            col = ui.FAINT if not tr or z != z else ui.GREEN if abs(z - tr[1]) <= max(0.5, 0.05 * tr[1]) else ui.RED
            if i % 2 == 0:
                c.rect(x, yy - 17, w, 24, ui.CARD2, 5)
            c.text(cols[0], yy, d['name'][:16], 15, ui.INK)
            c.text(cols[1], yy, '?' if z != z else f'{z:.2f} m', 15, ui.INK, 'm', 'rs')
            c.text(cols[2], yy, '–' if not tr else f'{tr[1]:.2f} m', 15, ui.DIM, 'r', 'rs')
            c.text(cols[3], yy, f'{z - tr[1]:+.2f} m' if tr and z == z else '–', 15, col, 'b', 'rs')
        yy = y + h - 104
        c.rect(x + 6, yy, w - 12, 1, ui.LINE, 0)
        for cx_, name, anchor in zip((x + 6, x + 192, x + 272, x + w - 6), ('range', 'readings', 'median', '95th'), ('ls', 'rs', 'rs', 'rs')):
            c.text(cx_, yy + 19, name, 12, ui.FAINT, 'm', anchor)
        for i, (lo, hi) in enumerate(((0, 10), (10, 20), (20, 99))):
            st = stats([e for t, e in self.errs if lo <= t < hi])
            row = yy + 42 + 22 * i
            c.text(cols[0], row, f'{lo}–{hi} m' if hi < 99 else f'over {lo} m', 14, ui.DIM)
            for cx_, v in zip(cols[1:], (st[0], f'{st[1]:.2f} m', f'{st[2]:.2f} m') if st else ('–', '–', '–')):
                c.text(cx_, row, v, 14, ui.INK, 'm', 'rs')

    def render(self, now):
        with self.lock:
            stamps = list(self.frames)
        if not stamps:
            return None
        dstamp, dets = self.dets if self.dets else (None, [])
        shown = dstamp if dstamp in self.frames else stamps[-1]        # boxes drawn on the image they were computed from
        bgr = self.frames[shown]
        g = nearest_row(self.gt, shown) if self.gt else None
        lane = min(list(self.lanes), key=lambda m: abs(m['stamp'] - shown), default=None)
        fit = lane['fit'] if lane and abs(lane['stamp'] - shown) < 1.0 else None
        m = self.metrics(now)
        c = ui.Canvas(W, H)
        self.header(c, m)
        self.hero(c, bgr, dets, fit)
        self.eyes(c, bgr)
        self.top_view(c, bgr, fit, g, dets)
        self.truth_panel(c)
        x, y, w, h = c.card(1112, 580, 392, 228, 'Perception time', 'ms per frame')
        c.chart(x + 4, y, w - 8, h, [(n, col, [(t, p[k]) for t, p in m['P']]) for n, col, k in
                                     (('total', ui.ACC, 'total_ms'), ('model', ui.BLUE, 'yolo_ms'), ('stereo', ui.GREEN, 'stereo_ms'))], now, KEEP_S, 40)
        x, y, w, h = c.card(1516, 580, 392, 228, 'Image to command', 'ms, camera to car')
        c.chart(x + 4, y, w - 8, h, [('delay', ui.VIOLET, m['D'])], now, KEEP_S, 150)
        x, y, w, h = c.card(1112, 820, 392, 248, 'Speed', 'km/h')
        c.chart(x + 4, y, w - 8, h, [('car', ui.GREEN, [(t, 3.6 * v) for t, v in self.spd]),
                                     ('command', ui.AMBER, [(t, 3.6 * v) for t, v in self.cmdspd])], now, KEEP_S, 20)
        self.decision(c)
        return c.finish()


def waiting():
    c = ui.Canvas(W, H)
    c.text(W / 2, H / 2 - 20, 'PARALLAX', 64, ui.INK, 'b', 'mm')
    c.rect(W / 2 - 40, H / 2 + 26, 80, 4, ui.ACC, 2)
    c.text(W / 2, H / 2 + 70, 'waiting for the camera images', 22, ui.DIM, 'r', 'mm')
    return c.finish()


def overlay(img, x, label, color):
    """A badge in the header, drawn on the finished frame."""
    w = int(ui.Canvas.width(label, 15, 'b')) + 24
    c = ui.Canvas(w, 36)
    c.img[:] = ui.BG
    c.pill(0, 18, label, color, size=15, h=36)
    img[16:52, x:x + w] = c.finish()


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--gt', help='gt.jsonl of the running simulation (truth panels); omit on real hardware')
    ap.add_argument('--record', action='store_true', help='start recording at once (default: off; key r toggles)')
    ap.add_argument('--max-record-min', type=float, default=5.0, help='a recording stops by itself after this many minutes')
    ap.add_argument('--out', default=os.path.join(HERE, '..', 'sim', 'data', 'dashboard'), help='folder for recordings and screenshots')
    ap.add_argument('--webots', action='store_true', help='show a capture of the Webots window instead of the right camera; the windows must not overlap')
    ap.add_argument('--hz', type=float, default=12.0)
    a = ap.parse_args()
    rclpy.init()
    node = Dash(a.gt)
    threading.Thread(target=node.load_truth, daemon=True).start() if a.gt else None
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    if a.webots:
        node.use_webots = True
        threading.Thread(target=node.capture_webots, daemon=True).start()
    cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL | cv2.WINDOW_GUI_NORMAL | cv2.WINDOW_KEEPRATIO)     # no Qt toolbar or status bar
    cv2.resizeWindow(WINDOW, 1600, 900)
    writer, rec_t0, frozen, last = None, 0.0, None, None

    def stop_rec():
        nonlocal writer
        if writer:
            writer.release()
            writer = None
            print('dashboard: recording saved to', path)

    def start_rec(shape):
        nonlocal writer, rec_t0, path
        os.makedirs(a.out, exist_ok=True)
        path = os.path.join(a.out, time.strftime('%m%d_%H%M%S') + '.mp4')
        writer = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*'mp4v'), a.hz, (shape[1], shape[0]))
        rec_t0 = time.monotonic()
        print(f'dashboard: recording to {path} (stops after {a.max_record_min:g} min)')
    path = ''
    want_rec = a.record
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))   # the launcher stops it with TERM: still close the mp4
    try:
        while rclpy.ok():
            t0 = time.monotonic()
            frame = frozen if frozen is not None else node.render(t0)
            if frame is None:
                frame = waiting()
            else:
                last = frame
            show = frame.copy()
            if want_rec and writer is None and frozen is None:
                start_rec(show.shape)
            if writer:
                if time.monotonic() - rec_t0 > 60 * a.max_record_min:
                    stop_rec(); want_rec = False
                else:
                    writer.write(show)                       # the REC badge is for the screen only
                    t = int(time.monotonic() - rec_t0)
                    overlay(show, 1170, f'● REC {t // 60}:{t % 60:02d} / {a.max_record_min:g} min', ui.RED)
            if frozen is not None:
                overlay(show, 1040, 'FROZEN (p)', ui.AMBER)
            cv2.imshow(WINDOW, show)
            k = cv2.waitKey(max(1, int(1000 / a.hz - 1e3 * (time.monotonic() - t0)))) & 0xFF
            if k == ord('q') or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                break
            if k == ord('r'):
                if writer:
                    stop_rec(); want_rec = False
                else:
                    want_rec = True
            if k == ord('f'):
                full = cv2.getWindowProperty(WINDOW, cv2.WND_PROP_FULLSCREEN) == cv2.WINDOW_FULLSCREEN
                cv2.setWindowProperty(WINDOW, cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_NORMAL if full else cv2.WINDOW_FULLSCREEN)
            if k == ord('p'):
                frozen = None if frozen is not None else last
            if k == ord('s') and last is not None:
                os.makedirs(a.out, exist_ok=True)
                f = os.path.join(a.out, time.strftime('%m%d_%H%M%S') + '.png')
                cv2.imwrite(f, show)
                print('dashboard: screenshot', f)
    except KeyboardInterrupt:
        pass
    finally:
        stop_rec()
        cv2.destroyAllWindows()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
