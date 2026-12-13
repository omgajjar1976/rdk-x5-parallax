#!/usr/bin/env python3
"""On the board, while stereo_yolo.launch.py runs: record a video of the live camera with the distances drawn on it, and one log line per frame.
python3 tools/record_live.py <name> [--seconds 120]   ->   /dev/shm/live/<name>.mp4 and .jsonl (RAM: copy them off before power-off)
AIM: a fixed window in the middle of the view; its distance comes from the car's stereo matcher, for objects the detector has no class for.
Every detector box carries the node's own distance. People are blurred."""

import argparse
import json
import os
import sys
import time

os.environ.setdefault('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp')  # the camera launch's shared memory, as in real_capture.py
os.environ.setdefault('FASTRTPS_DEFAULT_PROFILES_FILE', '/opt/tros/humble/lib/hobot_shm/config/shm_fastdds.xml')
os.environ.setdefault('RMW_FASTRTPS_USE_QOS_FROM_XML', '1')
os.environ.setdefault('ROS_DISABLE_LOANED_MESSAGES', '0')

import cv2
import numpy as np
import rclpy
from ai_msgs.msg import PerceptionTargets
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src'))
import stereo_geom as G  # noqa: E402

a = argparse.ArgumentParser()
a.add_argument('name')
a.add_argument('--seconds', type=float, default=120.0)
a.add_argument('--aim', default='630,500,680,570', help='x0,y0,x1,y1 in the left image')
a = a.parse_args()
AIM = [int(v) for v in a.aim.split(',')]
OUT, FPS, SCALE = '/dev/shm/live', 10, 0.5
os.makedirs(OUT, exist_ok=True)
state = {'img': None, 'objs': [], 'fxb': None, 'perf': {}, 'results': []}


def on_info(m):
    state['fxb'] = -m.p[3] / 1000.0


def on_image(m):
    state['img'] = m


def on_detections(m):
    state['objs'] = [
        {'cls': t.type, 'box': [t.rois[0].rect.x_offset, t.rois[0].rect.y_offset, t.rois[0].rect.width, t.rois[0].rect.height],
         **{x.type: round(x.value, 3) for x in t.attributes}}
        for t in m.targets
    ]  # fmt: skip


def on_perf(m):
    state['perf'] = json.loads(m.data)
    state['results'] = [t for t in state['results'] if t > time.monotonic() - 2.0] + [time.monotonic()]


def text(img, s, org, size, colour=(255, 255, 255), thick=2):
    cv2.putText(img, s, org, cv2.FONT_HERSHEY_DUPLEX, size, (0, 0, 0), thick + 4, cv2.LINE_AA)
    cv2.putText(img, s, org, cv2.FONT_HERSHEY_DUPLEX, size, colour, thick, cv2.LINE_AA)


def draw(m):
    w, h = m.width, m.height // 2
    raw = np.frombuffer(m.data, np.uint8)
    yuv = raw.reshape(m.height * 3 // 2, w)
    left, right = np.ascontiguousarray(yuv[:h]), np.ascontiguousarray(yuv[h : 2 * h])
    started = time.monotonic()
    disp = G.box_disparity(left, right, [float(v) for v in AIM])[0]
    aim_ms = (time.monotonic() - started) * 1000
    z = state['fxb'] / disp if disp else None
    # the left picture's colour: its half of each NV12 plane
    nv12 = np.vstack([yuv[:h], yuv[m.height : m.height + h // 2]])
    img = cv2.resize(cv2.cvtColor(nv12, cv2.COLOR_YUV2BGR_NV12), None, fx=SCALE, fy=SCALE, interpolation=cv2.INTER_NEAREST)
    half = lambda v: int(v * SCALE)
    for o in state['objs']:
        x, y, bw, bh = (half(v) for v in o['box'])
        if o['cls'] == 'person':
            roi = img[max(y, 0) : y + bh, max(x, 0) : x + bw]
            if roi.size:
                img[max(y, 0) : y + bh, max(x, 0) : x + bw] = cv2.GaussianBlur(roi, (0, 0), 14)
        cv2.rectangle(img, (x, y), (x + bw, y + bh), (235, 215, 50), 2)
        d = o.get('distance_m')
        text(img, f'{o["cls"]} {d:.2f} m' if d and np.isfinite(d) else o['cls'], (x, max(y - 8, 20)), 0.6, (235, 215, 50), 1)
    cv2.rectangle(img, (half(AIM[0]), half(AIM[1])), (half(AIM[2]), half(AIM[3])), (80, 220, 90), 2)
    img[:92] = (img[:92] * 0.35).astype(np.uint8)
    text(img, 'RDK X5 + GS130W stereo camera, live', (14, 26), 0.5, thick=1)
    text(img, f'aim window: {z:.2f} m' if z else 'aim window: --', (14, 74), 1.1, (80, 220, 90))
    # the perception node's own figures (/stereo_yolo/perf, one message a frame)
    q, rate = state['perf'], len(state['results']) / 2.0
    text(img, f'{rate:.0f} results/s on the board', (410, 26), 0.42, thick=1)
    if q:
        text(img, f'YOLO11m (BPU) {q["yolo_ms"]:.0f} ms, stereo {q["stereo_ms"]:.0f} ms', (410, 52), 0.38, thick=1)
        text(img, f'frame {q["total_ms"]:.0f} ms, 1280x1088', (410, 76), 0.38, thick=1)
    return img, z, state['perf'], aim_ms


rclpy.init()
node = rclpy.create_node('record_live')
node.create_subscription(Image, '/image_combine_raw', on_image, QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE))
node.create_subscription(CameraInfo, '/image_combine_raw/right/camera_info', on_info, qos_profile_sensor_data)
node.create_subscription(PerceptionTargets, '/stereo_yolo/detections', on_detections, 10)
node.create_subscription(String, '/stereo_yolo/perf', on_perf, 30)
video, frames, start, shown = None, 0, None, None
log = open(f'{OUT}/{a.name}.jsonl', 'w')
while start is None or time.monotonic() - start < a.seconds:
    for _ in range(12):  # everything waiting, not one message a picture
        rclpy.spin_once(node, timeout_sec=0.01)
    if state['img'] is None or state['fxb'] is None:
        continue
    start = start or time.monotonic()
    t = time.monotonic() - start
    if frames > t * FPS:
        continue
    picture, z, perf, aim_ms = draw(state['img'])
    if video is None:
        video = cv2.VideoWriter(f'{OUT}/{a.name}.mp4', cv2.VideoWriter_fourcc(*'mp4v'), FPS, (picture.shape[1], picture.shape[0]))
    while frames <= t * FPS:  # a slow frame is held, so that the video runs in real time
        video.write(picture)
        frames += 1
    log.write(json.dumps({'t': round(t, 2), 'aim_m': z and round(z, 3), 'results_per_s': len(state['results']) / 2.0, 'perf': perf, 'aim_ms': round(aim_ms, 1), 'objs': state['objs']}) + '\n')
    log.flush()
video.release()
print(f'recorded {t:.0f} s, {frames} frames -> {OUT}/{a.name}.mp4')
