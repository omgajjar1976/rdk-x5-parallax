#!/usr/bin/env python3
"""On the board, while stereo_yolo.launch.py runs: save real camera frames with the detections made from them.
python3 tools/real_capture.py <label> [--n 5] [--every 1.0]
Frames in which a person is detected are named *_PERSON_private.nv12: never publish those.
-> /dev/shm/real/<label>/  (RAM, not the SD card): NN.nv12 (left on top of right), camera_info.json, detections.jsonl
For a tape test the label is the true distance, e.g. 1.2m. Copy to the laptop before the board is switched off."""

import argparse
import json
import os
import time

# the shared-memory settings the camera launch uses (hobot_shm); without them no frames arrive and nothing says why
os.environ.setdefault('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp')
os.environ.setdefault('FASTRTPS_DEFAULT_PROFILES_FILE', '/opt/tros/humble/lib/hobot_shm/config/shm_fastdds.xml')
os.environ.setdefault('RMW_FASTRTPS_USE_QOS_FROM_XML', '1')
os.environ.setdefault('ROS_DISABLE_LOANED_MESSAGES', '0')

import rclpy
from ai_msgs.msg import PerceptionTargets
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

a = argparse.ArgumentParser()
a.add_argument('label')
a.add_argument('--n', type=int, default=5)
a.add_argument('--every', type=float, default=1.0)
a = a.parse_args()
out = os.path.join('/dev/shm/real', a.label)
os.makedirs(out, exist_ok=True)
images, saved, last, info = {}, 0, 0.0, False


def key(h):
    return h.stamp.sec, h.stamp.nanosec


def on_image(m):
    images[key(m.header)] = m
    while len(images) > 30:  # about a second of frames, waiting for their detections
        images.pop(next(iter(images)))


def on_info(m):
    global info
    if not info:
        info = True
        json.dump(
            {'width': m.width, 'height': m.height, 'p': list(m.p)}, open(os.path.join(out, 'camera_info.json'), 'w')
        )


def on_detections(m):
    global saved, last
    img = images.get(key(m.header))
    if img is None or saved >= a.n or time.monotonic() - last < a.every:
        return
    last = time.monotonic()
    objs = [
        {
            'cls': t.type,
            'box': [t.rois[0].rect.x_offset, t.rois[0].rect.y_offset, t.rois[0].rect.width, t.rois[0].rect.height],
            'score': round(t.rois[0].confidence, 3),
            **{x.type: round(x.value, 3) for x in t.attributes},
        }
        for t in m.targets
    ]
    # privacy: nothing showing a person goes into anything public. Such frames are named so; the detector can miss
    # people, so every picture is still looked at before it is published
    private = '_PERSON_private' if any(o['cls'] == 'person' for o in objs) else ''
    open(os.path.join(out, f'{saved:02d}{private}.nv12'), 'wb').write(bytes(img.data))
    with open(os.path.join(out, 'detections.jsonl'), 'a') as f:
        f.write(json.dumps({'i': saved, 'width': img.width, 'height': img.height, 'objs': objs}) + '\n')
    print(
        f'{saved}: '
        + (', '.join(f'{o["cls"]} {o.get("distance_m", float("nan")):.2f} m' for o in objs) or 'nothing detected'),
        flush=True,
    )
    saved += 1


rclpy.init()
node = rclpy.create_node('real_capture')
# RELIABLE like the perception node: best-effort drops whole 4 MB frames
node.create_subscription(
    Image,
    '/image_combine_raw',
    on_image,
    QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE),
)
node.create_subscription(CameraInfo, '/image_combine_raw/right/camera_info', on_info, qos_profile_sensor_data)
node.create_subscription(PerceptionTargets, '/stereo_yolo/detections', on_detections, 10)
end = time.monotonic() + a.n * a.every + 20
while saved < a.n and time.monotonic() < end:
    rclpy.spin_once(node, timeout_sec=0.2)
print(f'saved {saved} of {a.n} frames to {out}')
raise SystemExit(0 if saved == a.n else 1)
