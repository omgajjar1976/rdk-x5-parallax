#!/usr/bin/env python3
"""Both BPU models at work at once on the board: a camera stream at 30 frames/s into the perception node, and what comes out of each.
Run on the board with a perception node already running (lane model + YOLO):  board_two_models.py <png folder> [seconds]"""

import json
import sys
import time

import numpy as np
import rclpy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from ai_msgs.msg import PerceptionTargets
from board_lane_replay import BASELINE_MM, CX, CY, FX, frames, nv12


def main(folder, seconds=30.0):
    rclpy.init()
    node = rclpy.create_node('board_two_models')
    lane, boxes, perf = [], [], []
    node.create_subscription(String, '/stereo_yolo/lane', lambda m: lane.append((time.time(), json.loads(m.data))), 50)
    node.create_subscription(PerceptionTargets, '/stereo_yolo/detections', lambda m: boxes.append(time.time()), 50)
    node.create_subscription(String, '/stereo_yolo/perf', lambda m: perf.append(json.loads(m.data)), 50)
    info_pub = node.create_publisher(CameraInfo, '/image_combine_raw/right/camera_info', 1)
    image_pub = node.create_publisher(Image, '/image_combine_raw', 1)
    info = CameraInfo()
    info.p = [FX, 0.0, CX, -FX * BASELINE_MM, 0.0, FX, CY, 0.0, 0.0, 0.0, 1.0, 0.0]
    messages = []
    for path in frames(folder)[:20]:
        y, uv = nv12(path)
        msg = Image(height=2 * y.shape[0], width=y.shape[1], encoding='nv12', step=y.shape[1])
        pair = uv.reshape(uv.shape[0], -1)
        msg.data = np.concatenate([y.reshape(-1), y.reshape(-1), pair.reshape(-1), pair.reshape(-1)]).tobytes()
        messages.append(msg)
    while image_pub.get_subscription_count() == 0:
        rclpy.spin_once(node, timeout_sec=0.1)
    for _ in range(10):
        info_pub.publish(info)
        rclpy.spin_once(node, timeout_sec=0.1)
    start, sent, due = time.time(), 0, time.time()
    while time.time() - start < float(seconds):
        if time.time() >= due:
            msg = messages[sent % len(messages)]
            msg.header.stamp = node.get_clock().now().to_msg()
            image_pub.publish(msg)
            sent, due = sent + 1, due + 1.0 / 30.0
        rclpy.spin_once(node, timeout_sec=0.002)
    span = time.time() - start
    network = [d for _, d in lane if d.get('source') == 'network']
    print(f'{span:.1f} s, {sent} frames sent ({sent / span:.1f}/s)')
    print(
        f'lane results {len(lane)} ({len(lane) / span:.1f}/s), from the network {len(network)}; lane step median {np.median([d["ms"] for _, d in lane]):.1f} ms'
    )
    print(
        f'YOLO results {len(boxes)} ({len(boxes) / span:.1f}/s); YOLO median {np.median([p["yolo_ms"] for p in perf]):.1f} ms, whole frame {np.median([p["total_ms"] for p in perf]):.1f} ms'
    )


if __name__ == '__main__':
    main(*sys.argv[1:])
