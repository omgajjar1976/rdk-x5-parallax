#!/usr/bin/env python3
"""The board's lane on saved camera frames, against the laptop's: does the model on the BPU mark the lines the float model marks?

On the board (a perception node already running with lane_cam_height_m 1.70 and a lane model):
    board_lane_replay.py board <png folder> <out.npz>
On the laptop (a python with torch):
    board_lane_replay.py compare <png folder> <board.npz> <model_320x176.ts>
Frames are 640x352 left images, published once each, in name order, as a stacked NV12 pair."""

import glob
import json
import os
import sys
import time

import cv2
import numpy as np

FX, CX, CY, BASELINE_MM = 284.109, 320.0, 176.0, 60.0


def frames(folder):
    return sorted(glob.glob(os.path.join(folder, '*.png')))


def nv12(path):
    bgr = cv2.imread(path)
    h, w = bgr.shape[:2]
    i420 = cv2.cvtColor(bgr, cv2.COLOR_BGR2YUV_I420).reshape(-1)
    y, u, v = i420[: w * h], i420[w * h : w * h * 5 // 4], i420[w * h * 5 // 4 :]
    return y.reshape(h, w), np.stack([u, v], -1).reshape(h // 2, w // 2, 2)


def board(folder, out):
    import rclpy
    from sensor_msgs.msg import CameraInfo, Image
    from std_msgs.msg import String

    rclpy.init()
    node = rclpy.create_node('board_lane_replay')
    got = {}
    node.create_subscription(String, '/stereo_yolo/lane', lambda m: got.__setitem__('lane', json.loads(m.data)), 10)
    node.create_subscription(Image, '/stereo_yolo/lane_mask', lambda m: got.__setitem__('mask', m), 10)
    node.create_subscription(String, '/stereo_yolo/perf', lambda m: got.__setitem__('perf', json.loads(m.data)), 10)
    info_pub = node.create_publisher(CameraInfo, '/image_combine_raw/right/camera_info', 1)
    image_pub = node.create_publisher(Image, '/image_combine_raw', 1)
    info = CameraInfo()
    info.p = [FX, 0.0, CX, -FX * BASELINE_MM, 0.0, FX, CY, 0.0, 0.0, 0.0, 1.0, 0.0]
    deadline = time.time() + 30
    while image_pub.get_subscription_count() == 0 and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    for _ in range(10):
        info_pub.publish(info)
        rclpy.spin_once(node, timeout_sec=0.1)
    fits, masks, lane_ms, total_ms, sources = [], [], [], [], []
    for k, path in enumerate(frames(folder)):
        y, uv = nv12(path)
        msg = Image(height=2 * y.shape[0], width=y.shape[1], encoding='nv12', step=y.shape[1])
        msg.header.stamp.sec = 100 + k
        pair_uv = uv.reshape(uv.shape[0], -1)
        msg.data = np.concatenate([y.reshape(-1), y.reshape(-1), pair_uv.reshape(-1), pair_uv.reshape(-1)]).tobytes()
        got.clear()
        image_pub.publish(msg)
        deadline = time.time() + 5
        while not ({'lane', 'mask', 'perf'} <= got.keys()) and time.time() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        if not ({'lane', 'mask'} <= got.keys()):
            print('no answer for', path, sorted(got))
            continue
        lane, mask = got['lane'], got['mask']
        fits.append(lane['fit'] or [np.nan] * 4)
        masks.append(np.frombuffer(bytes(mask.data), np.uint8).reshape(mask.height, mask.width))
        lane_ms.append(lane['ms'])
        sources.append(lane.get('source', '?'))
        total_ms.append(got.get('perf', {}).get('total_ms', np.nan))
    np.savez_compressed(
        out,
        fits=np.array(fits),
        masks=np.array(masks),
        lane_ms=np.array(lane_ms),
        total_ms=np.array(total_ms),
        sources=np.array(sources),
    )
    print(
        f'{len(fits)} frames; lane from network {sources.count("network")}; lane step median {np.median(lane_ms):.1f} ms; whole frame median {np.nanmedian(total_ms):.1f} ms'
    )


def compare(folder, board_npz, model_path):
    import torch

    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src'))
    from lane_geom import LaneTracker, centre_y
    from stereo_geom import lines_mask, nv12_resized

    data = np.load(board_npz)
    model = torch.jit.load(model_path, map_location='cpu').eval()
    tracker = LaneTracker(FX, FX, CX, CY, 1.70, 1.72, 0.04, 5.375)
    iou, centre, both = [], [], 0
    for k, path in enumerate(frames(folder)[: len(data['fits'])]):
        y, uv = nv12(path)
        rgb = cv2.cvtColor(nv12_resized(y, uv, 176, 320), cv2.COLOR_YUV2RGB_NV12)
        with torch.no_grad():
            out = model(torch.from_numpy(rgb).permute(2, 0, 1)[None].float() / 255)
            lines = (out[1] if isinstance(out, (tuple, list)) else out)[0].numpy()
        mask = lines_mask(lines, y.shape)
        ours, theirs = mask[::2, ::2] > 0, data['masks'][k] > 0
        if (ours | theirs).any():
            iou.append((ours & theirs).sum() / (ours | theirs).sum())
        fit = tracker.update(y, mask)
        if fit is not None and np.isfinite(data['fits'][k][0]):
            both += 1
            centre.append(abs(centre_y(fit, 10) - centre_y(data['fits'][k], 10)))
    print(
        f'{len(data["fits"])} frames: line-pixel overlap (IoU) median {np.median(iou):.3f} worst {min(iou):.3f}; '
        f'both find a lane on {both}; centre at 10 m differs median {np.median(centre):.3f} m, worst {max(centre):.3f} m'
    )


if __name__ == '__main__':
    (board if sys.argv[1] == 'board' else compare)(*sys.argv[2:])
