#!/usr/bin/env python3
"""On the RDK X5: the parts of one detection step (letterbox, BPU run, decode, NMS + rescale) on 640x352 frames.
python3 benchmarks/split_detect_step.py"""

import glob, os, sys, time
import cv2, numpy as np, rclpy

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src'))
sys.dont_write_bytecode = True
import stereo_yolo_node as sy
from stereo_geom import decode_yolov8_level, letterbox_nv12, nms

rclpy.init()
node = sy.StereoYolo()
if sy.PYDEV not in sys.path:
    sys.path.insert(0, sy.PYDEV)
import utils.postprocess_utils as post

frames = [
    cv2.imread(f, cv2.IMREAD_GRAYSCALE)[:352].copy()
    for f in sorted(glob.glob(os.path.join(HERE, 'data', 'sim_pair_*.png')))
]
uv = np.full((176, 320, 2), 128, np.uint8)
T = {k: [] for k in ('letterbox (CPU)', 'BPU run (model + runtime copy)', 'decode (CPU)', 'NMS + rescale (CPU)')}
for rep in range(16):
    for y in frames:
        a = time.perf_counter()
        x = letterbox_nv12(y, uv, (node.in_h, node.in_w))
        b = time.perf_counter()
        out = node.m.run({node.mn: {node.inp: x}})[node.mn]
        c = time.perf_counter()
        B, S, I = [], [], []
        for cn, bn, stride in node.heads:
            bb, ids, s = decode_yolov8_level(out[cn], out[bn], node.scales[bn], stride, node.score)
            B.append(bb)
            S.append(s)
            I.append(ids)
        d = time.perf_counter()
        B, S, I = np.concatenate(B), np.concatenate(S), np.concatenate(I)
        keep = nms(B, S, I, node.nms)
        post.scale_coords_back(B[keep], 640, 352, node.in_w, node.in_h, 1)
        e = time.perf_counter()
        if rep:
            for k, v in zip(T, (b - a, c - b, d - c, e - d)):
                T[k].append(1e3 * v)
print(f'{len(frames)} frames x 15, idle board')
for k, v in T.items():
    print(f'  {k:32s} median {np.median(v):6.2f} ms  p95 {np.percentile(v, 95):6.2f}')
print(f'  {"sum of medians":32s} {sum(np.median(v) for v in T.values()):13.2f} ms')
