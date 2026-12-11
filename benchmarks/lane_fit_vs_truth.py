#!/usr/bin/env python3
"""The lane fit against the simulator's truth, on recorded camera frames: paint finder vs the segmentation network.

Frames: DUMP_FRAMES=<dir>,0,999,4 on a laptop drive (files named by sim time). Truth: the car's pose from that run's gt.jsonl and the
map's lane under it; only frames with at least 20 m of that lane ahead are scored. Town world only (straight lanes).
Usage: lane_fit_vs_truth.py <frames dir> <gt.jsonl> <name=model.ts or name=paint> ...      (a python with torch)"""

import bisect
import glob
import json
import math
import os
import sys

import cv2
import numpy as np

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, os.path.join(ROOT, 'src'))
from lane_geom import LaneTracker, centre_y  # noqa: E402

LANE_M = 5.375
MAP = json.load(open(os.path.join(ROOT, 'config', 'maps', 'town_map.json')))


def truth(pose):
    """-> (centre y at 10 m ahead, slope) of the map lane the car is in, or None near junctions."""
    c, s = math.cos(pose['yaw']), math.sin(pose['yaw'])
    for lane in MAP['lanes']:
        (ax, ay), (bx, by) = (
            (c * (p[0] - pose['x']) + s * (p[1] - pose['y']), -s * (p[0] - pose['x']) + c * (p[1] - pose['y']))
            for p in (lane['shape'][0], lane['shape'][-1])
        )
        if bx - ax <= 0 or abs(by - ay) > 0.3 * (bx - ax) or ax > 0 or bx < 20:
            continue
        y = ay + (by - ay) * (10 - ax) / (bx - ax)
        if abs(y) < LANE_M / 2:
            return y, (by - ay) / (bx - ax)
    return None


def net(path):
    import torch

    model = torch.jit.load(path, map_location='cuda').eval()
    size = [
        int(v) for v in os.path.basename(path).rsplit('_', 1)[1].split('.')[0].split('x')
    ]  # <name>_<width>x<height>.ts

    def mask(bgr):
        rgb = cv2.cvtColor(cv2.resize(bgr, tuple(size), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2RGB)
        with torch.no_grad():
            out = model(torch.from_numpy(rgb).cuda().permute(2, 0, 1)[None].float() / 255)
            lines = out[1] if isinstance(out, (tuple, list)) else out
            small = (lines[0, 1] > lines[0, 0]).byte().mul(255).cpu().numpy()
        return cv2.resize(small, (bgr.shape[1], bgr.shape[0]), interpolation=cv2.INTER_NEAREST)

    return mask


def main(frames, gt_path, specs):
    gt = [json.loads(line) for line in open(gt_path) if line.strip()]
    times = [g['t'] for g in gt]
    scored = []
    for f in sorted(glob.glob(os.path.join(frames, '*.png'))):
        t = float(os.path.basename(f)[:-4])
        y = truth(gt[min(bisect.bisect(times, t), len(gt) - 1)])
        scored.append((f, y))
    print(f'{len(scored)} frames, {sum(y is not None for _, y in scored)} with truth')
    for spec in specs:
        name, model = spec.split('=', 1)
        mask = None if model == 'paint' else net(model)
        tracker = LaneTracker(284.109, 284.109, 320.0, 176.0, 1.70, 1.72, 0.0, LANE_M)
        centre, heading, half, found, n = [], [], [], 0, 0
        for f, y in scored:
            bgr = cv2.imread(f)
            lines = mask(bgr) if mask else None
            grey = (
                cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY) if not mask else np.zeros(bgr.shape[:2], np.uint8)
            )  # network alone: no fallback
            fit = tracker.update(grey, lines)
            if y is None:
                continue
            n += 1
            if fit is not None:
                found += 1
                centre.append(abs(centre_y(fit, 10) - y[0]))
                heading.append(abs(fit[1] + 2 * fit[2] * 10 - y[1]))
                half.append(abs(fit[3] - LANE_M / 2))
        q = lambda v, p: float(np.percentile(v, p)) if v else float('nan')
        print(
            f'{name:14s} lane found {found}/{n}  centre error m: median {q(centre, 50):.3f} 95th {q(centre, 95):.3f}  heading error rad: median {q(heading, 50):.4f} 95th {q(heading, 95):.4f}  half-width error median {q(half, 50):.3f}'
        )


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2], sys.argv[3:])
