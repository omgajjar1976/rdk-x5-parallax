"""The C++ dashboard's helpers give the same results as the Python reference (dash_reference.py), on generated cases.
Needs tools/dashboard_cpp built (tools/dashboard.sh --build-only); without it the test says so and passes."""

import json
import math
import os
import subprocess
import sys
import tempfile

import numpy as np

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, os.path.join(ROOT, 'src'))
sys.path.insert(0, os.path.join(ROOT, 'sim', 'scenarios'))
EXE = os.path.join(ROOT, 'tools', 'dashboard_cpp', 'build', 'dash_parity')
NET = os.path.join(ROOT, 'sim', 'worlds', 'rdk_city_net', 'sumo.net.xml')


def test_cpp_matches_python():
    if not os.path.exists(EXE):
        print('test_dash_cpp: not built, skipped')
        return
    import cv2
    from dash_reference import box_xywh, match_truth, path_in_car, top_down
    from lane_geom import LaneTracker
    from lane_score import route_path
    from planner_logic import is_bonnet

    rng = np.random.default_rng(1)
    P = route_path()
    match, boxes = [], []
    for _ in range(3000):
        g = {
            't': 0,
            'x': rng.uniform(-50, 50),
            'y': rng.uniform(-50, 50),
            'yaw': rng.uniform(-3.14, 3.14),
            'actors': [],
        }
        for k in range(int(rng.integers(0, 6))):
            r, a = rng.uniform(-10, 50), g['yaw'] + rng.uniform(-0.6, 0.6)
            g['actors'].append(
                {
                    'id': ('HIL_PED_%d' if k % 3 == 0 else 'SUMO_VEHICLE%d') % k,
                    'x': g['x'] + r * math.cos(a),
                    'y': g['y'] + r * math.sin(a),
                }
            )
        x0, y0 = rng.uniform(0, 600), rng.uniform(0, 340)
        box = [x0, y0, x0 + rng.uniform(2, 200), y0 + rng.uniform(2, 120)]
        match.append(
            {'g': g, 'box': box, 'z': None if rng.random() < 0.1 else rng.uniform(2, 45), 'fx': 284.1, 'cx': 320.0}
        )
    for _ in range(3000):
        x0, y0 = rng.uniform(0, 400), rng.uniform(200, 340)
        boxes.append([x0, y0, x0 + rng.uniform(20, 560), y0 + rng.uniform(5, 100)])
    series = [list(rng.uniform(0, 2000 if i % 5 == 0 else 60, int(rng.integers(1, 80)))) for i in range(200)]
    axis = [{'seen': s if i % 7 else [], 'floor': float(rng.choice([10, 20, 40, 150]))} for i, s in enumerate(series)]
    poses = []
    for i in rng.integers(0, len(P) - 400, 40):
        d = P[i + 3] - P[i]
        poses.append({'t': 0, 'x': float(P[i][0]), 'y': float(P[i][1]), 'yaw': float(math.atan2(d[1], d[0]))})
    grey = rng.integers(0, 255, (352, 640), dtype=np.uint8)
    grey = cv2.GaussianBlur(grey, (5, 5), 1.5)
    for x in range(80, 600, 90):
        cv2.line(grey, (320, 180), (x, 351), 255, 4)
    with tempfile.TemporaryDirectory() as tmp:
        gp, op = os.path.join(tmp, 'grey'), os.path.join(tmp, 'top')
        grey.tofile(gp)
        cases = {
            'match': match,
            'bonnet': boxes,
            'stats': series,
            'axis': axis,
            'path': poses,
            'top': {'grey': gp, 'out': op, 'w': 640, 'h': 352, 'fx': 284.1, 'cx': 320.0, 'cy': 176.0},
        }
        cp = os.path.join(tmp, 'cases.json')
        with open(cp, 'w') as f:
            json.dump(cases, f)
        out = json.loads(subprocess.run([EXE, cp, NET], check=True, capture_output=True, text=True).stdout)
        raw = np.fromfile(op, np.uint8)
    found = 0
    for c, got in zip(match, out['match']):
        want = match_truth(c['g'], c['box'], float('nan') if c['z'] is None else c['z'], c['fx'], c['cx'])
        assert (want is None) == (got is None), (c, want, got)
        if want:
            found += 1
            assert want[0] == got[0] and abs(want[1] - got[1]) < 1e-9, (c, want, got)
    assert found > 200, found
    assert out['bonnet'] == [bool(is_bonnet(box_xywh(b))) for b in boxes] and 100 < sum(out['bonnet']) < 2900
    for s, got in zip(series, out['stats']):
        assert np.allclose(got, np.percentile(s, [50, 95, 98]), atol=1e-9)
    for a, (top, step) in zip(axis, out['axis']):  # the rule the dashboard's chart axis follows
        t = max(a['floor'], float(np.percentile(a['seen'], 98)) if a['seen'] else 0) * 1.15
        want = next(s for s in (1, 2, 5, 10, 25, 50, 100, 250, 500, 1000, 5000) if t / s <= 4)
        assert step == want and top == want * math.ceil(t / want)
    assert out['route_n'] == len(P) and np.allclose(out['route'], P[::97], atol=1e-6)
    for g, got in zip(poses, out['path']):
        want = path_in_car(P, g)
        assert got['n'] == len(want) and np.allclose(got['pts'], want[::40], atol=1e-6)
    tr = LaneTracker(284.1, 284.1, 320.0, 176.0, 1.70, 1.72, 0.04)
    top = top_down(tr, grey)
    ridge = cv2.morphologyEx(np.ascontiguousarray(top), cv2.MORPH_TOPHAT, tr.kernel)
    assert out['top_shape'] == list(top.shape)
    cpp_top, cpp_ridge = raw[: top.size].reshape(top.shape), raw[top.size :].reshape(top.shape)
    diff = np.abs(cpp_top.astype(int) - top.astype(int))
    marks = np.mean((cpp_ridge > 40) != (ridge > 40))
    assert diff.max() <= 4 and diff.mean() < 0.5 and marks < 0.002, (
        diff.max(),
        diff.mean(),
        marks,
    )  # OpenCV 4.6 vs 4.12
    print(
        f'test_dash_cpp: {len(match)} truth matches ({found} found), bonnet, percentiles, axes, route, paths and top view agree '
        f'(top view largest difference {diff.max()} grey levels)'
    )


if __name__ == '__main__':
    test_cpp_matches_python()
