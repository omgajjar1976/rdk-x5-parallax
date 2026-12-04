import math
import os
import struct
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src'))
from dash_logic import actor_in_car, box_xywh, match_truth, nearest_row, parse_xwd, path_in_car, stats, top_down  # noqa: E402
from planner_logic import is_bonnet  # noqa: E402
from lane_geom import LaneTracker, X_MAX, X_MIN, Y_MAX  # noqa: E402

FX, CX = 500.0, 320.0
G = {'t': 1.0, 'x': 10.0, 'y': 5.0, 'yaw': math.pi / 2,          # driving along +y
     'actors': [{'id': 'WEBOTS_VEHICLE1', 'x': 10.0, 'y': 25.0, 'yaw': 0},        # 20 m ahead, in lane
                {'id': 'HIL_PED_A', 'x': 12.0, 'y': 15.0, 'yaw': 0},              # 10 m ahead, 2 m to the right
                {'id': 'SUMO_VEHICLE3', 'x': 10.0, 'y': -5.0, 'yaw': 0}]}         # behind


def test_car_frame():
    x, y = actor_in_car(G, G['actors'][1])
    assert abs(x - (10 - 1.72)) < 1e-9 and abs(y + 2) < 1e-9            # right of the car is negative y


def test_match_picks_actor_by_bearing_and_applies_bumper():
    lead = match_truth(G, (300, 200, 340, 240), 18.0, FX, CX)
    assert lead[0] == 'WEBOTS_VEHICLE1' and abs(lead[1] - (20 - 1.72 - 1.04)) < 1e-9
    ped = match_truth(G, (420, 200, 440, 260), 8.3, FX, CX)             # u = 320 + 500 * 2 / 8.28 = 441
    assert ped[0] == 'HIL_PED_A' and abs(ped[1] - (10 - 1.72)) < 1e-9
    assert match_truth(G, (300, 200, 340, 240), 5.0, FX, CX) is None   # a false 5 m reading in front of the car 20 m ahead
    assert match_truth(G, (50, 200, 90, 240), 10.0, FX, CX) is None     # nothing there; the car behind is not matched


def test_xwd_roundtrip():
    w, h = 3, 2
    pix = np.arange(w * h * 4, dtype=np.uint8).reshape(h, w, 4)
    head = struct.pack('>25I', 100, 7, 2, 24, w, h, 0, 0, 32, 0, 32, 32, w * 4, 4, 0, 0, 0, 8, 256, 0, w, h, 0, 0, 0)
    assert np.array_equal(parse_xwd(head + pix.tobytes()), pix[:, :, :3])
    assert parse_xwd(b'junk') is None


def test_rows_and_stats():
    rows = [{'t': t} for t in (0.0, 0.5, 1.0, 1.5)]
    assert nearest_row(rows, 0.9)['t'] == 1.0 and nearest_row([], 1.0) is None
    assert stats([]) is None and stats([-1.0, 1.0, 3.0])[:2] == (3, 1.0)


def test_top_view_lines_up_with_a_curve():
    """A curved line painted on the road must appear where the overlay draws that curve: far at the top, bend not mirrored."""
    fx, cx, cy = 284.1, 320.0, 176.0
    tr = LaneTracker(fx, fx, cx, cy, 1.70, 1.72, 0.04)
    curve = lambda x: 0.012 * x * x                                       # bends left
    grey = np.zeros((352, 640), np.uint8)
    xs = np.arange(X_MIN, X_MAX, 0.02)
    pts = np.c_[cx - fx * (curve(xs) - 0.04) / (xs - 1.72), cy + fx * 1.70 / (xs - 1.72)]
    cv2.polylines(grey, [pts.astype(np.int32)], False, 255, 3)
    top = top_down(tr, grey)
    rows, cols = top.shape
    for x in (8.0, 12.0, 18.0):
        row = int(round((X_MAX - x) / (X_MAX - X_MIN) * (rows - 1)))      # far at the top
        lit = np.nonzero(top[row] > 80)[0]
        assert len(lit), x
        seen = Y_MAX - lit.mean() / (cols - 1) * 2 * Y_MAX
        assert abs(seen - curve(x)) < 0.25, (x, seen, curve(x))


def test_true_path_is_measured_from_the_rear_axle():
    path = np.c_[np.zeros(200), np.arange(200) * 0.1]                     # straight along +y
    p = path_in_car(path, {'x': 0.0, 'y': 3.0, 'yaw': math.pi / 2})
    assert abs(p[0, 0]) < 1e-9 and abs(p[50, 0] - 5.0) < 1e-9 and abs(p[50, 1]) < 1e-9


def test_bonnet_check_gets_planner_boxes():
    assert is_bonnet(box_xywh((92, 287, 570, 352)))                      # the own bonnet, as corners
    assert not is_bonnet(box_xywh((400, 290, 460, 340)))                 # a small thing low in the image is not it


if __name__ == '__main__':
    for name, fn in list(globals().items()):
        if name.startswith('test_'):
            fn()
    print('test_dash_logic: ok')
