"""On the board: python3 probe.py <nv12 dir> <model> <out.json>: every traffic light the detector offers (score >= 0.03)
in the whole picture, and in a second look at 2x over the upper part (three overlapping 320x192 tiles)."""

import glob, json, os, sys, time
import cv2
import numpy as np

sys.path.insert(0, os.path.expanduser('~/parallax/src'))
import rclpy
import stereo_yolo_node as syn
from junction_vision import lamp_colour, lamp_crop

frames, model, out = sys.argv[1:4]
rclpy.init(args=['--ros-args', '-p', f'model:={model}', '-p', 'score_thres:=0.03', '-p', 'light_score_thres:=0.03'])
node = syn.StereoYolo()
TILES = [(0, 40), (160, 40), (320, 40)]  # top-left corners of the 320x192 tiles
result, times = {}, {'full': [], 'tiles': []}


def lights(boxes, ids, scores, bgr, ox=0, oy=0, scale=1.0):
    found = []
    for b, i, s in zip(boxes, ids, scores):
        if int(i) == 9:
            box = [int(b[0] / scale + ox), int(b[1] / scale + oy), int(b[2] / scale + ox), int(b[3] / scale + oy)]
            found.append([round(float(s), 3), box, int(lamp_colour(lamp_crop(bgr, box)))])
    return found


for path in sorted(glob.glob(frames + '/*.nv12')):
    data = np.fromfile(path, np.uint8)
    y, uv = data[: 640 * 352].reshape(352, 640), data[640 * 704 :].reshape(352, 320, 2)[:176]
    bgr = cv2.cvtColor(
        np.concatenate([data[: 640 * 352], data[640 * 704 : 640 * 704 + 640 * 176]]).reshape(528, 640),
        cv2.COLOR_YUV2BGR_NV12,
    )
    t = time.perf_counter()
    full = lights(*node.detect(y, uv), bgr)
    times['full'].append(time.perf_counter() - t)
    t = time.perf_counter()
    zoom = []
    for ox, oy in TILES:
        big_y = cv2.resize(y[oy : oy + 192, ox : ox + 320], (640, 384), interpolation=cv2.INTER_LINEAR)
        big_uv = cv2.resize(
            uv[oy // 2 : oy // 2 + 96, ox // 2 : ox // 2 + 160], (320, 192), interpolation=cv2.INTER_LINEAR
        )
        zoom += lights(*node.detect(big_y, big_uv), bgr, ox, oy, 2.0)
    times['tiles'].append(time.perf_counter() - t)
    result[os.path.basename(path)[:-5]] = {'full': full, 'zoom': zoom}
json.dump(result, open(out, 'w'))
print(
    len(result),
    'frames | ms per frame, median: full',
    round(1000 * float(np.median(times['full'])), 1),
    '| three tiles',
    round(1000 * float(np.median(times['tiles'])), 1),
)
