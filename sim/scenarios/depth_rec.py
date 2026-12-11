"""Target T1: the car's stereo distance for every box against the simulator's depth in the same pixels. Used by drive_test.sh's recorder with
DEPTH_CHECK=<file>: one line per box, {"cls", "z" (car), "true" (simulator), "t"}. The truth of a box is the 30th percentile of the simulator's
depth in its central half: the near surface of the object, not the background seen around it."""

import collections
import json

import numpy as np
from ai_msgs.msg import PerceptionTargets
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


def attach(node, path):
    depths = collections.OrderedDict()
    out = open(path, 'w')

    def on_depth(m):
        depths[(m.header.stamp.sec, m.header.stamp.nanosec)] = np.frombuffer(m.data, np.float32).reshape(
            m.height, m.width
        )
        while len(depths) > 30:
            depths.popitem(last=False)

    def on_boxes(m):
        truth = depths.get((m.header.stamp.sec, m.header.stamp.nanosec))
        if truth is None:
            return
        for target in m.targets:
            values = {a.type: a.value for a in target.attributes}
            z = values.get('distance_m', float('nan'))
            if not np.isfinite(z) or target.type == 'traffic light':
                continue
            r = target.rois[0].rect
            x0, y0 = r.x_offset + r.width // 4, r.y_offset + r.height // 4
            core = truth[y0 : y0 + max(r.height // 2, 1), x0 : x0 + max(r.width // 2, 1)]
            core = core[np.isfinite(core) & (core > 0)]
            if core.size < 4 or r.y_offset + r.height > truth.shape[0] - 8 and r.width > 0.6 * truth.shape[1]:
                continue  # nothing to compare with, or the car's own bonnet
            out.write(
                json.dumps(
                    {
                        'cls': target.type,
                        'z': round(float(z), 3),
                        'true': round(float(np.percentile(core, 30)), 3),
                        't': m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                    }
                )
                + '\n'
            )
            out.flush()

    node.create_subscription(Image, '/hil/ground_truth/depth', on_depth, qos_profile_sensor_data)
    node.create_subscription(PerceptionTargets, '/stereo_yolo/detections', on_boxes, 10)
