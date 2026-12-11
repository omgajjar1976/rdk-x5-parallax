#!/usr/bin/env python
"""Does the compiled (int8) model still mark the lines the float model marks? Run it before any build goes to the board: the compiler's own
cosine similarity (0.998) was high for a build that marked broken lines, because most pixels are background.
Usage (the X5 compiler's python): check_quantized.py <quantized_model.onnx> <traced float model.ts> <png folder>"""

import glob
import sys

import cv2
import numpy as np
import torch
from horizon_tc_ui import HB_ONNXRuntime


def inputs(path):
    """-> (what the quantised model takes: NV12 as YUV444 - 128, what the float model takes: RGB 0..1), shrunk as the car does."""
    bgr = cv2.imread(path)
    h, w = bgr.shape[:2]
    i420 = cv2.cvtColor(bgr, cv2.COLOR_BGR2YUV_I420).reshape(-1)
    y = cv2.resize(i420[: w * h].reshape(h, w), (320, 176), interpolation=cv2.INTER_AREA)
    u, v = (
        cv2.resize(i420[a:b].reshape(h // 2, w // 2), (160, 88), interpolation=cv2.INTER_AREA)
        for a, b in ((w * h, w * h * 5 // 4), (w * h * 5 // 4, w * h * 3 // 2))
    )
    yuv = np.stack([y, u.repeat(2, 0).repeat(2, 1), v.repeat(2, 0).repeat(2, 1)], -1)[None]
    rgb = cv2.cvtColor(np.vstack([y, np.stack([u, v], -1).reshape(88, 320)]), cv2.COLOR_YUV2RGB_NV12)
    return (yuv.astype(np.int16) - 128).astype(np.int8), torch.from_numpy(rgb).permute(2, 0, 1)[None].float() / 255


def main(quantized, float_model, folder):
    session = HB_ONNXRuntime(model_file=quantized)
    names, inp = [o.name for o in session.get_outputs()], session.get_inputs()[0].name
    model = torch.jit.load(float_model, map_location='cpu').eval()
    iou, found, extra = [], [], []
    for path in sorted(glob.glob(folder + '/*.png')):
        q_in, f_in = inputs(path)
        q = dict(zip(names, session.run(names, {inp: q_in})))['lines'][0]
        with torch.no_grad():
            out = model(f_in)
            f = (out[1] if isinstance(out, (tuple, list)) else out)[0].numpy()
        a, b = f[1] > f[0], q[1] > q[0]
        assert a.shape == b.shape, (a.shape, b.shape)
        if a.any():
            iou.append((a & b).sum() / (a | b).sum())
            found.append((a & b).sum() / a.sum())
            extra.append((b & ~a).sum() / max(b.sum(), 1))
    print(
        f'{len(iou)} frames: line IoU with the float model median {np.median(iou):.3f} worst {min(iou):.3f}; float line pixels kept {np.median(found):.3f}; quantised pixels that are not lines {np.median(extra):.3f}'
    )


if __name__ == '__main__':
    main(*sys.argv[1:])
