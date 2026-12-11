"""Calibration tensors for hb_mapper: float32 RGB CHW 0..255, as the compiler's own mapper writes them. Frames are resized to the model's 320x176. Usage: python make_cal.py <png dir> <out dir>"""

import glob, os, sys
import cv2, numpy as np

os.makedirs(sys.argv[2], exist_ok=True)
files = sorted(glob.glob(sys.argv[1] + '/*.png'))
for f in files:
    rgb = cv2.cvtColor(cv2.resize(cv2.imread(f), (320, 176), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2RGB)
    rgb.transpose(2, 0, 1)[None].astype(np.float32).tofile(
        os.path.join(sys.argv[2], os.path.basename(f)[:-4] + '.rgbchw')
    )
print(len(files), 'calibration frames')
