"""Distance of a hand-drawn box in saved camera frames, with the car's own stereo matcher (src/stereo_geom.box_disparity).
python3 benchmarks/measure_box.py <folder> x0 y0 x1 y1   (box in the left image, full-size pixels)"""
import json, pathlib, sys
import cv2, numpy as np
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent / 'src'))
import stereo_geom as G

d = pathlib.Path(sys.argv[1])
box = [float(v) for v in sys.argv[2:6]]
p = json.loads((d / 'camera_info.json').read_text())
W, H, fxb = p['width'], p['height'], -p['p'][3] / 1000
zs = []
for f in sorted(d.glob('0*.nv12')):
    grey = np.fromfile(f, np.uint8)[: W * H * 2].reshape(H * 2, W)  # the luma of left stacked on right
    disp, iqr, n = G.box_disparity(np.ascontiguousarray(grey[:H]), np.ascontiguousarray(grey[H:]), box)
    if disp:
        zs.append(fxb / disp)
        print(f'{f.name}: disparity {disp:.2f} px (iqr {iqr:.2f}, {n} patches) -> {fxb / disp * 100:.1f} cm')
print(f'median {np.median(zs) * 100:.1f} cm, spread {(max(zs) - min(zs)) * 100:.1f} cm, {len(zs)} frames' if zs else 'no distance')
