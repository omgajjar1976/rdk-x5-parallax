"""Score a depth stream against Webots ground truth and name the likely cause of any error.

  python3 scenarios/check_depth.py --topic /StereoNetNode/stereonet_depth   # whatever the RDK stack publishes
  python3 scenarios/check_depth.py --sgbm                                    # laptop OpenCV SGBM as the candidate
  python3 scenarios/check_depth.py --offline data/stereo_X snet_out          # saved StereoNet results
  python3 scenarios/check_depth.py --selftest                                # GT with injected faults: checks the checker

Candidate: sensor_msgs/Image, 32FC1 metres or 16UC1 millimetres, depth of the LEFT camera, header.stamp copied
from the input image. GT: /hil/ground_truth/depth (planar Z, same pixels as /hil/stereo/left/image_raw).
--drive N publishes /hil/cmd_drive at N m/s so the scene changes (the bridge brakes without commands).
Writes report.txt + sample.png to --out."""

import argparse, glob, math, os, time
import numpy as np, cv2, rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from ackermann_msgs.msg import AckermannDriveStamped

ap = argparse.ArgumentParser()
ap.add_argument('--topic', help='candidate depth topic (Image 32FC1 m / 16UC1 mm)')
ap.add_argument(
    '--offline',
    nargs=2,
    metavar=('GT_DIR', 'PRED_DIR'),
    help='score saved depth files (gtNNNNNN.npy vs NNNNNN_depth.png)',
)
ap.add_argument('--sgbm', action='store_true', help='compute the candidate on the laptop with OpenCV SGBM')
ap.add_argument('--selftest', action='store_true', help='inject known faults into GT and check each is diagnosed')
ap.add_argument('--frames', type=int, default=30)
ap.add_argument('--timeout', type=float, default=90)
ap.add_argument('--drive', type=float, default=0.0)
ap.add_argument('--zmin', type=float, default=0.5)
ap.add_argument('--zmax', type=float, default=20.0)
ap.add_argument('--out', default=os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'data', 'depth_check'))
a = ap.parse_args()
assert a.topic or a.sgbm or a.selftest or a.offline, 'give --topic, --sgbm, --selftest or --offline'

lines = []


def say(s=''):
    print(s)
    lines.append(s)


def score(Z, E, fx, B):
    """Z: GT (frames,H,W) metres; E: candidate on the same grid (NaN/inf/<=0 = no depth). Returns (ok, problems)."""
    bad = []

    def warn(s):
        bad.append(s)
        say('  !! ' + s)

    fxc = fx * Z.shape[2] / 640  # fx at the candidate's width
    ok_gt = np.isfinite(Z) & (Z >= a.zmin) & (Z <= a.zmax)
    ok = ok_gt & np.isfinite(E) & (E > 0)
    cov = ok.sum() / max(ok_gt.sum(), 1)
    say(
        f'GT pixels in {a.zmin}-{a.zmax} m: {ok_gt.mean() * 100:.1f}% of image; candidate valid on {cov * 100:.1f}% of them'
    )
    if cov < 0.6:
        warn(
            f'low coverage {cov * 100:.0f}% (swapped left/right, failed rectification, or confidence filter too strict)'
        )
    if ok.sum() < 1000:
        warn('too few valid pixels to score')
        return ok, bad
    z, e = Z[ok], E[ok]
    ratio = np.median(e / z)
    say(f'median candidate/GT ratio {ratio:.4f}')
    if 500 < ratio < 2000 or 5e-4 < ratio < 2e-3:
        warn(f'ratio ~{ratio:.4g}: unit error (mm vs m)')
        return ok, bad

    # disparity space: d_est = k * d_gt + c. k != 1 -> fx*baseline wrong; c != 0 -> disparity offset (cx or rectification)
    dg, de = fxc * B / z, fxc * B / e
    keep = np.abs(de / dg - np.median(de / dg)) < 0.2 * np.median(de / dg) + 2 / dg  # drop gross mismatches only
    k, c = np.polyfit(dg[keep], de[keep], 1) if keep.sum() > 100 else (math.nan, math.nan)
    say(f'disparity fit d_est = {k:.4f} * d_gt {c:+.3f} px  (ideal 1.0000, +0.000)')
    if abs(k - 1) > 0.03:
        warn(
            f'disparity scale {k:.3f}: fx*baseline used by the stack is off by {(1 / k - 1) * 100:+.1f}% (calib baseline {B:.3f} m, fx {fx:.1f} at 640 px)'
        )
    if abs(c) > 0.5:
        warn(f'disparity offset {c:+.2f} px: cx differs between left/right, or wrong rectification/crop')

    absrel = np.abs(e - z) / z
    say(
        f'AbsRel median {np.median(absrel) * 100:.2f}%  mean {absrel.mean() * 100:.2f}%  delta<1.05 {np.mean(absrel < 0.05) * 100:.1f}%  delta<1.25 {np.mean(absrel < 0.25) * 100:.1f}%'
    )
    say('range bin      pixels   median AbsRel   p90 AbsRel   stereo limit (0.25 px)')
    for lo, hi in [(0.5, 2), (2, 5), (5, 10), (10, 20)]:
        m = (z >= lo) & (z < hi)
        if m.sum() < 100:
            continue
        lim = ((lo + hi) / 2) / (fxc * B) * 0.25 * 100
        say(
            f'{lo:>4}-{hi:<4} m {m.sum():>10}   {np.median(absrel[m]) * 100:8.2f}%   {np.percentile(absrel[m], 90) * 100:8.2f}%   {lim:8.2f}%'
        )
        if np.median(absrel[m]) > 3 * lim + 1:
            warn(f'{lo}-{hi} m error {np.median(absrel[m]) * 100:.1f}% is >3x the stereo limit {lim:.1f}%')

    # range (euclidean) delivered instead of planar Z: ratio grows ~1/cos(angle) towards the sides
    W = Z.shape[2]
    col = np.broadcast_to(np.arange(W), Z.shape)[ok]
    mid, side = np.abs(col - W / 2) < W * 0.1, np.abs(col - W / 2) > W * 0.4
    if mid.sum() > 100 and side.sum() > 100:
        rc, rs = np.median(e[mid] / z[mid]), np.median(e[side] / z[side])
        say(
            f'ratio centre {rc:.4f}  sides {rs:.4f}  (range-instead-of-Z gives sides ~{1 / math.cos(math.atan(0.8 * W / 2 / fxc)):.2f}x centre)'
        )
        if abs(rs / rc - 1) > 0.05:
            warn(
                'depth ratio changes across the image: range (euclidean) vs Z (planar) confusion, or lens distortion not removed'
            )

    # pixel alignment: best horizontal shift of inverse depth; only a clear gain over 0 counts (SGBM edge fattening is noisy)
    inv_g, inv_e = 1 / np.where(ok_gt, Z, np.nan), 1 / np.where(np.isfinite(E) & (E > 0), E, np.nan)
    # mean, not median: the road's depth only varies by row, so most pixels ignore a horizontal shift; clip limits outliers
    cost = lambda sh: np.nanmean(
        np.minimum(np.abs(np.roll(inv_e, sh, axis=2)[:, :, 20:-20] - inv_g[:, :, 20:-20]), 0.5)
    )
    best = min(range(-16, 17), key=lambda sh: (cost(sh), abs(sh)))
    gain = 1 - cost(best) / cost(0) if best else 0.0
    say(f'best horizontal alignment shift {best:+d} px, {gain * 100:.0f}% lower error than 0 px')
    if best and gain > 0.2:
        warn(f'candidate depth is shifted {best:+d} px vs the left image (right-camera grid, crop, or resize offset)')
    return ok, bad


def stamp(m):
    return m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec


def to_np(m):
    if m.encoding == '32FC1':
        return np.frombuffer(m.data, np.float32).reshape(m.height, m.step // 4)[:, : m.width].astype(np.float64)
    if m.encoding in ('16UC1', 'mono16'):  # mm, 0 = no depth
        d = np.frombuffer(m.data, np.uint16).reshape(m.height, m.step // 2)[:, : m.width] / 1000.0
        return np.where(d > 0, d, np.nan)
    if m.encoding == 'bgr8':
        return np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, : m.width * 3].reshape(m.height, m.width, 3)
    raise SystemExit(f'unsupported encoding {m.encoding} (want 32FC1 metres or 16UC1 mm)')


gt, left, right, cand, info, meta = {}, {}, {}, {}, {}, {}
if a.offline:  # saved files: stereo_recorder GT + StereoNet offline-mode output
    gtdir, preddir = a.offline
    for f in sorted(glob.glob(os.path.join(gtdir, 'gt*.npy'))):
        i = int(os.path.basename(f)[2:-4])
        gt[i] = np.load(f).astype(np.float64)
        lf = os.path.join(gtdir, f'left{i:06d}.png')
        if os.path.exists(lf):
            left[i] = cv2.imread(lf)  # only for sample.png
        p = os.path.join(preddir, f'{i:06d}_depth.png')
        if os.path.exists(p):
            mm = cv2.imread(p, cv2.IMREAD_UNCHANGED)
            assert mm.dtype == np.uint16, f'{p}: want 16-bit millimetres, got {mm.dtype}'
            cand[i] = np.where(mm > 0, mm / 1000.0, np.nan)
    a.topic = a.topic or preddir
    if cand:
        meta.update(enc='uint16 mm files', frame='left (offline)', size=next(iter(cand.values())).shape[::-1])

    def matched():
        return sorted(set(gt) & set(cand))
else:
    rclpy.init()
    n = rclpy.create_node('depth_check')
    n.create_subscription(
        Image, '/hil/ground_truth/depth', lambda m: gt.__setitem__(stamp(m), to_np(m)), qos_profile_sensor_data
    )
    n.create_subscription(
        Image, '/hil/stereo/left/image_raw', lambda m: left.__setitem__(stamp(m), to_np(m)), qos_profile_sensor_data
    )
    n.create_subscription(
        CameraInfo,
        '/hil/stereo/right/camera_info',
        lambda m: info.update(fx=m.p[0], B=-m.p[3] / m.p[0]),
        qos_profile_sensor_data,
    )
    if a.sgbm or a.selftest:
        n.create_subscription(
            Image,
            '/hil/stereo/right/image_raw',
            lambda m: right.__setitem__(stamp(m), to_np(m)),
            qos_profile_sensor_data,
        )
    if a.topic:

        def on_cand(m):
            meta.update(enc=m.encoding, frame=m.header.frame_id, size=(m.width, m.height))
            cand[stamp(m)] = to_np(m)

        n.create_subscription(Image, a.topic, on_cand, qos_profile_sensor_data)
    pub = n.create_publisher(AckermannDriveStamped, '/hil/cmd_drive', 10)
    sgbm = cv2.StereoSGBM_create(
        0,
        64,
        5,
        P1=8 * 3 * 25,
        P2=32 * 3 * 25,
        uniquenessRatio=10,
        speckleWindowSize=100,
        speckleRange=2,
        mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY,
    )

    def matched():
        return sorted(set(gt) & set(cand)) if not a.selftest else sorted(gt)

    t0 = time.time()
    while len(matched()) < a.frames and time.time() - t0 < a.timeout:
        if a.drive:
            m = AckermannDriveStamped()
            m.drive.speed = a.drive
            pub.publish(m)
        rclpy.spin_once(n, timeout_sec=0.02)
        if a.sgbm and info:
            for s in sorted(set(left) & set(right) - set(cand)):
                d = (
                    sgbm.compute(
                        cv2.cvtColor(left[s], cv2.COLOR_BGR2GRAY), cv2.cvtColor(right[s], cv2.COLOR_BGR2GRAY)
                    ).astype(np.float64)
                    / 16
                )
                cand[s] = np.where(d > 0.5, info['fx'] * info['B'] / np.maximum(d, 1e-6), np.nan)
                meta.update(enc='sgbm', frame='left_camera_optical', size=(d.shape[1], d.shape[0]))
os.makedirs(a.out, exist_ok=True)
if not gt:
    raise SystemExit(
        'no /hil/ground_truth/depth: is the sim running a world rebuilt with depth_gt (make_world.py / make_sf_world.py)?'
    )
fx, B = info.get('fx', 284.109), info.get('B', 0.08)

if a.selftest:
    Z = np.stack([gt[s] for s in matched()][:10])
    H, W = Z.shape[1:]
    fxc = fx
    u, v = np.meshgrid(np.arange(W) - W / 2, np.arange(H) - H / 2)
    rng = np.random.default_rng(0)
    noisy = lambda Z, px: fxc * B / np.maximum(fxc * B / Z + rng.normal(0, px, Z.shape), 1e-3)
    holes = Z.copy()
    holes[rng.random(Z.shape) < 0.6] = np.nan
    cases = [  # name, candidate, word that must appear in the diagnosis ('' = must PASS)
        ('perfect', Z.copy(), ''),
        ('0.25 px disparity noise (good stereo)', noisy(Z, 0.25), ''),
        ('baseline 5% too large in the stack', Z * 1.05, 'disparity scale'),
        ('+1 px disparity offset', fxc * B / (fxc * B / Z + 1.0), 'disparity offset'),
        ('millimetres published as 32FC1', Z * 1000, 'unit'),
        ('depth on a grid shifted 4 px', np.roll(Z, 4, axis=2), 'shifted'),
        ('60% of pixels missing', holes, 'coverage'),
        ('range instead of planar Z', Z * np.sqrt(1 + (u / fxc) ** 2 + (v / fxc) ** 2), 'across the image'),
    ]
    fails = 0
    for name, E, want in cases:
        say(f'\n=== selftest: {name}')
        _, bad = score(Z, E, fx, B)
        good = (not bad) if not want else any(want in b for b in bad)
        fails += not good
        say(f'--> {"OK" if good else "WRONG"} (expected {"PASS" if not want else repr(want)})')
    # sim geometry: warp the right image onto the left with GT disparity s*fB/Z + c (row shift dy). Images, GT and
    # calibration agree only if (s, c, dy) = (1, 0, 0) gives the lowest photometric error on textured pixels.
    fr = [s for s in sorted(gt) if s in left and s in right][:5]
    gray = lambda im: cv2.cvtColor(im.astype(np.uint8), cv2.COLOR_BGR2GRAY).astype(np.float32)
    uu, vv = np.meshgrid(np.arange(W, dtype=np.float32), np.arange(H, dtype=np.float32))

    def photo(sc, c, dy):
        out = []
        for s in fr:
            g = gt[s]
            okz = np.isfinite(g) & (g > a.zmin) & (g < a.zmax)
            d = np.where(okz, sc * fxc * B / np.where(okz, g, 1), 0).astype(np.float32)
            gl, w = gray(left[s]), cv2.remap(gray(right[s]), uu - d - c, vv + dy, cv2.INTER_LINEAR)
            m = okz & (np.abs(cv2.Sobel(gl, cv2.CV_32F, 1, 0)) > 20) & (uu - d - c > 2)
            out.append(np.abs(w - gl)[m])
        return float(np.mean(np.concatenate(out)))

    if fr:
        grid = [
            (sc, c, dy) for sc in (0.98, 0.99, 1.0, 1.01, 1.02) for c in (-0.5, 0.0, 0.5) for dy in (-1.0, 0.0, 1.0)
        ]
        costs = {p: photo(*p) for p in grid}
        best = min(costs, key=costs.get)
        say(
            f'\n=== sim geometry (photometric warp, {len(fr)} frames): best scale {best[0]:.2f}, disparity offset {best[1]:+.1f} px, row shift {best[2]:+.0f} px'
        )
        say(
            f'    error at (1,0,0) {costs[(1.0, 0.0, 0.0)]:.2f}; at scale 0.98/1.02 {costs[(0.98, 0.0, 0.0)]:.2f}/{costs[(1.02, 0.0, 0.0)]:.2f}; offset -/+0.5 px {costs[(1.0, -0.5, 0.0)]:.2f}/{costs[(1.0, 0.5, 0.0)]:.2f}; row -/+1 {costs[(1.0, 0.0, -1.0)]:.2f}/{costs[(1.0, 0.0, 1.0)]:.2f}'
        )
        geo_ok = best == (1.0, 0.0, 0.0)
        say(
            f'--> {"OK" if geo_ok else "WRONG"}: left/right images, GT depth and camera_info {"agree" if geo_ok else "DISAGREE"}'
        )
        fails += not geo_ok
        cases.append(('geometry', None, ''))
    else:
        say('\n!! no left/right/GT triple received: sim geometry NOT checked')
        fails += 1
    say(f'\nRESULT selftest {len(cases) - fails}/{len(cases)} checks OK')
    open(os.path.join(a.out, 'selftest.txt'), 'w').write('\n'.join(lines) + '\n')
    raise SystemExit(1 if fails else 0)

say(
    f'candidate: {"OpenCV SGBM (laptop)" if a.sgbm else a.topic}  frames gt={len(gt)} cand={len(cand)} matched={len(matched())}'
)
if not cand:
    raise SystemExit(
        f'no candidate messages on {a.topic}: wrong topic name, QoS (needs best-effort-compatible) or ROS_DOMAIN_ID/DDS?'
    )
if not matched():
    near = min(gt, key=lambda s: abs(s - min(cand)))
    raise SystemExit(
        f'no stamp matches: candidate stamps are {(min(cand) - near) / 1e9:+.3f} s from GT. The stack must copy header.stamp from the input image (restamping with now()?)'
    )
say(f'encoding {meta["enc"]}, frame_id "{meta["frame"]}", size {meta["size"]}')
pre = []
if 'left' not in meta['frame']:
    pre.append(f'frame_id "{meta["frame"]}" does not look like the left camera: depth must be in left-camera pixels')
    say('  !! ' + pre[-1])
Z, E = [], []  # GT resized to the candidate grid (nearest: no blending across edges)
for s in matched():
    g, c = gt[s], cand[s]
    if g.shape != c.shape:
        g = cv2.resize(g.astype(np.float32), (c.shape[1], c.shape[0]), interpolation=cv2.INTER_NEAREST).astype(
            np.float64
        )
    Z.append(g)
    E.append(c)
Z, E = np.stack(Z), np.stack(E)
# ego-car body (BMW bonnet in the bottom rows): GT depth that stays fixed while the scene moves. Not part of the real rig.
if len(Z) > 1 and np.nanmedian(np.abs(np.diff(np.where(np.isfinite(Z), Z, np.nan), axis=0))) > 0:
    body = (np.nanstd(np.where(np.isfinite(Z), Z, np.nan), axis=0) < 1e-3) & (
        np.nanmax(np.where(np.isfinite(Z), Z, 0), axis=0) < 4
    )
    Z[:, body] = np.nan
    say(f'ego-car body masked: {body.mean() * 100:.1f}% of the image (GT depth constant across frames)')
else:
    say('  note: scene did not move (use --drive 3), ego-car bonnet NOT masked and is scored')
ok, bad = score(Z, E, fx, B)
bad = pre + bad

i = len(matched()) // 2
s = matched()[i]
H, W = Z.shape[1:]
L = cv2.resize(left.get(s, np.zeros((H, W, 3), np.uint8)).astype(np.uint8), (W, H))
viz = lambda d: cv2.applyColorMap(
    np.uint8(255 * np.clip(a.zmin / np.nan_to_num(np.maximum(d, a.zmin), nan=np.inf), 0, 1)), cv2.COLORMAP_TURBO
)
with np.errstate(invalid='ignore', divide='ignore'):
    err = np.where(ok[i], np.clip(np.abs(E[i] - Z[i]) / Z[i] / 0.2, 0, 1), 0)
cv2.imwrite(
    os.path.join(a.out, 'sample.png'),
    np.vstack(
        [
            np.hstack([L, viz(Z[i])]),
            np.hstack([viz(E[i]), cv2.applyColorMap(np.uint8(err * 255), cv2.COLORMAP_INFERNO)]),
        ]
    ),
)
say('sample.png: left | GT depth (near=red) / candidate depth | error (bright = 20%+)')
say('RESULT ' + ('PASS' if not bad else 'FAIL: ' + '; '.join(bad)))
open(os.path.join(a.out, 'report.txt'), 'w').write('\n'.join(lines) + '\n')
