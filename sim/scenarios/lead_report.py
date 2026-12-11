"""Car-following drive, from simulator truth:  python3 scenarios/lead_report.py <run dir>...
Gaps are bumper gaps measured ALONG the test route (straight, junction, first bend). Time gap = gap / own speed, sampled
while the lead drives, from SETTLE_S (env, default 10 as in target T6: within 1.6-2.4 s) after it set off."""

import json, os, sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lane_score import route_path, offset  # noqa: E402

SETTLE_S, LEAD = float(os.environ.get('SETTLE_S', '10')), 'WEBOTS_VEHICLE1'
EGO_FRONT_M, REAR_M = 3.85, 1.04
P = route_path()
for d in sys.argv[1:]:
    G = [json.loads(l) for l in open(d.rstrip('/') + '/gt.jsonl') if l.endswith('\n')]
    S = [json.loads(l) for l in open(d.rstrip('/') + '/planner.jsonl') if l.endswith('\n')]
    rows = []  # (t, bumper gap along the route, own speed, lead route m)
    for g in G:
        a = next(a for a in g['actors'] if a['id'] == LEAD)
        _, ie = offset(P, np.array([g['x'], g['y']]))
        _, il = offset(P, np.array([a['x'], a['y']]))
        rows.append((g['t'], (il - ie) * 0.1 - EGO_FRONT_M - REAR_M, g['v'], il * 0.1))
    moving = [
        t for (_, _, _, s0), (t, _, _, s) in zip(rows, rows[1:]) if 0.005 < s - s0 < 2.0
    ]  # >= 2 m in one frame: being placed
    if not moving:
        print(d, 'the lead car never moved')
        continue
    start, stop = moving[0], moving[-1]
    tg = np.array([gap / v for t, gap, v, _ in rows if start + SETTLE_S <= t <= stop and v > 1.0])
    hard, prev = 0, None
    for s in S:
        if s['reason'] == 'brake' and prev != 'brake' and start < s['t'] <= stop:
            hard += min(rows, key=lambda r: abs(r[0] - s['t']))[2] > 1.0
        prev = s['reason']
    at = {t: s for t, _, _, s in rows}
    lead_mps = (at[stop] - at[start]) / max(stop - start, 1e-9)
    after = [gap for t, gap, _, _ in rows if t >= start]
    head = f'{os.path.basename(d.rstrip("/"))}: lead {lead_mps * 3.6:.1f} km/h for {stop - start:.1f} s'
    if len(tg):
        head += (
            f' | scored {max(stop - start - SETTLE_S, 0):.1f} s: time gap median {np.median(tg):.2f} s (p5 {np.percentile(tg, 5):.2f}, '
            f'p95 {np.percentile(tg, 95):.2f}), inside 1.6-2.4 s {100 * np.mean((tg >= 1.6) & (tg <= 2.4)):.0f} %'
        )
    else:
        head += ' | no scored samples'
    print(
        head
        + f' | full brakes while the lead drove {hard} | closest gap {min(after):.2f} m | ends {rows[-1][1]:.2f} m behind, '
        f'speed {rows[-1][2]:.2f} m/s'
    )
