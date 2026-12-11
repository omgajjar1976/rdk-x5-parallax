"""The judge must call board seed 56 a failure and a real dive past a slow car a dive.   python3 scenarios/test_judge.py"""

import os, sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import random_report as rr


def scene(speed, dive_at, appear=99.0, stand=2.0):
    """Car along +x at `speed`; a person `stand` m to the side 20 m ahead walks in once the gap is `dive_at`. `appear`: they
    are only there from that gap on (before, far to the side)."""
    G, x, py, t = [], 0.0, stand, 0.0
    while x < 20:
        gap = 20.0 - x
        if gap <= dive_at:
            py = max(py - 1.4 * 0.05, -2.0)
        shown = py if gap <= appear else 9.0
        G.append(
            {
                't': round(t, 2),
                'x': x,
                'y': 0.0,
                'yaw': 0.0,
                'v': speed,
                'actors': [{'id': 'HIL_PED_B', 'x': x + gap + rr.sd.FRONT, 'y': shown, 'yaw': 0.0}],
            }
        )
        x += speed * 0.05
        t += 0.05
    return G


assert rr.sped_past(scene(5.5, 3.0), 'HIL_PED_B', 1e9), '20 km/h at a person who had waited beside the lane'
assert not rr.sped_past(scene(1.5, 3.0), 'HIL_PED_B', 1e9), 'walking pace past them, then they dive: not our speed'
assert not rr.sped_past(scene(5.5, 6.0, appear=8.0), 'HIL_PED_B', 1e9), (
    'beside the lane for under 1.5 s: no time to slow'
)
real = os.path.join(os.path.dirname(__file__), '..', 'data', 'drive', '1127_234404_city')
if os.path.exists(real + '/gt.jsonl'):
    x = rr.judge(real)
    assert x['collisions'] == 1 and x['dives'] == 0 and 'collision' in x['fails'], ('board seed 56', x)
    print('board seed 56: failure, as it must be')
print('judge checks passed')
