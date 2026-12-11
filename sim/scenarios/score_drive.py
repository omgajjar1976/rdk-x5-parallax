"""Score a closed-loop drive from the bridge's truth log (HIL_GT_LOG).   python3 scenarios/score_drive.py gt.jsonl   |   --selftest

Footprints (m, car origin = rear axle, x forward): ego and vehicles x -1.04..3.85, half width 1.07 (SUMO/scripted cars are
approximated with the ego's size); a pedestrian is a 0.3 m circle. Contact while the ego is slower than MOVING_MPS is
reported separately: the pedestrians follow a fixed path and can walk into a standing car.
Stop gap: ego front end to the nearest actor edge ahead in the ego's path, at the moment the ego comes to rest.
"""

import json, math, sys

FRONT, REAR, HALF_W, PED_R, MOVING_MPS, STOPPED_MPS = 3.85, -1.04, 1.07, 0.3, 0.3, 0.1


def local(e, ax, ay):
    dx, dy = ax - e['x'], ay - e['y']
    c, s = math.cos(e['yaw']), math.sin(e['yaw'])
    return dx * c + dy * s, -dx * s + dy * c  # forward, left


def outline(a):
    if a['id'].startswith('HIL_PED'):
        return [(a['x'], a['y'])], PED_R
    if a['id'] == 'HIL_BOX':  # the 0.8 m test cube
        return [(a['x'] + dx, a['y'] + dy) for dx in (-0.4, 0.0, 0.4) for dy in (-0.4, 0.0, 0.4)], 0.0
    c, s = math.cos(a['yaw']), math.sin(a['yaw'])
    xs = [REAR + k * (FRONT - REAR) / 12 for k in range(13)]
    pts = [(x, y) for x in xs for y in (-HALF_W, HALF_W)] + [(x, y) for x in (REAR, FRONT) for y in (-0.5, 0.0, 0.5)]
    return [(a['x'] + x * c - y * s, a['y'] + x * s + y * c) for x, y in pts], 0.0


def distance_to_ego(e, a):
    """0 = touching/overlapping."""
    pts, r = outline(a)
    best = math.inf
    for px, py in pts:
        f, l = local(e, px, py)
        best = min(best, max(math.hypot(max(REAR - f, 0, f - FRONT), max(abs(l) - HALF_W, 0)) - r, 0.0))
    return best


def gap_ahead(e):
    best = (math.inf, None)
    for a in e['actors']:
        pts, r = outline(a)
        for px, py in pts:
            f, l = local(e, px, py)
            if f >= FRONT - 0.5 and abs(l) <= HALF_W + r:
                best = min(best, (max(f - r - FRONT, 0.0), a['id']), key=lambda t: t[0])
    return best


def score(rows):
    moved, was_moving, stops, hits, touching, nearest = False, False, [], [], set(), (math.inf, None, None)
    ped = {}  # smallest in-path gap to each pedestrian once the ego has moved
    for e in rows:
        if e['v'] > 1.0:
            moved = was_moving = True
        if moved and was_moving and e['v'] < STOPPED_MPS:
            g, who = gap_ahead(e)
            stops.append({'t': e['t'], 'gap': g, 'actor': who, 'x': e['x'], 'y': e['y']})
            was_moving = False
        for a in e['actors']:
            if moved and a['id'].startswith('HIL_PED'):
                g, who = gap_ahead(dict(e, actors=[a]))
                if who and g < ped.get(a['id'], (math.inf,))[0]:
                    ped[a['id']] = (g, e['t'], e['v'])
            d = distance_to_ego(e, a)
            if e['v'] >= MOVING_MPS and moved and d < nearest[0]:
                nearest = (d, a['id'], e['t'])
            if d == 0.0:
                if a['id'] not in touching:
                    hits.append({'t': e['t'], 'actor': a['id'], 'ego_speed': e['v']})
                    touching.add(a['id'])
            else:
                touching.discard(a['id'])
    return {
        'moved': moved,
        'stops': stops,
        'collisions': [h for h in hits if h['ego_speed'] >= MOVING_MPS],
        'contacts_while_standing': [h for h in hits if h['ego_speed'] < MOVING_MPS],
        'closest_while_moving': nearest,
        'pedestrians': ped,
        'max_speed': max((e['v'] for e in rows), default=0.0),
        'sim_s': (rows[-1]['t'] - rows[0]['t']) if rows else 0.0,
        'travel': math.hypot(rows[-1]['x'] - rows[0]['x'], rows[-1]['y'] - rows[0]['y']) if rows else 0.0,
    }


def report(r):
    print(
        f'sim {r["sim_s"]:.1f} s, ego moved: {r["moved"]}, max speed {r["max_speed"] * 3.6:.1f} km/h, straight-line travel {r["travel"]:.1f} m'
    )
    for s in r['stops']:
        g = 'nothing ahead in the path' if s['actor'] is None else f'gap {s["gap"]:.2f} m to {s["actor"]}'
        print(f'  STOP at sim {s["t"]:.2f} s (x {s["x"]:.1f}, y {s["y"]:.1f}): {g}')
    for who, (g, t, v) in sorted(r['pedestrians'].items()):
        print(f'  {who}: smallest gap while it was in the path {g:.2f} m (sim {t:.2f} s, ego {v * 3.6:.1f} km/h then)')
    d, who, t = r['closest_while_moving']
    if who:
        print(f'  closest approach while moving: {d:.2f} m to {who} at sim {t:.2f} s')
    print(
        f'  collisions while moving: {len(r["collisions"])}'
        + ''.join(
            f'\n    {c["actor"]} at sim {c["t"]:.2f} s, ego {c["ego_speed"] * 3.6:.1f} km/h' for c in r['collisions']
        )
    )
    print(
        f'  contacts while the ego stood still: {len(r["contacts_while_standing"])}'
        + ''.join(f'\n    {c["actor"]} at sim {c["t"]:.2f} s' for c in r['contacts_while_standing'])
    )


def selftest():
    # ego at the origin heading -y (like the city straight); a pedestrian standing 12 m ahead of the origin
    ped = {'id': 'HIL_PED_A', 'x': 0.0, 'y': -12.0, 'yaw': 0.0}
    mk = lambda t, y, v, acts: {'t': t, 'x': 0.0, 'y': y, 'yaw': -math.pi / 2, 'v': v, 'actors': acts}
    r = score([mk(0, 0, 0, [ped]), mk(1, -2, 3, [ped]), mk(2, -4, 0.0, [ped])])  # stops with front at y -7.85
    assert len(r['stops']) == 1 and abs(r['stops'][0]['gap'] - (12 - 0.3 - 4 - 3.85)) < 1e-9 and not r['collisions'], r
    r = score([mk(0, 0, 3, [ped]), mk(1, -5, 3, [ped]), mk(2, -8.0, 3, [ped])])  # drives into it
    assert len(r['collisions']) == 1 and r['collisions'][0]['ego_speed'] == 3, r
    walk = lambda x: {'id': 'HIL_PED_B', 'x': x, 'y': -7.0, 'yaw': 0.0}  # walks into the standing car
    r = score([mk(0, 0, 3, [walk(5)]), mk(1, -4, 0.0, [walk(5)]), mk(2, -4, 0.0, [walk(1.2)])])
    assert not r['collisions'] and len(r['contacts_while_standing']) == 1, r
    r = score([mk(0, 0, 3, [dict(walk(4.0))]), mk(1, -4, 0.0, [dict(walk(4.0))])])  # beside the path: no gap, no hit
    assert r['stops'][0]['actor'] is None and not r['collisions'], r
    car = {'id': 'SUMO_VEHICLE1', 'x': 0.0, 'y': -14.0, 'yaw': -math.pi / 2}  # rear end at y -12.96
    r = score([mk(0, 0, 3, [car]), mk(1, -4, 0.0, [car])])
    assert abs(r['stops'][0]['gap'] - (14 - 1.04 - 4 - 3.85)) < 1e-6, r
    r = score([mk(0, 0, 3, [ped]), mk(1, -4, 0.0, [ped])])
    assert abs(r['pedestrians']['HIL_PED_A'][0] - (12 - 0.3 - 4 - 3.85)) < 1e-9, r
    print('score_drive self-check passed')


if __name__ == '__main__':
    if sys.argv[1] == '--selftest':
        selftest()
    else:
        report(score([json.loads(l) for l in open(sys.argv[1]) if l.endswith('\n')]))
