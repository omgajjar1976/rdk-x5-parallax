"""State-machine drive facts from simulator truth:  python3 scenarios/fsm_report.py <run dir>...
Parked-car approach = from the top speed after the pedestrian encounter until the car rests. A full brake = the command at
the car drops to 0 while it is faster than 1 m/s. Deceleration = over 0.3 s windows while faster than 1 m/s."""

import bisect, json, os, sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import score_drive as sd

for d in sys.argv[1:]:
    G = [json.loads(l) for l in open(d + '/gt.jsonl') if l.endswith('\n')]
    S = [json.loads(l) for l in open(d + '/planner.jsonl') if l.endswith('\n')]
    r = sd.score(G)
    gt = [g['t'] for g in G]
    ped = min(((v[0], v[1]) for v in r['pedestrians'].values()), default=(None, None))
    after = [i for i, g in enumerate(G) if ped[1] is None or g['t'] >= ped[1]]
    peak = max(after, key=lambda i: G[i]['v'])
    seg = G[peak:]
    full = sum(1 for a, b in zip(seg, seg[1:]) if b['cmd'] == 0 and a['cmd'] > 0 and b['v'] > 1.0)
    decel = 0.0
    for a in seg:
        j = min(bisect.bisect_left(gt, a['t'] + 0.3), len(G) - 1)
        if G[j]['v'] > 1.0 and G[j]['t'] - a['t'] > 0.2:
            decel = max(decel, (a['v'] - G[j]['v']) / (G[j]['t'] - a['t']))
    brake = next((s for s in S if s['reason'] == 'brake' and s['t'] > 2 and (ped[1] is None or s['t'] <= ped[1])), None)
    v_brake = G[min(bisect.bisect_left(gt, brake['t']), len(G) - 1)]['v'] * 3.6 if brake else None
    top_before = max(g['v'] for g in G if brake is None or g['t'] <= brake['t']) * 3.6  # T5 wants a 20 km/h approach
    react = next(
        (
            s
            for s in S
            if s['t'] > 1
            and s['reason'] in ('follow', 'brake', 'brake hold')
            and (s.get('near') or [''])[0] == 'person'
        ),
        None,
    )
    top_react = (
        max(g['v'] for g in G if g['t'] <= react['t']) * 3.6 if react else None
    )  # settled speed before it reacts
    states = {}
    for s in S:
        states[s.get('state')] = states.get(s.get('state'), 0) + 1
    print(
        f'{os.path.basename(d)} | top speed before FIRST reaction {"-" if top_react is None else round(top_react, 1)} km/h | top speed before the pedestrian brake {"-" if brake is None else round(top_before, 1)} km/h | ped gap {ped[0] if ped[0] is None else round(ped[0], 2)} (speed at its brake '
        f'{"-" if v_brake is None else round(v_brake, 1)} km/h) | parked approach: from {G[peak]["v"] * 3.6:.1f} km/h, full brakes above 1 m/s {full}, '
        f'hardest {decel:.2f} m/s^2, stops {sd.gap_ahead(G[-1])[0]:.2f} m | collisions {len(r["collisions"])} | ticks by state {states}'
    )
