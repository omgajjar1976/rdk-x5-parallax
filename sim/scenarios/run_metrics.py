"""Same measurements for every closed-loop run, so runs can be compared.   python3 scenarios/run_metrics.py <run dir>... [--csv out.csv]
ped_gap     smallest true gap (bumper to pedestrian) while the crossing pedestrian was in the path
end_gap     true gap to the vehicle ahead when the car finally stands
hard_stops  times the planner switched into full braking while the car was moving faster than 1 m/s
false_slow  ticks with the car moving where the planner braked/slowed for a gap far SHORTER than the truth
            (planner gap < 0.6 x true - 1 m), ignoring ticks with a pedestrian near the lane (predicted crossings)
restarts    times the car came to rest and set off again    no_perc   'no perception' ticks after start-up"""

import bisect, csv, json, os, sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import score_drive as sd


def latency(d):
    """Image stamp -> first command carrying it reaching the bridge (T4: p95 <= 150 ms in simulator time)."""
    if not os.path.exists(d + '/latency.jsonl'):
        return {'lat_sim_p50': None, 'lat_sim_p95': None, 'lat_wall_p95': None}
    L = [json.loads(l) for l in open(d + '/latency.jsonl') if l.endswith('\n')]
    L = [x for x in L if x['image'] > 2.0]  # after start-up
    pct = lambda k, q: round(sorted(x[k] for x in L)[min(int(q * len(L)), len(L) - 1)]) if L else None
    return {'lat_sim_p50': pct('sim_ms', 0.5), 'lat_sim_p95': pct('sim_ms', 0.95), 'lat_wall_p95': pct('wall_ms', 0.95)}


def metrics(d):
    jl = lambda f: [json.loads(l) for l in open(f) if l.endswith('\n')]
    G, S = jl(d + '/gt.jsonl'), jl(d + '/planner.jsonl')
    r = sd.score(G)
    gt = [g['t'] for g in G]
    at = lambda t: G[min(bisect.bisect_left(gt, t), len(G) - 1)]
    hard = false_slow = 0
    prev = None
    wide, sd.HALF_W = sd.HALF_W, 1.4  # the planner's corridor, for a like-for-like truth
    try:
        for s in S:
            g = at(s['t'])
            if s['reason'] == 'brake' and prev not in ('brake', 'brake hold') and g['v'] > 1.0:
                hard += 1
            prev = s['reason']
            if s['reason'] not in ('brake', 'follow') or g['v'] < 0.3 or s['gap'] is None:
                continue
            near_ped = any(
                a['id'].startswith('HIL_PED')
                and -1 < sd.local(g, a['x'], a['y'])[0] - sd.FRONT < 25
                and abs(sd.local(g, a['x'], a['y'])[1]) < 4.0
                for a in g['actors']
            )
            true, who = sd.gap_ahead(g)
            if not near_ped and s['gap'] < 0.6 * min(true, 60.0) - 1.0:
                false_slow += 1
    finally:
        sd.HALF_W = wide
    restarts, state = 0, 'start'
    for g in G:
        if state in ('start', 'rest') and g['v'] > 1.0:
            restarts += state == 'rest'
            state = 'moving'
        elif state == 'moving' and g['v'] < 0.1:
            state = 'rest'
    ped = r['pedestrians'].get('HIL_PED_B')
    last = r['stops'][-1] if r['stops'] else None
    return {
        'run': os.path.basename(d.rstrip('/')),
        'ped_gap': round(ped[0], 2) if ped else None,
        'end_gap': round(last['gap'], 2) if last and last['actor'] and G[-1]['v'] < 0.1 else None,
        'collisions': len(r['collisions']),
        'hard_stops': hard,
        'false_slow': false_slow,
        'restarts': restarts,
        'no_perc': sum(1 for s in S if s['reason'] == 'no perception' and s['t'] > 2),
        'sim_s': round(r['sim_s'], 1),
        **latency(d),
    }


if __name__ == '__main__':
    args = sys.argv[1:]
    out = None
    if '--csv' in args:
        i = args.index('--csv')
        out = args[i + 1]
        del args[i : i + 2]
    M = [metrics(d) for d in args if os.path.exists(d + '/gt.jsonl')]
    keys = list(M[0])
    print('  '.join(f'{k:>10s}' if k != 'run' else f'{k:24s}' for k in keys))
    for m in M:
        print('  '.join(f'{str(m[k]):>10s}' if k != 'run' else f'{m[k]:24s}' for k in keys))
    print('-- spread over', len(M), 'runs')
    for k in (
        'ped_gap',
        'end_gap',
        'hard_stops',
        'false_slow',
        'restarts',
        'no_perc',
        'collisions',
        'lat_sim_p50',
        'lat_sim_p95',
        'lat_wall_p95',
    ):
        v = sorted(m[k] for m in M if m[k] is not None)
        if v:
            print(f'   {k:10s} min {v[0]:>6}  median {v[len(v) // 2]:>6}  max {v[-1]:>6}   (n={len(v)})')
    if out:
        with open(out, 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=keys)
            w.writeheader()
            w.writerows(M)
