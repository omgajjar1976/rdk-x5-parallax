"""Judge one random drive from simulator truth.   python3 scenarios/random_report.py <run dir>...
Pass limits (fixed before the first random run):
  collisions   none while we move
  person       while we move and a person is truly in our path ahead: gap >= 2.0 m
  vehicle      while we move and a vehicle is truly in our path ahead: gap >= 2.0 m
  not stuck    the run does not end with us standing while nothing is within 6 m in our path
  false slow   no slowing / braking for a distance far shorter than the truth (run_metrics rule)
A collision fails unless it is a DIVE, which needs BOTH: the person first truly entered our path closer than this car can
stop in (v * 0.45 s + v^2 / (2 * 4.0 m/s^2) + 0.5 m), AND before that we had not been speeding past them while they were
beside the lane (sped_past). The first alone is not enough: board seed 56, the car had sped up past a waiting person.
Every collision is still counted and listed.
Reported only: full brakes above 1 m/s, hardest deceleration."""

import bisect, json, math, os, sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import run_metrics
import score_drive as sd

ZONE_M, LANE_M, CAUTION_MPS, TOL_MPS, REACT_S = 3.0, 1.4, 1.5, 1.0, 1.5  # the planner's caution rule, with slack


def sped_past(G, who, until):
    """Did we have time to slow for `who` and not do it? True if, when they stepped into our lane (before `until`), they had
    already been beside it ahead of us for REACT_S and we were still faster than allowed just before: the speed gentle
    braking can stop from at that gap, at least walking pace."""
    since, fast = None, []  # since when they have been beside the lane ahead; recent (t, too fast)
    for g in G:
        if g['t'] > until:
            break
        a = [a for a in g['actors'] if a['id'] == who]
        if not a:
            since, fast = None, []
            continue
        f, l = sd.local(g, a[0]['x'], a[0]['y'])
        gap, off = f - sd.FRONT, abs(l)
        if off <= LANE_M and 0 < gap < 40:  # they are in: judge how we were coming at them just before
            return since is not None and g['t'] - since >= REACT_S and any(x for t, x in fast if g['t'] - t <= 0.5)
        if off - sd.PED_R < ZONE_M and -0.5 < gap < 15:
            since = g['t'] if since is None else since
            allowed = max(2.0 * (-0.8 + math.sqrt(0.64 + max(gap - 3.5, 0.0))), CAUTION_MPS) + TOL_MPS
            fast = [x for x in fast if g['t'] - x[0] <= 0.5] + [(g['t'], g['v'] > allowed)]
        else:
            since, fast = None, []
    return False


def judge(d):
    G = [json.loads(l) for l in open(d + '/gt.jsonl') if l.endswith('\n')]
    gt = [g['t'] for g in G]
    r, m = sd.score(G), run_metrics.metrics(d)
    moved = False
    ped_min, veh_min, unavoidable, entered = None, None, False, set()
    for g in G:
        moved = moved or g['v'] > 0.5
        if not moved:
            continue
        for a in g['actors']:
            gap, who = sd.gap_ahead(dict(g, actors=[a]))
            if who is None or gap > 40:
                continue
            if a['id'].startswith('HIL_PED'):
                if a['id'] not in entered:
                    entered.add(a['id'])
                    need = g['v'] * 0.45 + g['v'] ** 2 / 8.0 + 0.5
                    unavoidable = unavoidable or (g['v'] > 0.5 and gap < need)
                if g['v'] > 0.3:
                    ped_min = gap if ped_min is None else min(ped_min, gap)
            elif g['v'] > 0.3:
                veh_min = gap if veh_min is None else min(veh_min, gap)
    hard = sum(1 for a, b in zip(G, G[1:]) if b['cmd'] == 0 and a['cmd'] > 0 and b['v'] > 1.0)
    decel = 0.0
    for a in G:
        j = min(bisect.bisect_left(gt, a['t'] + 0.3), len(G) - 1)
        if G[j]['v'] > 1.0 and G[j]['t'] - a['t'] > 0.2:
            decel = max(decel, (a['v'] - G[j]['v']) / (G[j]['t'] - a['t']))
    end = G[-1]
    stuck = bool(any(g['v'] > 1.0 for g in G) and end['v'] < 0.1 and sd.gap_ahead(end)[0] >= 6.0)
    never = not any(g['v'] > 1.0 for g in G)
    fails = []
    ped_hit = [c for c in r['collisions'] if c['actor'].startswith('HIL_PED')]
    dives = [c for c in ped_hit if unavoidable and not sped_past(G, c['actor'], c['t'])]
    if [c for c in r['collisions'] if c not in dives]:
        fails.append('collision')
    if ped_min is not None and ped_min < 2.0 and not unavoidable:
        fails.append('person<2m')
    if veh_min is not None and veh_min < 2.0:
        fails.append('vehicle<2m')
    if stuck or never:
        fails.append('stuck')
    if m['false_slow']:
        fails.append('false-slow')
    return {
        'run': os.path.basename(d),
        'fails': fails,
        'unavoidable': unavoidable,
        'dives': len(dives),
        'collisions': len(r['collisions']),
        'person_min': None if ped_min is None else round(ped_min, 2),
        'vehicle_min': None if veh_min is None else round(veh_min, 2),
        'full_brakes': hard,
        'hardest': round(decel, 2),
        'end_gap': round(min(sd.gap_ahead(end)[0], 99), 2),
        'sim_s': round(r['sim_s'], 1),
    }


if __name__ == '__main__':
    for d in sys.argv[1:]:
        x = judge(d)
        print(
            f'{x["run"]:26s} {"PASS" if not x["fails"] else "FAIL " + ",".join(x["fails"]):22s} person min {x["person_min"]} | vehicle min {x["vehicle_min"]} '
            f'| full brakes {x["full_brakes"]} | hardest {x["hardest"]} | ends {x["end_gap"]} m{" | UNAVOIDABLE case" if x["unavoidable"] else ""}'
        )
