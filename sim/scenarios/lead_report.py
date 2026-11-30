"""Car-following drive, from simulator truth:  python3 scenarios/lead_report.py <run dir>...
Time gap = true bumper gap / own speed, sampled while the lead drives, from SETTLE_S after it set off."""
import json, math, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import score_drive as sd

SETTLE_S, LEAD = 4.0, 'WEBOTS_VEHICLE1'
for d in sys.argv[1:]:
    G = [json.loads(l) for l in open(d + '/gt.jsonl') if l.endswith('\n')]
    S = [json.loads(l) for l in open(d + '/planner.jsonl') if l.endswith('\n')]
    pos = [(g['t'], [a for a in g['actors'] if a['id'] == LEAD][0]['y']) for g in G]
    moving = [t for (t0, y0), (t, y) in zip(pos, pos[1:]) if abs(y - y0) > 0.01]
    if not moving:
        print(d, 'the lead car never moved'); continue
    start, stop = moving[0], moving[-1]
    sample = [(sd.gap_ahead(g)[0], g['v']) for g in G if start + SETTLE_S <= g['t'] <= stop and g['v'] > 1.0]
    tg = sorted(gap / v for gap, v in sample)
    r = sd.score(G)
    brakes, prev = 0, None
    for s in S:
        v = min(G, key=lambda g: abs(g['t'] - s['t']))['v'] if s['reason'] == 'brake' and prev != 'brake' else 0
        brakes += v > 1.0 and start + SETTLE_S <= s['t'] <= stop
        prev = s['reason']
    last = G[-1]
    if tg:
        print(f"{os.path.basename(d)}: lead drove {stop - start:.1f} s; scored {stop - start - SETTLE_S:.1f} s | time gap median {tg[len(tg)//2]:.2f} s, "
              f"inside 1.6-2.4 s {100 * sum(1.6 <= x <= 2.4 for x in tg) / len(tg):.0f} % | full brakes while following {brakes} | "
              f"closest gap {min(sd.gap_ahead(g)[0] for g in G if g['t'] >= start):.2f} m | stands {sd.gap_ahead(last)[0]:.2f} m behind "
              f"(speed {last['v']:.2f}) | collisions {len(r['collisions'])}")
    else:
        print(d, 'no samples')
