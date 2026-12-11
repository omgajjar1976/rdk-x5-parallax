"""Camera-loss fault test:  python3 scenarios/fault_report.py <run dir> <loss from sim s> <loss to sim s>"""

import json, sys

d, a, b = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
G = [json.loads(l) for l in open(d + '/gt.jsonl') if l.endswith('\n')]
S = [json.loads(l) for l in open(d + '/planner.jsonl') if l.endswith('\n')]
before = [g for g in G if g['t'] < a][-1]
fault = next((s for s in S if s['t'] >= a and s.get('state') == 'FAULT'), None)
zero = next((g for g in G if g['t'] >= a and g['cmd'] == 0), None)
rest = next((g for g in G if zero and g['t'] >= zero['t'] and g['v'] < 0.1), None)
held = [s for s in S if fault and fault['t'] <= s['t'] < b]
back = next((s for s in S if s['t'] > b and s.get('state') != 'FAULT'), None)
after = [g for g in G if g['t'] > b + 0.5]
ok = bool(
    fault
    and zero
    and rest
    and rest['t'] < b
    and held
    and all(s['state'] == 'FAULT' and s['speed'] == 0 for s in held)
    and back
    and back['t'] - b < 1.5
    and after
    and max(g['v'] for g in after) > 1.0
)
print(f'speed before the camera stops {before["v"] * 3.6:.1f} km/h at sim {before["t"]:.2f}')
if fault and zero:
    print(
        f'images stop sim {a:.2f} -> FAULT after {fault["t"] - a:.2f} s -> zero command at the car after {zero["t"] - a:.2f} s -> at rest: '
        f'{"sim %.2f" % rest["t"] if rest else "NO"}'
    )
    print(
        f'stayed FAULT with command 0 until images returned: {bool(held) and all(s["state"] == "FAULT" and s["speed"] == 0 for s in held)}'
    )
if back:
    print(
        f'images back sim {b:.2f} -> left FAULT after {back["t"] - b:.2f} s -> drove again: {bool(after) and max(g["v"] for g in after) > 1.0}'
    )
print('CAMERA-LOSS FAULT TEST ' + ('PASS' if ok else 'FAIL'))
