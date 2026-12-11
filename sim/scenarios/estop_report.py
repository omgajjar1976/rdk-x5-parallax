"""E-stop test facts:  python3 scenarios/estop_report.py <run dir> <on sim s> <reset sim s>"""

import json, math, sys

d, on, off = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
G = [json.loads(l) for l in open(d + '/gt.jsonl') if l.endswith('\n')]
before = [e for e in G if e['t'] < on][-1]
brake = next((e for e in G if e['t'] >= on and e['cmd'] == 0), None)
rest = next((e for e in G if brake and e['t'] >= brake['t'] and e['v'] < 0.1), None)
held = [e for e in G if rest and rest['t'] <= e['t'] <= off]
after = [e for e in G if e['t'] > off + 0.5]
ok = bool(
    brake
    and rest
    and held
    and max(e['v'] for e in held) < 0.1
    and max((e['cmd'] for e in G if brake['t'] <= e['t'] <= off), default=1) == 0
    and after
    and max(e['v'] for e in after) > 1.0
)
print(f'speed before e-stop {before["v"] * 3.6:.1f} km/h at sim {before["t"]:.2f}')
if brake and rest:
    dist = math.hypot(rest['x'] - brake['x'], rest['y'] - brake['y'])
    print(
        f'e-stop pressed sim {on:.2f} -> zero command at the car after {(brake["t"] - on) * 1000:.0f} ms (sim) -> at rest sim {rest["t"]:.2f}, {dist:.2f} m after the command'
    )
    print(
        f'stayed still with zero command until reset at sim {off:.2f}: {max(e["v"] for e in held) < 0.1 if held else "no samples"}'
    )
    print(f'drove again after reset: {bool(after) and max(e["v"] for e in after) > 1.0}')
print('E-STOP ' + ('PASS' if ok else 'FAIL'))
