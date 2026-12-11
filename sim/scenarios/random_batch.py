#!/usr/bin/env python3
"""Random straight-road drives on the laptop stack. Every scenario comes from its seed: a failure can be run again.
   scenarios/random_batch.py <label> [--seeds 1-30]      one run again: --seeds 7      list only: --dry
Varied: whether a person crosses, from which side, how fast, when (trigger distance), pausing or turning back; and the
other car: parked (where), driving ahead of us (speed, start gap) or gone. NOT varied: road, background traffic, light."""

import argparse, csv, json, os, random, subprocess, sys

HERE = os.path.dirname(os.path.abspath(__file__))
os.chdir(os.path.join(HERE, '..'))


def scenario(seed):
    r = random.Random(seed)
    env = {'TARGET': os.environ.get('TARGET', 'laptop'), 'END_S': '14', 'HIL_END_Y': '-56'}
    d = {'seed': seed}
    pick = r.random()
    if pick < 0.5:
        d['car'] = f'parked at y {(y := round(r.uniform(-60, -50), 1))}'
        env.update(HIL_CUTIN='0', HIL_PARK_Y=str(y))
    elif pick < 0.8:
        kmh, gap = round(r.uniform(6, 16), 1), round(r.uniform(10, 20), 1)
        d['car'] = f'leads at {kmh} km/h from {gap} m'
        env.update(HIL_CUTIN='lead', HIL_LEAD_KMH=str(kmh), HIL_LEAD_GAP_M=str(gap))
    else:
        d['car'] = 'none'
        env.update(HIL_CUTIN='away')
    if r.random() < 0.85:
        trig, speed, side = round(r.uniform(12, 28), 1), round(r.uniform(0.7, 2.0), 2), r.choice([1, -1])
        env.update(CROSS=str(trig), HIL_PED_SPEED=str(speed), HIL_PED_DIR=str(side))
        kind = r.random()
        d['person'] = (
            f'from {"the right" if side == 1 else "the left"} at {speed} m/s, starts when we are {trig} m away'
        )
        if kind > 0.8:
            walk = round(r.uniform(1.0, 4.5), 1)
            env['HIL_PED_TURN'] = str(walk)
            d['person'] += f', turns back after {walk} m'
        elif kind > 0.6:
            walk, wait = round(r.uniform(2.5, 5.0), 1), round(r.uniform(1.0, 5.0), 1)
            env['HIL_PED_PAUSE'] = f'{walk},{wait}'
            d['person'] += f', stands {wait} s after {walk} m'
    else:
        env['CROSS'] = '-1000'
        d['person'] = 'none'
    return d, env


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('label')
    ap.add_argument('--seeds', default='1-30')
    ap.add_argument('--dry', action='store_true')
    a = ap.parse_args()
    lo, _, hi = a.seeds.partition('-')
    seeds = range(int(lo), int(hi or lo) + 1)
    B = f'data/batch/{a.label}'
    os.makedirs(B, exist_ok=True)
    plan = [scenario(s) for s in seeds]
    json.dump([{**d, 'env': e} for d, e in plan], open(B + '/scenarios.json', 'w'), indent=1)
    if a.dry:
        for d, _ in plan:
            print(f'seed {d["seed"]:3d} | car: {d["car"]:32s} | person: {d["person"]}')
        sys.exit()
    sys.path.insert(0, HERE)
    import random_report

    rows = []
    for d, env in plan:
        log = f'{B}/seed{d["seed"]}.log'
        clean = {k: v for k, v in os.environ.items() if not k.startswith(('HIL_', 'CROSS', 'SCENARIO', 'ESTOP'))}
        subprocess.run(
            ['timeout', '400', 'scenarios/drive_test.sh', '150', 'city'],
            env={**clean, **env},
            stdout=open(log, 'w'),
            stderr=subprocess.STDOUT,
        )
        run = next(
            (
                l.split('logs: ', 1)[1].strip()
                for l in reversed(open(log).read().splitlines())
                if l.startswith('logs: ')
            ),
            None,
        )
        try:
            x = random_report.judge(run)
        except Exception as e:  # a run that cannot be judged is a result too, never dropped
            x = {'run': str(run), 'fails': [f'not judged: {type(e).__name__}'], 'unavoidable': False}
        rows.append({'seed': d['seed'], 'car': d['car'], 'person': d['person'], **x, 'fails': ';'.join(x['fails'])})
        print(f'seed {d["seed"]:3d} {"PASS" if not x["fails"] else "FAIL " + ",".join(x["fails"])}', flush=True)
        with open(B + '/results.csv', 'w') as f:
            w = csv.DictWriter(f, fieldnames=list(max(rows, key=len)))
            w.writeheader()
            w.writerows(rows)
    bad = [r for r in rows if r['fails']]
    print(
        f'== {len(rows)} drives: {len(rows) - len(bad)} pass, {len(bad)} fail, {sum(r["unavoidable"] for r in rows)} unavoidable person cases'
    )
    for r in rows:
        if str(r.get('collisions') or 0) != '0':
            print(
                f'  COLLISION seed {r["seed"]}: {"dive, too late to stop (excused)" if r.get("dives") else "counted as a failure"} | {r["run"]}'
            )
    for r in bad:
        print(f'  seed {r["seed"]}: {r["fails"]} | car {r["car"]} | person {r["person"]} | {r["run"]}')
