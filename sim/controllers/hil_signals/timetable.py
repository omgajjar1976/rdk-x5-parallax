"""The town's signal timetable in the form the car receives it (src/signal_timing.py), made from the lamps' own plan (signal_plan.py)."""

import json
import os

from signal_plan import AMBER_S, CYCLE_S, phases

SIM = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..')


def town_groups(map_path=os.path.join(SIM, '..', 'config', 'maps', 'town_map.json')):
    """{(junction, road in): 'A' (an east-west road) or 'B' (north-south)} for every signalled approach, from the car's map."""
    with open(map_path) as f:
        data = json.load(f)
    lanes = {lane['id']: lane for lane in data['lanes']}
    out = {}
    for c in data['connections']:
        if c['signalled']:
            lane = lanes[c['from']]
            (x0, y0), (x1, y1) = lane['shape'][-2], lane['shape'][-1]
            out[(lane['to'], lane['road'])] = 'A' if abs(x1 - x0) > abs(y1 - y0) else 'B'
    return out


def town_timetable():
    windows, at = {}, 0.0
    for seconds, group, movement, colour in phases():
        if colour == 'green':
            windows.setdefault((group, movement), []).append([at, at + seconds])
        at += seconds
    green = {}
    for (junction, road), group in town_groups().items():
        green[f'{junction}|{road}|s'] = windows[(group, 'straight')]
        green[f'{junction}|{road}|l'] = windows[(group, 'left')]
    return {'cycle': CYCLE_S, 'amber': AMBER_S, 'green': green}
