#!/usr/bin/env python3
"""python3 score_node.py <off.json> <on.json>: lamps found by the car's own perception code (g3 output, second look off / on),
in frames named <world>_<place>_<state>; at the stop line = the places 2.7 m behind it."""

import json
import re
import sys

COL = {'red': 1, 'amber': 2, 'green': 3, 'off': 0}


def score(path, world, where):
    frames = json.load(open(path))
    rows = [n for n in frames if n.startswith(world + '_') and (where is None or re.search(where, n))]
    got, wrong, false_green = {'red': 0, 'amber': 0, 'green': 0}, 0, 0
    for n in rows:
        truth = n[:-5].rsplit('_', 1)[1]
        read = {int(t[3].get('lamp') or 0) for t in frames[n]['targets'] if t[0] == 'traffic light'} - {0}
        if truth != 'off':
            got[truth] += COL[truth] in read
        wrong += bool(read - {COL[truth]})
        false_green += 3 in read and truth != 'green'
    return len(rows) // 4, got, wrong, false_green


for world in ('city', 'sf'):
    for where, label in ((r'b2(?!\d)', 'at the stop line'), (None, 'all distances')):
        for path, name in ((sys.argv[1], 'second look off'), (sys.argv[2], 'second look on ')):
            places, got, wrong, false_green = score(path, world, where)
            print(
                f'{world:4s} {label:16s} {name}: {places:2d} places | red {got["red"]:2d} amber {got["amber"]:2d} green {got["green"]:2d} | wrong colour {wrong:2d} | false green {false_green}'
            )
