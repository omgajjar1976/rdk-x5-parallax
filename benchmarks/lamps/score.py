#!/usr/bin/env python3
"""python3 score.py scores.json: per world and method, in how many frames the true colour was read from some head, and in
how many a colour was read that no head showed (frames: <world>_<place>_<state>, all heads showing <state>)."""
import json
import re
import sys

COLOUR = {'red': 1, 'amber': 2, 'green': 3, 'off': 0}
METHODS = [(src, thr) for src in (('full',), ('zoom',), ('full', 'zoom')) for thr in (0.25, 0.12, 0.05)]


def main(path):
    frames = json.load(open(path))
    for world in ('city', 'sf'):
        names = [n for n in frames if n.startswith(world + '_')]
        print(f'{world}: {len(names)} frames ({len(names) // 4} places x red, amber, green, dark)')
        print('  method          red   amber  green found | wrong colour: any  | green read when not green')
        for sources, thr in METHODS:
            found = {1: 0, 2: 0, 3: 0}
            wrong = false_green = lit = 0
            for name in names:
                truth = COLOUR[name.rsplit('_', 1)[1]]
                read = {c for s in sources for score, _, c in frames[name][s] if score >= thr and c}
                if truth:
                    found[truth] += truth in read
                    lit += 1
                wrong += bool(read - {truth})
                false_green += 3 in read and truth != 3
            places = len(names) // 4
            shares = '  '.join(f'{100 * found[c] / places:4.0f}%' for c in (1, 2, 3))
            print(f'  {"+".join(sources):9s}{thr:5.2f}  {shares}  | {wrong:4d} / {len(names)} | {false_green}')


if __name__ == '__main__':
    main(sys.argv[1])
