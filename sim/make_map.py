#!/usr/bin/env python3
"""Export a SUMO road network as the car's map: python3 make_map.py <net.xml> <out map.json> [world name].
The world builders write config/maps/<world>_map.json (config/ is what the board gets).

The car never reads SUMO files: it reads this one, the same for every world. Coordinates are world coordinates (the net's offset
removed), metres. Contents:
  lanes        (a world may add 'heads_s' / 'heads_l': the signal heads at the lane's stop point, see signal_map.py)  id, road, index (0 = rightmost), width, speed, length, centre line, stop_back_m (where the stop line is painted:
               metres before the lane's end; 0 = no line)
  connections  from lane, to lane, direction (s straight, l left, r right, t u-turn, L partial left, R partial right), the
               turn path through the junction ('via'), whether the junction is signalled
  junctions    id, type, centre; signalled = has a traffic light program
Roads that are no roads (crossings, walking areas) are left out."""

import json
import sys
import xml.etree.ElementTree as ET


def either_lane(lanes, connections):
    """A turn may end in either lane of the road turned into (the car does not change lanes on a road, so without this a car in the right
    lane could only ever go straight or right). Each added turn is marked 'far'; the car draws its own arc for it."""
    by_id = {lane['id']: lane for lane in lanes}
    have = {(c['from'], c['to']) for c in connections}
    added = []
    for c in connections:
        if c['dir'] not in ('r', 'l'):
            continue
        for other in lanes:
            if other['road'] == by_id[c['to']]['road'] and (c['from'], other['id']) not in have:
                ends = [by_id[c['from']]['shape'][-1], other['shape'][0]]
                length = ((ends[1][0] - ends[0][0]) ** 2 + (ends[1][1] - ends[0][1]) ** 2) ** 0.5 * 1.1
                added.append(
                    {
                        'from': c['from'],
                        'to': other['id'],
                        'dir': c['dir'],
                        'via': ends,
                        'length': round(length, 2),
                        'signalled': c['signalled'],
                        'far': True,
                    }
                )
                have.add((c['from'], other['id']))
    return connections + added


def export(net_path, world='', lane_extra=None, turns_into_either_lane=False):
    root = ET.parse(net_path).getroot()
    ox, oy = map(float, root.find('location').get('netOffset').split(','))

    def shape(text):
        return [[round(float(p.split(',')[0]) - ox, 2), round(float(p.split(',')[1]) - oy, 2)] for p in text.split()]

    internal = {}
    lanes = []
    for edge in root.findall('edge'):
        if edge.get('function') == 'internal':
            for lane in edge.findall('lane'):
                internal[lane.get('id')] = {'length': float(lane.get('length')), 'shape': shape(lane.get('shape'))}
            continue
        if edge.get('function'):  # crossing, walking area
            continue
        for lane in edge.findall('lane'):
            lanes.append(
                {
                    'id': lane.get('id'),
                    'road': edge.get('id'),
                    'from': edge.get('from'),
                    'to': edge.get('to'),
                    'index': int(lane.get('index')),
                    'width': float(lane.get('width', 3.2)),
                    'speed': float(lane.get('speed')),
                    'length': float(lane.get('length')),
                    'shape': shape(lane.get('shape')),
                    'stop_back_m': float(lane.find('stopOffset').get('value'))
                    if lane.find('stopOffset') is not None
                    else 0.0,
                }
            )
    for lane in lanes:
        lane.update((lane_extra or {}).get(lane['id'], {}))
    next_internal = {}  # internal lane -> the internal lane that continues it (a left turn through a signalled junction is two of them)
    for c in root.findall('connection'):
        if c.get('from', '').startswith(':') and c.get('via'):
            next_internal[f'{c.get("from")}_{c.get("fromLane")}'] = c.get('via')

    def chain(first):
        """The turn path through the junction: the connection's internal lane and every internal lane that continues it."""
        shape, length, lane, seen = [], 0.0, first, set()
        while lane in internal and lane not in seen:
            seen.add(lane)
            part = internal[lane]
            shape += part['shape'][1:] if shape and part['shape'] and shape[-1] == part['shape'][0] else part['shape']
            length += part['length']
            lane = next_internal.get(lane)
        return {'length': length, 'shape': shape}

    known = {lane['id'] for lane in lanes}
    connections = []
    for c in root.findall('connection'):
        a, b = f'{c.get("from")}_{c.get("fromLane")}', f'{c.get("to")}_{c.get("toLane")}'
        if a not in known or b not in known:
            continue
        via = chain(c.get('via'))
        connections.append(
            {
                'from': a,
                'to': b,
                'dir': c.get('dir'),
                'via': via['shape'],
                'length': via['length'],
                'signalled': c.get('tl') is not None,
            }
        )
    junctions = [
        {
            'id': j.get('id'),
            'type': j.get('type'),
            'x': round(float(j.get('x')) - ox, 2),
            'y': round(float(j.get('y')) - oy, 2),
            'signalled': j.get('type') == 'traffic_light',
        }
        for j in root.findall('junction')
        if j.get('type') != 'internal'
    ]
    if turns_into_either_lane:
        connections = either_lane(lanes, connections)
    return {'world': world, 'lanes': lanes, 'connections': connections, 'junctions': junctions}


if __name__ == '__main__':
    data = export(sys.argv[1], sys.argv[3] if len(sys.argv) > 3 else '')
    with open(sys.argv[2], 'w') as f:
        json.dump(data, f, separators=(',', ':'))
    print(
        f'{sys.argv[2]}: {len(data["lanes"])} lanes, {len(data["connections"])} connections, {len(data["junctions"])} junctions'
    )
