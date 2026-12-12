#!/usr/bin/env python3
"""Charts of one board-in-the-loop suite run, light and dark, from benchmarks/data/board_suite_1212.json.
python3 tools/make_showcase_figures.py  ->  docs/figures/{drive_map,scenario_latency,frame_time,sim_distance,board_load}_{light,dark}.png"""

import json
import statistics

from make_readme_charts import ROOT, THEMES, figure, save

RUN = json.loads((ROOT / 'benchmarks' / 'data' / 'board_suite_1212.json').read_text())
TOWN = json.loads((ROOT / 'config' / 'maps' / 'town_map.json').read_text())
NAMES = dict(
    lane_hold='Lane keeping', signal='Signalled junction', right_turn='Right turn', left_turn='Left turn on arrow',
    emergency='Emergency stop', lane_loss='Camera blackout', obstacle='Sudden obstacle', follow='Slow lead car',
    route_lefts='Route: three lefts', route_mixed='Route: mixed turns', route_rights='Route: right turns',
    route='Route: four junctions', jam='Blocked road, replan', new_destination='New destination',
    zebra='Person at a crossing', taxi='Four taxi rides', taxi_click='Rides asked on the map', follow_fast='Faster lead car',
    follow_acc='Following gap', lane_change='Lane change', lane_change_wait='Lane change after waiting',
)  # fmt: skip
MOVING = 0.1
DIST = json.loads((ROOT / 'benchmarks' / 'data' / 'sim_distance_1212.json').read_text())


def p95(a):
    return sorted(a)[int(len(a) * 0.95)]


def drive_map(c, mode):
    metres = sum(d['metres'] for d in RUN)
    fig, ax = figure(c, 9, 7.6, f'{metres / 1000:.1f} km driven by the RDK X5 in {len(RUN)} scenarios', 'Every path of the 12 December run on the town map (blue). Collisions: 0')
    fig.subplots_adjust(left=0.02, right=0.98, top=0.89, bottom=0.02)
    for lane in TOWN['lanes']:
        xs, ys = zip(*lane['shape'])
        ax.plot(xs, ys, color=c['grid'], lw=2.2, zorder=1)
    for d in RUN:
        xs, ys = zip(*d['path'])
        ax.plot(xs, ys, color=c['blue'], lw=1.6, alpha=0.9, zorder=2)
    ax.set_aspect('equal')
    ax.set_xticks([])
    ax.set_yticks([])
    ax.spines['bottom'].set_visible(False)
    save(fig, 'drive_map', mode)


def scenario_latency(c, mode):
    fig, ax = figure(c, 9, 8.0, 'Image to driving command, by scenario', 'Milliseconds of real time while the car moves. Car code on the RDK X5')
    fig.subplots_adjust(left=0.22, right=0.95, top=0.85, bottom=0.07)
    for i, d in enumerate(RUN):
        a = [ms for ms, v in d['latency'] if v > MOVING]
        med, high = statistics.median(a), p95(a)
        ax.plot([med, high], [i, i], color=c['grid'], lw=3, zorder=1)
        ax.scatter(med, i, s=60, color=c['blue'], zorder=2, label='median' if i == 0 else None)
        ax.scatter(high, i, s=60, color=c['orange'], zorder=2, label='95th percentile' if i == 0 else None)
        ax.text(med - 3, i, f'{med:.0f}', ha='right', va='center', color=c['ink'], fontsize=9)
        ax.text(high + 3, i, f'{high:.0f}', ha='left', va='center', color=c['ink'], fontsize=9)
    ax.set_yticks(range(len(RUN)), [NAMES[d['name']] for d in RUN])
    ax.tick_params(axis='y', labelcolor=c['ink'])
    ax.invert_yaxis()
    ax.set_xlim(0, 215)
    ax.grid(axis='x', color=c['grid'], lw=0.8)
    ax.set_axisbelow(True)
    ax.legend(loc='upper center', bbox_to_anchor=(0.4, 1.07), ncol=2, frameon=False, labelcolor=c['ink'], fontsize=10)
    save(fig, 'scenario_latency', mode)


def frame_time(c, mode):
    perf = [r for d in RUN for r in d['perf']]
    groups = [('One detection pass', [r for r in perf if r[1] < 50]), ('Two passes (second look)', [r for r in perf if r[1] > 70])]
    fig, ax = figure(c, 9, 3.4, 'Where one camera frame goes', 'Median milliseconds inside the perception node on the RDK X5')
    fig.subplots_adjust(left=0.27, right=0.97, top=0.66, bottom=0.04)
    parts = [('YOLO11m (BPU)', c['blue']), ('stereo distance (CPU)', c['orange']), ('lane, lamps and the rest', c['mute'])]
    for i, (_, rows) in enumerate(groups):
        yolo, stereo, total = (statistics.median(r[k] for r in rows) for k in (1, 2, 3))
        left = 0.0
        for (label, colour), value in zip(parts, (yolo, stereo, max(total - yolo - stereo, 0))):
            ax.barh(i, value, left=left, height=0.55, color=colour, edgecolor=c['bg'], linewidth=2, label=label if i == 0 else None)
            if value > 7:
                ax.text(left + value / 2, i, f'{value:.0f}', ha='center', va='center', color='#ffffff' if colour != c['mute'] else c['ink'], fontsize=10, fontweight='bold')
            left += value
        ax.text(left + 1.5, i, f'{total:.0f} ms', va='center', color=c['ink'], fontsize=10, fontweight='bold')
    ax.set_yticks(range(len(groups)), [g[0] for g in groups])
    ax.tick_params(axis='y', labelcolor=c['ink'])
    ax.invert_yaxis()
    ax.set_xlim(0, 120)
    ax.set_xticks([])
    ax.spines['bottom'].set_visible(False)
    ax.legend(loc='upper center', bbox_to_anchor=(0.38, 1.3), ncol=3, frameon=False, labelcolor=c['ink'], fontsize=9.5)
    save(fig, 'frame_time', mode)
    for label, rows in groups:
        print(label, len(rows), 'samples; results/s', statistics.median(r[0] for r in rows), [statistics.median(r[k] for r in rows) for k in (1, 2, 3, 4)])


def sim_distance(c, mode):
    fig, ax = figure(c, 9, 3.9, 'Distance error against the simulator\'s true depth', f'{len(DIST["boxes"]):,} detections, percent of the true distance. Measured on the RDK X5')
    fig.subplots_adjust(left=0.12, right=0.97, top=0.70, bottom=0.10)
    ranges = ((2, 5), (5, 10), (10, 20))
    for k, (label, colour, share) in enumerate((('median', c['blue'], 0.5), ('90th percentile', c['orange'], 0.9))):
        for i, (lo, hi) in enumerate(ranges):
            e = sorted(abs(z - t) / t * 100 for _, z, t in DIST['boxes'] if lo <= t < hi)
            value = e[int(len(e) * share)]
            ax.bar(i - 0.18 + 0.36 * k, value, width=0.34, color=colour, edgecolor=c['bg'], linewidth=2, label=label if i == 0 else None)
            ax.text(i - 0.18 + 0.36 * k, value + 0.5, f'{value:.1f} %', ha='center', color=c['ink'], fontsize=10, fontweight='bold')
    ax.set_xticks(range(len(ranges)), [f'{lo} to {hi} m' for lo, hi in ranges])
    ax.tick_params(axis='x', labelcolor=c['ink'])
    ax.set_yticks([])
    ax.spines['bottom'].set_visible(True)
    ax.set_ylim(0, 26)
    ax.legend(loc='upper center', bbox_to_anchor=(0.45, 1.2), ncol=2, frameon=False, labelcolor=c['ink'], fontsize=10)
    save(fig, 'sim_distance', mode)


def board_load(c, mode):
    rows = json.loads((ROOT / 'benchmarks' / 'data' / 'board_load_1212.json').read_text())['rows']
    t = [r[0] / 60 for r in rows]

    def smooth(k):  # mean of the 15 samples around each
        v = [r[k] or 0 for r in rows]
        return [statistics.mean(v[max(i - 7, 0) : i + 8]) for i in range(len(v))]

    fig, ax = figure(c, 9, 4.2, 'RDK X5 load over a run of the scenarios', f'{len(rows):,} samples, one a second, {t[-1]:.0f} minutes, 15 s average')
    fig.subplots_adjust(left=0.08, right=0.97, top=0.72, bottom=0.14)
    for k, label, colour in ((2, 'BPU', c['blue']), (1, 'CPU, all 8 cores', c['orange'])):
        ax.plot(t, smooth(k), color=colour, lw=1.6, label=label)
    ax.set_ylim(0, 100)
    ax.set_xlim(0, t[-1])
    ax.set_xlabel('minutes', color=c['ink2'])
    ax.set_yticks([0, 25, 50, 75, 100], ['0', '25', '50', '75', '100 %'])
    ax.grid(axis='y', color=c['grid'], lw=0.8)
    ax.legend(loc='upper center', bbox_to_anchor=(0.5, 1.18), ncol=2, frameon=False, labelcolor=c['ink'], fontsize=10)
    save(fig, 'board_load', mode)


if __name__ == '__main__':
    for mode, colours in THEMES.items():
        drive_map(colours, mode)
        scenario_latency(colours, mode)
        frame_time(colours, mode)
        sim_distance(colours, mode)
        board_load(colours, mode)
