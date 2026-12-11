#!/usr/bin/env python3
"""The README's charts, light and dark, from the measurement records.   python3 tools/make_readme_charts.py  ->  docs/figures/*_{light,dark}.png"""

import json
import pathlib

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

ROOT = pathlib.Path(__file__).resolve().parent.parent
OUT = ROOT / 'docs' / 'figures'
THEMES = {  # surface, text, secondary, grid, blue, orange, muted, red, amber, green
    'light': dict(
        bg='#ffffff',
        ink='#191919',
        ink2='#666666',
        grid='#e6e6e6',
        blue='#257de0',
        orange='#f47230',
        mute='#b9b9b9',
        red='#ec4647',
        amber='#f2a600',
        green='#008a17',
    ),
    'dark': dict(
        bg='#191919',
        ink='#efefef',
        ink2='#9c9c9c',
        grid='#333333',
        blue='#338ced',
        orange='#e76624',
        mute='#5c5c5c',
        red='#eb6263',
        amber='#d28e05',
        green='#0aac23',
    ),
}


def figure(c, w, h, title, sub):
    fig, ax = plt.subplots(figsize=(w, h), dpi=150)
    fig.patch.set_facecolor(c['bg'])
    ax.set_facecolor(c['bg'])
    for side in ('top', 'right', 'left'):
        ax.spines[side].set_visible(False)
    ax.spines['bottom'].set_color(c['grid'])
    ax.tick_params(colors=c['ink2'], length=0, labelsize=10)
    fig.text(0.012, 0.965, title, color=c['ink'], fontsize=14, fontweight='bold', va='top')
    fig.text(0.012, 0.965 - 0.34 / h, sub, color=c['ink2'], fontsize=10, va='top')
    return fig, ax


def save(fig, name, mode):
    fig.savefig(OUT / f'{name}_{mode}.png', facecolor=fig.get_facecolor())
    plt.close(fig)


def bars(c, mode, name, title, sub, rows, xmax, fmt, left, h=4.0):
    fig, ax = figure(c, 9, h, title, sub)
    fig.subplots_adjust(left=left, right=0.97, top=1 - 0.95 / h, bottom=0.04)
    for i, (label, value, note, ours) in enumerate(rows):
        ax.barh(i, value, height=0.62, color=c['blue'] if ours else c['mute'])
        ax.text(
            value + xmax * 0.012,
            i,
            fmt.format(value) + (f'   {note}' if note else ''),
            va='center',
            color=c['ink'],
            fontsize=10,
            fontweight='bold' if ours else 'normal',
        )
    ax.set_yticks(range(len(rows)), [r[0] for r in rows])
    ax.tick_params(axis='y', labelcolor=c['ink'])
    ax.invert_yaxis()
    ax.set_xlim(0, xmax)
    ax.set_xticks([])
    ax.spines['bottom'].set_visible(False)
    save(fig, name, mode)


def lane_iou(c, mode):
    bars(
        c,
        mode,
        'lane_iou',
        'Lane mask quality on the BPU',
        'Line IoU against the float model (higher is better), with the time per frame where measured. 7-8 December.',
        [
            ('TwinLiteNet, INT8', 0.23, '8.8 ms', False),
            ('+ per-channel calibration', 0.29, '', False),
            ('all INT16', 0.21, '9.4 ms', False),
            ('dilated convs on CPU, INT8', 0.23, '', False),
            ('dilated convs on CPU, INT16', 0.21, '120 ms', False),
            ('dilated + attention on CPU', 0.69, '217 ms', False),
            ('LaneLines (ours), INT8', 0.96, '0.59 ms', True),
        ],
        1.2,
        '{:.2f}',
        0.27,
    )


def pipeline(c, mode):
    bars(
        c,
        mode,
        'latency_journey',
        'Image to command, 95th percentile, real time',
        'Milliseconds on the date measured (lower is better). Workloads differ: by 10 December two models run on the BPU.',
        [
            ('27 Nov  first closed loop', 602, '', False),
            ('27 Nov  parallel stereo', 292, '', False),
            ('30 Nov  stereo in C++', 135, '', False),
            ('10 Dec  car in C++', 128, 'town, YOLO11m + LaneLines', True),
        ],
        850,
        '{:.0f} ms',
        0.25,
        h=3.0,
    )


def latency_hist(c, mode):
    d = json.load(open(ROOT / 'benchmarks/data/latency_moving_2026-12-10.json'))
    bins = sorted((int(k), v) for k, v in d['bins_5ms'].items() if 40 <= int(k) < 180)
    fig, ax = figure(
        c,
        9,
        3.6,
        'Image to command while driving',
        f'{d["count"]:,} commands over the 16 board scenarios, 5 ms bins, 40-180 ms shown.',
    )
    fig.subplots_adjust(left=0.03, right=0.97, top=0.77, bottom=0.14)
    ax.bar([b + 2.5 for b, _ in bins], [n for _, n in bins], width=4.4, color=c['blue'])
    top = max(n for _, n in bins)
    for value, label in ((d['median'], 'median'), (d['p95'], '95th percentile')):
        ax.axvline(value, color=c['ink2'], lw=1, ls=(0, (4, 3)))
        ax.text(value + 1.5, top * 0.97, f'{label} {value:.0f} ms', color=c['ink'], fontsize=10, va='top')
    ax.set_yticks([])
    ax.set_xlabel('milliseconds', color=c['ink2'])
    save(fig, 'latency_hist', mode)


def drive(c, mode):
    rows = json.load(open(ROOT / 'benchmarks/data/route_drive_2026-12-10.json'))['rows']
    fig, ax = figure(
        c,
        9,
        3.6,
        'One drive: four junctions to a destination',
        'Speed of the car on the board. The band underneath is the signal the board saw as it approached each junction.',
    )
    fig.subplots_adjust(left=0.085, right=0.98, top=0.77, bottom=0.13)
    t = [r[0] for r in rows]
    ax.plot(t, [r[1] for r in rows], color=c['blue'], lw=2)
    for a, b in zip(rows, rows[1:]):
        if a[2] in ('red', 'amber', 'green'):
            ax.axvspan(a[0], b[0], ymin=0.0, ymax=0.07, color=c[a[2]], lw=0)
    ax.set_ylim(-2.4, 24)
    ax.set_xlim(0, 142)  # arrived at 135 s
    ax.set_yticks([0, 10, 20], ['0', '10', '20 km/h'])
    ax.grid(axis='y', color=c['grid'], lw=0.8)
    ax.set_xlabel('seconds    (band: red, amber or green)', color=c['ink2'])
    save(fig, 'drive_timeline', mode)


if __name__ == '__main__':
    for mode, c in THEMES.items():
        for chart in (lane_iou, pipeline, latency_hist, drive):
            chart(c, mode)
    print('charts written to', OUT)
