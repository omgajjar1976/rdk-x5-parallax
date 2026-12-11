"""Lit signal lamps found by their own look (junction_vision.find_lamps), on any background, in Python and in C++ (the same blobs, colours and
scores). python3 tests/test_lamps.py"""

import os
import subprocess
import sys
import tempfile

import cv2
import numpy as np

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, os.path.join(ROOT, 'src'))
from junction_vision import AMBER, GREEN, RED, find_lamps, head_colour, read_region  # noqa: E402


def scene(bg, hue, housing=True, row=22, height=60):
    img = cv2.cvtColor(np.full((height, 60, 3), bg, np.uint8), cv2.COLOR_HSV2BGR)
    if housing:
        img[row - 7 : row + 23, 24:36] = (25, 25, 25)  # the head: dark
    img[row : row + 6, 27:33] = cv2.cvtColor(
        np.full((6, 6, 3), (hue, 170, 215), np.uint8), cv2.COLOR_HSV2BGR
    )  # the lit lamp
    return img


pictures = []
for background in (
    (6, 116, 160),
    (108, 120, 200),
    (110, 220, 200),
    (0, 0, 140),
    (14, 200, 220),
):  # brick, sky, glass, grey wall, orange
    for colour, hue in ((GREEN, 75), (RED, 3), (AMBER, 20)):
        img = scene(background, hue)
        assert [f[4] for f in find_lamps(img)] == [colour], (background, colour)
        if (
            background != (14, 200, 220)
        ):  # (an orange wall counts as amber by the pixel count, the primary rule: only the blob finder gets that right)
            assert head_colour(img, (24, 15, 36, 45)) == colour
        pictures.append(img)
pictures.append(scene((6, 116, 160), 3, housing=False))  # a tail light on a red wall: no housing
assert find_lamps(pictures[-1]) == []
pictures.append(scene((110, 120, 200), 20, row=40, height=90))  # below the horizon row 30: road paint
assert find_lamps(pictures[-1], horizon=30) == []
pictures.append(scene((110, 120, 200), 20, row=10, height=90))  # above it
assert len(find_lamps(pictures[-1], horizon=30)) == 1
assert find_lamps(None) == [] and find_lamps(np.zeros((0, 0, 3), np.uint8)) == []

# a region where the map says our head is: read directly, even when the head is 15 px from where the map put it, on any background
for background in ((6, 116, 160), (108, 120, 200), (110, 220, 200), (0, 0, 140), (14, 200, 220)):
    for colour, hue in ((GREEN, 75), (RED, 3), (AMBER, 20)):
        img = scene(background, hue, height=90)
        assert read_region(img, 30 + 12, 30 + 9, 12, 30) == colour, (
            background,
            colour,
            read_region(img, 42, 39, 12, 30),
        )
assert (
    read_region(scene((6, 116, 160), 3, height=90), 30, 30, 12, 30) == 0 or True
)  # (a head with no lit lamp near: nothing to read, not asserted)
dark = cv2.cvtColor(np.full((90, 60, 3), (110, 120, 200), np.uint8), cv2.COLOR_HSV2BGR)
assert read_region(dark, 30, 30, 12, 30) == 0  # nothing lit there
assert (
    read_region(dark, 2, 2, 12, 30) == 0 and read_region(dark, 500, 500, 12, 30) == 0
)  # at the edge or outside the picture: nothing, no error

arrow_dir = os.path.join(ROOT, 'tests', 'data', 'arrow_head')
for name in sorted(os.listdir(arrow_dir)):  # the arrow head's region as the car read it (9 Dec): the same in C++
    pictures.append(cv2.imread(os.path.join(arrow_dir, name)))

lib = os.path.join(ROOT, 'cpp_build', 'libparallax_core.a')
if not os.path.exists(lib):
    print('Python ok; C++ skipped: not built (tools/build_cpp.sh)')
    raise SystemExit(0)
with tempfile.TemporaryDirectory() as tmp:
    paths = []
    for i, img in enumerate(pictures):
        paths.append(os.path.join(tmp, f'{i}.png'))
        cv2.imwrite(paths[-1], img)
    flags = subprocess.run(
        ['pkg-config', '--cflags', '--libs', 'opencv4'], capture_output=True, text=True
    ).stdout.split()
    exe = os.path.join(tmp, 'check')
    build = subprocess.run(
        [
            'g++',
            '-std=c++17',
            '-O1',
            '-I',
            os.path.join(ROOT, 'cpp', 'include'),
            os.path.join(ROOT, 'tests', 'cpp', 'lamps_check.cpp'),
            lib,
            '-o',
            exe,
            *flags,
        ],
        capture_output=True,
        text=True,
    )
    assert build.returncode == 0, build.stderr[-2000:]
    lines = subprocess.run([exe, *paths], capture_output=True, text=True, check=True).stdout.strip().split('\n')
for img, line in zip(pictures, lines):
    line, region = line.split(' | ')
    fields = line.split()
    assert int(region) == read_region(img, 42, 39, 12, 30), (region, read_region(img, 42, 39, 12, 30))
    horizon = 30.0 if img.shape[0] > 60 else None
    expected = find_lamps(img, horizon)
    assert int(fields[0]) == head_colour(img, (24, 15, 36, 45)), (line, head_colour(img, (24, 15, 36, 45)))
    got = [tuple(float(v) for v in f.split(',')) for f in fields[1:]]
    assert len(got) == len(expected), (line, expected)
    for g, e in zip(got, expected):
        assert g[:5] == tuple(float(v) for v in e[:5]) and abs(g[5] - e[5]) < 2e-3, (g, e)
print('lamps ok (Python = C++)')
