"""Which traffic light heads are OURS: the map lists the heads at the junction (where they stand relative to the stop line, and whether
they are for our approach), the car works out where each must appear in the picture and gives every detection to the NEAREST map
head: it counts as ours only if that head is one of ours. Pure (no ROS).

The car's own pose is only known to about a metre (a lane fit at the stop line), which moves a head 50 px or more in the picture:
so the choice is the nearest head, not a small window around where ours should be. Other approaches' heads are in the map for that.

Map entry text: "ahead,left,height[,mine]/ahead,left,height[,mine]/..." in metres (';' also separates; '/' survives the shell):
ahead = past the stop line, left = left of the lane the route uses (right is negative), height above the road, mine = 1 (default) for
a head of our approach, 0 for another approach's. A head is 0.3 m wide and 0.8 m tall (three lamps in a column).
Without an entry the car falls back to junction_vision.straight_signal (all upright heads must agree)."""

import math
import re

from car import CAM_FORWARD_M, CAM_HEIGHT_M, CAM_LEFT_M

HEAD_W_M, HEAD_H_M = 0.3, 0.8
RADIUS_PX = 90  # a detection further than this from the nearest head is not ours, and nearer than this by the head's own size (below)
RADIUS_MIN_PX, REACH_HEADS = (
    20,
    2.0,
)  # a pose error of 1 m moves a head by about 1.25 of its own heights: a lamp further than 2 heights is another one's
TINY_SHARE = 0.25  # a blob smaller than this share of the head's size is a far lamp unless it lies on the head: its reach is one size, not two


def parse(text):
    """'a,l,h[,mine]/...' -> [(ahead, left, height, mine)]; '' or 'none' -> []."""
    if not text or text.strip().lower() == 'none':
        return []
    out = []
    for part in re.split('[;/]', text):
        if part.strip():
            v = [float(x) for x in part.split(',')]
            out.append((v[0], v[1], v[2], bool(v[3]) if len(v) > 3 else True))
    return out


def expected(heads, line_x, fit, fx, fy, cx, cy):
    """-> [(u, v, w, h, mine)] in the image: centre and size of each map head. line_x: the stop line ahead of the rear axle (m);
    fit: the lane (c0, c1, c2, half) the car stands in, y(x) = c0 + c1 x + c2 x^2."""
    c0, c1, c2 = fit[0], fit[1], fit[2]
    yaw = math.atan(c1 + 2 * c2 * line_x)
    line_y = c0 + c1 * line_x + c2 * line_x**2
    out = []
    for ahead, left, height, mine in heads:
        x = line_x + ahead * math.cos(yaw) - left * math.sin(yaw)
        y = line_y + ahead * math.sin(yaw) + left * math.cos(yaw)
        z = x - CAM_FORWARD_M
        if z < 1.0:
            continue  # beside or behind the camera
        out.append(
            (
                cx - fx * (y - CAM_LEFT_M) / z,
                cy - fy * (height - CAM_HEIGHT_M) / z,
                fx * HEAD_W_M / z,
                fy * HEAD_H_M / z,
                mine,
            )
        )
    return out


def ours(heads, wanted):
    """heads: [((x, y, w, h), colour)] detected; wanted: expected(). -> the colour the heads of ours agree on, 0 if none is
    readable or they disagree. A detection is ours if the nearest map head (in the picture) is one of ours, within REACH_HEADS of its own size (at most RADIUS_PX)."""
    colours = set()
    for (x, y, w, h), colour in heads:
        u, v = x + w / 2, y + h / 2
        nearest = min(((math.hypot(u - e[0], v - e[1]), e) for e in wanted), key=lambda c: c[0], default=None)
        if nearest is None or not nearest[1][4] or not colour:
            continue
        size = max(nearest[1][2], nearest[1][3])
        reach = 1.0 if max(w, h) < TINY_SHARE * size else REACH_HEADS
        if nearest[0] <= min(RADIUS_PX, max(RADIUS_MIN_PX, reach * size)):
            colours.add(colour)
    return colours.pop() if len(colours) == 1 else 0
