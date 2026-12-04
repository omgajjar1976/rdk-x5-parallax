"""Look of the dashboard: theme and the few drawing pieces it is made of (cards, tiles, charts, text). No ROS.
Shapes are drawn with OpenCV as they come; text is queued and drawn once at the end with TrueType fonts through Pillow.
All colours are BGR (the canvas is an OpenCV image; Pillow only ever sees the same bytes)."""
import functools
import os

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont


def hexc(h):
    return (int(h[4:6], 16), int(h[2:4], 16), int(h[0:2], 16))


BG, CARD, CARD2, LINE = hexc('0b0e13'), hexc('141922'), hexc('1b212d'), hexc('273040')
INK, DIM, FAINT = hexc('eef1f6'), hexc('98a2b5'), hexc('5b6579')
ACC, GREEN, RED, AMBER = hexc('ff7a3d'), hexc('3ddc97'), hexc('ff5c6c'), hexc('ffc857')
BLUE, VIOLET, BLACK = hexc('5aa9ff'), hexc('c792ff'), hexc('0b0e13')

ROBOTO = '/usr/share/fonts/truetype/roboto/unhinted/RobotoTTF/Roboto-%s.ttf'
DEJAVU = '/usr/share/fonts/truetype/dejavu/DejaVuSans%s.ttf'
WEIGHTS = {'r': ('Regular', ''), 'm': ('Medium', ''), 'b': ('Bold', '-Bold')}


@functools.lru_cache(maxsize=64)
def font(size, weight='r'):
    roboto, dejavu = WEIGHTS[weight]
    for path in (ROBOTO % roboto, DEJAVU % dejavu):
        if os.path.exists(path):
            return ImageFont.truetype(path, size)
    return ImageFont.load_default(size)


class Canvas:
    def __init__(self, w=1920, h=1080):
        self.img = np.full((h, w, 3), BG, np.uint8)
        self.texts = []

    def text(self, x, y, s, size=15, color=INK, weight='r', anchor='ls'):
        self.texts.append(((int(x), int(y)), str(s), font(size, weight), color, anchor))

    @staticmethod
    def width(s, size=15, weight='r'):
        return font(size, weight).getlength(str(s))

    def rect(self, x, y, w, h, color, r=10):
        x, y, w, h = int(x), int(y), int(w), int(h)
        r = max(0, min(r, w // 2, h // 2))
        cv2.rectangle(self.img, (x + r, y), (x + w - r - 1, y + h - 1), color, -1)
        cv2.rectangle(self.img, (x, y + r), (x + w - 1, y + h - r - 1), color, -1)
        if r:
            for cx, cy in ((x + r, y + r), (x + w - r - 1, y + r), (x + r, y + h - r - 1), (x + w - r - 1, y + h - r - 1)):
                cv2.circle(self.img, (cx, cy), r, color, -1, cv2.LINE_AA)

    def pill(self, x, y, s, color, ink=BLACK, size=15, h=28):
        """Rounded label; x is its left edge, y its middle. -> its width."""
        w = int(self.width(s, size, 'b')) + 24
        self.rect(x, y - h // 2, w, h, color, h // 2)
        self.text(x + w / 2, y, s, size, ink, 'b', 'mm')
        return w

    def card(self, x, y, w, h, title, note='', note_color=DIM):
        """-> the area under the title: (x, y, w, h)."""
        self.rect(x, y, w, h, CARD, 12)
        self.rect(x + 14, y + 12, 3, 14, ACC, 1)
        self.text(x + 24, y + 24, title.upper(), 13, INK, 'b')
        if note:
            self.text(x + w - 14, y + 24, note, 13, note_color, 'r', 'rs')
        return x + 10, y + 36, w - 20, h - 46

    def image(self, bgr, x, y, w, h, empty='waiting'):
        """Fit `bgr` into the box, aspect kept. -> (scale, left, top), or None when there is no image."""
        self.rect(x, y, w, h, BLACK, 6)
        if bgr is None:
            self.text(x + w / 2, y + h / 2, empty, 14, FAINT, 'r', 'mm')
            return None
        s = min(w / bgr.shape[1], h / bgr.shape[0])
        r = cv2.resize(bgr, (int(bgr.shape[1] * s), int(bgr.shape[0] * s)), interpolation=cv2.INTER_AREA if s < 1 else cv2.INTER_LINEAR)
        x0, y0 = x + (w - r.shape[1]) // 2, y + (h - r.shape[0]) // 2
        self.img[y0:y0 + r.shape[0], x0:x0 + r.shape[1]] = r
        return s, x0, y0

    def tile(self, x, y, w, h, label, value, unit='', sub='', color=INK):
        self.rect(x, y, w, h, CARD, 12)
        self.text(x + 18, y + 26, label.upper(), 12, DIM, 'm')
        self.text(x + 18, y + 65, value, 38, color, 'b')
        if unit:
            self.text(x + 24 + self.width(value, 38, 'b'), y + 65, unit, 17, DIM, 'm')
        if sub:
            self.text(x + w - 16, y + 26, sub, 12, FAINT, 'r', 'rs')

    def chart(self, x, y, w, h, series, now, keep_s, floor=10):
        """series: [(label, colour, [(wall time, value)])]. The first one is filled. The y axis fits the data."""
        seen = [v for _, _, pts in series for t, v in pts if now - t <= keep_s]
        top = max(floor, float(np.percentile(seen, 98)) if seen else 0) * 1.15     # a lone spike is clipped, not the scale
        step = next(s for s in (1, 2, 5, 10, 25, 50, 100, 250, 500, 1000, 5000) if top / s <= 4)
        top = step * int(np.ceil(top / step))
        lx = x
        for label, col, pts in series:
            self.rect(lx, y + 4, 10, 10, col, 3)
            last = f' {pts[-1][1]:.0f}' if pts else ''
            self.text(lx + 15, y + 13, label + last, 13, DIM, 'm')
            lx += 30 + self.width(label + last, 13, 'm')
        px0, py0, py1 = x + 34, y + 24, y + h - 4
        for k in range(0, int(top / step) + 1):
            gy = int(py1 - (py1 - py0) * k * step / top)
            cv2.line(self.img, (px0, gy), (x + w, gy), LINE, 1)
            self.text(px0 - 8, gy, f'{k * step:g}', 11, FAINT, 'r', 'rm')
        for i, (_, col, pts) in enumerate(series):
            p = [(int(x + w - (x + w - px0) * (now - t) / keep_s), int(py1 - (py1 - py0) * max(0.0, min(v, top)) / top))
                 for t, v in pts if 0 <= now - t <= keep_s]
            if len(p) < 2:
                continue
            if i == 0:
                roi = self.img[py0:py1 + 1, px0:x + w + 1]          # a view: only the plot area is copied and blended
                shade = roi.copy()
                cv2.fillPoly(shade, [np.array([(p[0][0], py1)] + p + [(p[-1][0], py1)], np.int32) - (px0, py0)], col)
                cv2.addWeighted(shade, 0.18, roi, 0.82, 0, dst=roi)
            cv2.polylines(self.img, [np.array(p, np.int32)], False, col, 2, cv2.LINE_AA)

    def finish(self):
        pil = Image.fromarray(self.img)
        d = ImageDraw.Draw(pil)
        for xy, s, f, color, anchor in self.texts:
            d.text(xy, s, font=f, fill=color, anchor=anchor)
        return np.array(pil)
