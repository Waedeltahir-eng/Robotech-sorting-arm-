"""
detector.py - Camera recognition of books and toys (RoboTech, Vision / Recognition part)

Pure OpenCV, no ROS here, so it can be tested on saved images.
vision_node.py wraps it for ROS 2.

How it works (one frame):
  1. Keep only the table area of the overhead image (the floor and scenery are ignored).
  2. Make one color mask per color family (red, blue, green, purple, yellow, brown).
  3. Each blob in a mask is measured in METERS (the camera height is known):
     size, how rectangular / round it is, and what is inside it (a light label or a dark roof).
  4. Recognition:  BOOK = flat rectangle about 7 x 5 cm with a light title label on the cover.
                   TOY  = cube, cylinder, teddy bear, toy car (shape decides which).
  5. Pixel position -> position in the arm frame (base_link, meters) + rotation (yaw).

Frames (from the environment README):
  overhead camera at world (0, 0, 1.8) looking down, arm base at world (0, 0, 0.40).
  x = (cy - v) * d / fy      y = (cx - u) * d / fx      d = 1.8 - height of the surface
"""
import json
import math
import os

import cv2
import numpy as np

# ---------------------------------------------------------------- scene constants
CAM_Z = 1.80            # camera height (world)
TABLE_Z = 0.40          # table top (world) = arm base height
TABLE_HALF = 0.47       # table is 1 x 1 m, keep a small margin
FX = FY = 585.7         # default intrinsics (replaced by /camera_info when available)
CX, CY = 320.0, 240.0

# order bins (centers, base frame) - fixed parts of the work cell, like a map
BINS = {1: (-0.059, 0.335), 2: (-0.260, 0.219), 3: (-0.340, 0.000)}
BIN_HALF = 0.08

# Known object types: top height above the table (for the pixel->meter scale),
# pick height (center of the item, what the arm needs) and nominal size.
TYPES = {
    'cube':     dict(category='toy',  top=0.050, height=0.050, pick_z=0.025, shape='box'),
    'cylinder': dict(category='toy',  top=0.070, height=0.070, pick_z=0.035, shape='round'),
    'teddy':    dict(category='toy',  top=0.060, height=0.090, pick_z=0.030, shape='round'),
    'car':      dict(category='toy',  top=0.031, height=0.031, pick_z=0.015, shape='box'),
    'book':     dict(category='book', top=0.030, height=0.030, pick_z=0.015, shape='box'),
}

# ---------------------------------------------------------------- color ranges (OpenCV HSV, H 0..180)
# Defaults work for Gazebo lighting; calibrate_colors.py can overwrite them (vision_colors.json).
DEFAULT_COLORS = {
    #           (H_low, H_high), (S_low, S_high), (V_low, V_high)
    'red':    [[[0, 8], [120, 255], [70, 255]], [[172, 180], [120, 255], [70, 255]]],
    'blue':   [[[104, 132], [120, 255], [50, 255]]],
    'green':  [[[52, 82], [90, 255], [50, 255]]],
    'purple': [[[132, 162], [70, 255], [50, 255]]],
    'yellow': [[[21, 36], [120, 255], [110, 255]]],      # yellow book AND toy car (shape separates them)
    'brown':  [[[7, 21], [70, 205], [70, 255]]],          # teddy bear (the orange arm is more saturated)
}
# the orange robot arm itself: never an item, but tells us when an item is partly covered
ARM_COLOR = [[[8, 20], [206, 255], [140, 255]]]

COLOR_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'vision_colors.json')


def load_colors(path=COLOR_FILE):
    colors = {k: [list(map(list, r)) for r in v] for k, v in DEFAULT_COLORS.items()}
    if os.path.exists(path):
        try:
            with open(path) as f:
                colors.update(json.load(f))
        except (OSError, ValueError):
            pass
    return colors


# ---------------------------------------------------------------- geometry helpers
class Camera:
    def __init__(self, fx=FX, fy=FY, cx=CX, cy=CY):
        self.fx, self.fy, self.cx, self.cy = fx, fy, cx, cy

    def depth(self, top_above_table):
        return CAM_Z - (TABLE_Z + top_above_table)

    def to_base(self, u, v, top_above_table):
        """Pixel -> (x, y) in base_link for a surface at that height above the table."""
        d = self.depth(top_above_table)
        return (self.cy - v) * d / self.fy, (self.cx - u) * d / self.fx

    def to_pixel(self, x, y, top_above_table):
        d = self.depth(top_above_table)
        return self.cx - y * self.fx / d, self.cy - x * self.fy / d

    def m_per_px(self, top_above_table):
        return self.depth(top_above_table) / self.fx

    def table_roi(self, shape):
        h, w = shape[:2]
        roi = np.zeros((h, w), np.uint8)
        pts = [self.to_pixel(sx * TABLE_HALF, sy * TABLE_HALF, 0.0)
               for sx, sy in ((1, 1), (1, -1), (-1, -1), (-1, 1))]
        cv2.fillPoly(roi, [np.array(pts, np.int32)], 255)
        return roi


def bin_of(x, y):
    for k, (bx, by) in BINS.items():
        if abs(x - bx) <= BIN_HALF and abs(y - by) <= BIN_HALF:
            return 'bin_%d' % k
    return 'table'


def image_yaw(rect):
    """Yaw of the LONG side of an OpenCV minAreaRect, in the base frame, in (-pi/2, pi/2]."""
    (_, _), (w, h), ang = rect
    a = math.radians(ang)
    du, dv = math.cos(a), math.sin(a)          # direction of side 'w' in the image
    if h > w:
        du, dv = -dv, du                       # long side is 'h'
    yaw = math.atan2(-du, -dv)                 # image right = -y, image down = -x
    while yaw <= -math.pi / 2:
        yaw += math.pi
    while yaw > math.pi / 2:
        yaw -= math.pi
    return yaw


# ---------------------------------------------------------------- the detector
class Detector:
    def __init__(self, camera=None, colors=None):
        self.cam = camera or Camera()
        self.colors = colors or load_colors()
        self.kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
        self._roi = None

    def mask(self, hsv, color):
        m = np.zeros(hsv.shape[:2], np.uint8)
        for (h, s, v) in self.colors[color]:
            m |= cv2.inRange(hsv, (h[0], s[0], v[0]), (h[1], s[1], v[1]))
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, self.kernel)
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, self.kernel, iterations=2)
        return m & self._roi

    def detect(self, bgr):
        if self._roi is None or self._roi.shape != bgr.shape[:2]:
            self._roi = self.cam.table_roi(bgr.shape)
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        arm = np.zeros(hsv.shape[:2], np.uint8)
        for (h, s, v) in self.colors.get('arm', ARM_COLOR):
            arm |= cv2.inRange(hsv, (h[0], s[0], v[0]), (h[1], s[1], v[1]))
        arm = cv2.morphologyEx(arm, cv2.MORPH_OPEN, self.kernel)
        n, lab, st, _ = cv2.connectedComponentsWithStats(arm)
        arm = np.isin(lab, [i for i in range(1, n) if st[i, cv2.CC_STAT_AREA] > 300]).astype(np.uint8) * 255
        self._arm_core = arm
        self._arm_near = cv2.dilate(arm, self.kernel, iterations=3)       # only big orange parts = the arm
        found = []
        for color in self.colors:
            if color == 'arm':
                continue
            m = self.mask(hsv, color) & cv2.bitwise_not(self._arm_core)   # the arm is never an item
            contours, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for c in contours:
                if cv2.contourArea(c) < 40:          # noise
                    continue
                det = self.classify(c, color, hsv, m)
                if det is not None:
                    found.append(det)
        return self.name_items(found)

    # ---- measure one blob and decide what it is
    def classify(self, contour, color, hsv, color_mask):
        filled = np.zeros(color_mask.shape, np.uint8)
        # all items are (almost) convex from above, so the convex hull gives the full outline even
        # when a label splits the color into a ring, or the arm covers a small part of the item
        hull = cv2.convexHull(contour)
        cv2.drawContours(filled, [hull], -1, 255, -1)
        area_px = float(cv2.countNonZero(filled))
        rect = cv2.minAreaRect(hull)
        (rw, rh) = rect[1]
        long_px, short_px = max(rw, rh), max(1.0, min(rw, rh))
        rect_fill = area_px / max(1.0, rw * rh)                    # 1.0 = perfect rectangle
        perim = cv2.arcLength(hull, True)
        circ = 4 * math.pi * area_px / max(1.0, perim * perim)     # 1.0 = perfect circle

        # what is inside the outline but NOT the main color (label on a book, roof of a car)
        inner = cv2.erode(filled, self.kernel, iterations=2) & cv2.bitwise_not(color_mask)
        inner_frac = cv2.countNonZero(inner) / max(1.0, area_px)
        inner_v = float(cv2.mean(hsv[:, :, 2], inner)[0]) if inner_frac > 0.02 else 0.0
        inner_s = float(cv2.mean(hsv[:, :, 1], inner)[0]) if inner_frac > 0.02 else 255.0
        light_label = inner_frac > 0.08 and inner_v > 150 and inner_s < 110
        dark_patch = inner_frac > 0.08 and inner_v < 110

        # is the arm touching this item? then part of it may be hidden
        edge = cv2.dilate(filled, self.kernel, iterations=1) & cv2.bitwise_not(filled)
        touch = cv2.countNonZero(edge & self._arm_near) / max(1.0, cv2.countNonZero(edge))
        occluded = touch > 0.04

        def size_m(kind):
            s = self.cam.m_per_px(TYPES[kind]['top'])
            return long_px * s, short_px * s, area_px * s * s

        kind, score = None, 0.0
        if color in ('green', 'purple', 'yellow', 'red', 'blue'):
            L, W, A = size_m('book')
            ratio = L / max(W, 1e-6)
            is_book_shape = 0.055 < L < 0.090 and 0.040 < W < 0.062 and 1.15 < ratio < 1.85 and rect_fill > 0.75
            if is_book_shape and (light_label or color in ('green', 'purple')):
                kind = 'book'
                score = 0.6 + 0.2 * light_label + 0.2 * min(rect_fill, 1.0)
        if kind is None and color == 'yellow':
            L, W, A = size_m('car')
            # yellow like the yellow book, but narrower and with NO light title label on top
            # (if the arm covers part of it, the label may be hidden: do not guess)
            if 0.055 < L < 0.095 and 0.026 < W < 0.052 and not light_label and not occluded:
                kind, score = 'car', 0.7 + 0.3 * (W < 0.045)
        if kind is None and color == 'red':
            L, W, A = size_m('cube')
            # far from the image center the side of the cube is also visible, so allow a longer blob
            if 0.038 < L < 0.080 and 0.038 < W < 0.072 and W / L > 0.62 and rect_fill > 0.7:
                kind, score = 'cube', 0.7 + 0.3 * rect_fill
        if kind is None and color == 'blue':
            L, W, A = size_m('cylinder')
            if 0.038 < L < 0.085 and 0.038 < W < 0.062 and W / L > 0.58 and circ > 0.6:
                kind, score = 'cylinder', 0.7 + 0.3 * min(circ, 1.0)
        if kind is None and color == 'brown':
            L, W, A = size_m('teddy')
            if 0.035 < L < 0.11 and 0.0012 < A < 0.0075 and W / L > 0.45:
                kind, score = 'teddy', 0.6 + 0.4 * min(W / L, 1.0)
        if kind is None:
            return None

        t = TYPES[kind]
        m = cv2.moments(filled, binaryImage=True)
        u, v = m['m10'] / m['m00'], m['m01'] / m['m00']
        x, y = self.cam.to_base(u, v, t['top'])
        # perspective: the camera also sees the inner side of tall items, which pulls the blob
        # center toward the image center. Push it back out a little (measured k = 0.42).
        f = 1.0 + 0.42 * t['height'] / self.cam.depth(t['top'])
        x, y = x * f, y * f
        L, W, _ = size_m(kind)
        yaw = image_yaw(rect) if t['shape'] == 'box' else 0.0
        return dict(kind=kind, color=color, category=t['category'], shape=t['shape'],
                    x=round(x, 4), y=round(y, 4), z=t['pick_z'], yaw=round(yaw, 3),
                    length=round(L, 4), width=round(W, 4), score=round(min(score, 1.0) * (0.7 if occluded else 1.0), 2),
                    occluded=occluded,
                    location=bin_of(x, y), pixel=(int(u), int(v)), box=cv2.boxPoints(rect).astype(int).tolist())

    @staticmethod
    def name_items(found):
        """Give each detection a readable name, e.g. book_green, red_cube, teddy_bear."""
        base = {'cube': '{color}_cube', 'cylinder': '{color}_cylinder', 'teddy': 'teddy_bear',
                'car': 'toy_car', 'book': 'book_{color}'}
        found.sort(key=lambda d: -d['score'])
        # an item cut in two by the arm gives two small blobs of the same kind: keep the better one
        kept = []
        for d in found:
            if any(k['kind'] == d['kind'] and k['color'] == d['color'] and
                   math.hypot(k['x'] - d['x'], k['y'] - d['y']) < 0.07 for k in kept):
                continue
            kept.append(d)
        found[:] = kept
        used = {}
        for d in found:
            n = base[d['kind']].format(color=d['color'])
            used[n] = used.get(n, 0) + 1
            d['name'] = n if used[n] == 1 else '%s_%d' % (n, used[n])
        return found


# ---------------------------------------------------------------- drawing (debug image for the demo)
def draw(bgr, detections):
    out = bgr.copy()
    for d in detections:
        col = (60, 200, 60) if d['category'] == 'book' else (255, 140, 0)
        cv2.polylines(out, [np.array(d['box'], np.int32)], True, col, 2)
        u, v = d['pixel']
        cv2.circle(out, (u, v), 3, (0, 0, 255), -1)
        label = '%s %s %d%%' % (d['category'].upper(), d['name'], int(d['score'] * 100))
        pos = '(%.2f, %.2f)' % (d['x'], d['y'])
        for i, txt in enumerate((label, pos)):
            org = (max(2, u - 60), max(12, v - 28 + 13 * i))
            cv2.putText(out, txt, org, cv2.FONT_HERSHEY_SIMPLEX, 0.38, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(out, txt, org, cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 255, 255), 1, cv2.LINE_AA)
    books = sum(d['category'] == 'book' for d in detections)
    cv2.putText(out, 'books: %d  toys: %d' % (books, len(detections) - books), (8, 20),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2, cv2.LINE_AA)
    return out


if __name__ == '__main__':
    import sys
    img = cv2.imread(sys.argv[1])
    dets = Detector().detect(img)
    for d in dets:
        print('%-15s %-5s x=%.3f y=%.3f yaw=%.2f  %s  score=%.2f' % (
            d['name'], d['category'], d['x'], d['y'], d['yaw'], d['location'], d['score']))
    if len(sys.argv) > 2:
        cv2.imwrite(sys.argv[2], draw(img, dets))
