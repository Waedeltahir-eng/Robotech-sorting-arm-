"""
offline_test.py - accuracy test of the detector WITHOUT Gazebo.

Draws many overhead images (start layout + random layouts, two lighting levels, the arm in view)
and compares what the detector finds with the true positions.

Run:  python3 tests/offline_test.py            (from the vision folder)
      python3 tests/offline_test.py --save     (also saves example images in tests/out/)
"""
import math
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)
from detector import Detector, draw, BINS          # noqa: E402
from render_scene import Scene, START              # noqa: E402

CATEGORY = {n: ('book' if n.startswith('book') else 'toy') for n in START}
BOXES = ('red_cube', 'book_yellow', 'book_green', 'book_purple', 'toy_car')


def random_layout(rng):
    """All 7 items at random places the arm can reach, not inside a bin, not touching."""
    while True:
        placed = {}
        for name in START:
            for _ in range(200):
                r, a = rng.uniform(0.22, 0.43), rng.uniform(-math.pi, math.pi)
                x, y = r * math.cos(a), r * math.sin(a)
                if any(abs(x - bx) < 0.14 and abs(y - by) < 0.14 for bx, by in BINS.values()):
                    continue
                if any(math.hypot(x - px, y - py) < 0.10 for px, py, _ in placed.values()):
                    continue
                placed[name] = (x, y, rng.uniform(-math.pi, math.pi))
                break
        if len(placed) == len(START):
            return placed


def yaw_err(a, b):
    d = (a - b) % math.pi
    return min(d, math.pi - d)


def run_case(layout, gain, arm_tool, seed, in_bins=None):
    s = Scene(top_gain=gain, side_gain=0.78 if gain > 1.1 else 0.62, seed=seed)
    s.add_bins()
    for n, (x, y, yaw) in layout.items():
        s.add_item(n, x, y, yaw, z0=0.004 if in_bins and n in in_bins else 0.0)
    s.add_arm(arm_tool)
    img = s.render()
    return img, Detector().detect(img)


def score(layout, dets, stats):
    by_name = {d['name']: d for d in dets}
    for n, (x, y, yaw) in layout.items():
        stats['total'] += 1
        d = by_name.get(n)
        if d is None:
            # under the arm (arm waits at x 0..0.32 m, y = 0): the camera cannot see it
            if -0.02 < x < 0.36 and abs(y) < 0.06:
                stats['hidden'] += 1
            else:
                stats['missed'].append(n)
            continue
        stats['found'] += 1
        stats['cat_ok'] += d['category'] == CATEGORY[n]
        e = math.hypot(d['x'] - x, d['y'] - y)
        stats['err'].append(e)
        if n in BOXES and n != 'red_cube':          # a cube looks the same every 90 deg
            stats['yaw'].append(yaw_err(d['yaw'], yaw))
    stats['false'] += sum(1 for d in dets if d['name'] not in layout)


def main():
    save = '--save' in sys.argv
    out = os.path.join(HERE, 'out')
    if save:
        os.makedirs(out, exist_ok=True)
    rng = np.random.default_rng(7)
    stats = dict(total=0, hidden=0, found=0, cat_ok=0, false=0, err=[], yaw=[], missed=[])

    cases = [('start', START, 1.27), ('start_plain_light', START, 1.0)]
    for i in range(60):
        cases.append(('random_%02d' % i, random_layout(rng), 1.27 if i % 2 == 0 else 1.0))

    for k, (name, layout, gain) in enumerate(cases):
        img, dets = run_case(layout, gain, (0.30, 0.0, 0.20), seed=k)
        score(layout, dets, stats)
        if save and k < 6:
            cv2.imwrite(os.path.join(out, name + '.png'), draw(img, dets))

    # items already sorted into the bins: vision must say which bin they are in
    sorted_layout = {'red_cube': (-0.059, 0.335, 0.0), 'book_green': (-0.26, 0.219, 0.5),
                     'teddy_bear': (-0.34, 0.0, 0.0)}
    img, dets = run_case(sorted_layout, 1.27, (0.30, 0.0, 0.20), seed=99, in_bins=sorted_layout)
    bins_ok = {d['name']: d['location'] for d in dets}
    if save:
        cv2.imwrite(os.path.join(out, 'items_in_bins.png'), draw(img, dets))

    err = np.array(stats['err']) * 1000
    yaw = np.degrees(stats['yaw'])
    print('images tested        : %d (start layout + 60 random layouts, 2 light levels, arm in view)' % len(cases))
    visible = stats['total'] - stats['hidden']
    print('items found          : %d / %d visible items (%.1f %%), %d more were hidden under the arm'
          % (stats['found'], visible, 100 * stats['found'] / visible, stats['hidden']))
    print('book / toy correct   : %d / %d  (%.1f %%)' % (stats['cat_ok'], stats['found'], 100 * stats['cat_ok'] / max(1, stats['found'])))
    print('false detections     : %d' % stats['false'])
    print('position error (mm)  : mean %.1f   95%% %.1f   max %.1f' % (err.mean(), np.percentile(err, 95), err.max()))
    print('rotation error (deg) : mean %.1f   max %.1f   (boxes only)' % (yaw.mean(), yaw.max()))
    if stats['missed']:
        print('missed items         :', ', '.join(sorted(set(stats['missed']))), '(%d times)' % len(stats['missed']))
    print('items in bins        :', bins_ok, '(expected red_cube=bin_1, book_green=bin_2, teddy_bear=bin_3)')


if __name__ == '__main__':
    main()
