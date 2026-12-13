#!/usr/bin/env python3
"""
calibrate_colors.py - tunes the color ranges to YOUR Gazebo (run once, takes a few seconds).

Use it right after starting the world, with all items still at their start places
(if they moved: click the Gazebo window and press Ctrl+Shift+R).

It takes one camera image, reads the real color of each item at its known start place,
writes vision_colors.json next to detector.py (vision_node.py loads it at start),
then runs the detector on the same image and saves:
    calib_frame.png      the raw camera image
    calib_result.png     the same image with what the detector found
Run:  python3 calibrate_colors.py
"""
import json
import math
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from detector import COLOR_FILE, Camera, Detector, draw, load_colors   # noqa: E402

# start places from the world file: name -> (x, y, yaw, color family, sample point in item frame, height of that point)
START = {
    'red_cube':      (0.30, 0.10, 0.0, 'red', (0.0, 0.0), 0.050),
    'blue_cylinder': (0.25, -0.20, 0.0, 'blue', (0.0, 0.0), 0.070),
    'book_yellow':   (0.20, 0.30, 0.3, 'yellow', (0.027, 0.0), 0.030),     # cover, beside the title label
    'book_green':    (0.38, -0.05, -0.4, 'green', (0.027, 0.0), 0.030),
    'book_purple':   (0.10, -0.32, 0.9, 'purple', (0.027, 0.0), 0.030),
    'toy_car':       (-0.05, -0.38, 1.44, 'yellow', (0.024, 0.0), 0.0175),  # front of the car body
    'teddy_bear':    (-0.28, -0.25, 0.7289, 'brown', (0.0, 0.0), 0.087),   # top of the head
}


def grab_frame(timeout=20.0):
    import rclpy
    from cv_bridge import CvBridge
    from sensor_msgs.msg import Image
    rclpy.init()
    node = rclpy.create_node('vision_calibrate')
    box = {}
    node.create_subscription(Image, '/overhead_cam/image/image_raw',
                             lambda m: box.setdefault('img', CvBridge().imgmsg_to_cv2(m, 'bgr8')), 10)
    end = node.get_clock().now().nanoseconds + timeout * 1e9
    while 'img' not in box and node.get_clock().now().nanoseconds < end:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.shutdown()
    if 'img' not in box:
        sys.exit('No image on /overhead_cam/image/image_raw. Is the world running? (wait ~15 s after Gazebo opens)')
    return box['img']


def sample(hsv, cam, x, y, yaw, local, h, r=3):
    lx, ly = local
    px = x + lx * math.cos(yaw) - ly * math.sin(yaw)
    py = y + lx * math.sin(yaw) + ly * math.cos(yaw)
    u, v = cam.to_pixel(px, py, h)
    u, v = int(round(u)), int(round(v))
    patch = hsv[max(0, v - r):v + r + 1, max(0, u - r):u + r + 1].reshape(-1, 3)
    return np.median(patch, axis=0)


def ranges_for(samples, family):
    hs = [s[0] for s in samples]
    s_lo = int(max(60, min(s[1] for s in samples) - 80))
    v_lo = int(max(45, min(s[2] for s in samples) - 90))
    if family == 'red':            # red wraps around H = 0 / 180
        return [[[0, 9], [s_lo, 255], [v_lo, 255]], [[171, 180], [s_lo, 255], [v_lo, 255]]]
    h_lo, h_hi = int(max(0, min(hs) - 6)), int(min(180, max(hs) + 6))
    s_hi = 255
    if family == 'brown':          # teddy: keep the very saturated orange arm out
        s_hi = int(min(255, max(s[1] for s in samples) + 45))
    return [[[h_lo, h_hi], [s_lo, s_hi], [v_lo, 255]]]


def main():
    img = cv2.imread(sys.argv[1]) if len(sys.argv) > 1 else grab_frame()
    cv2.imwrite(os.path.join(HERE, 'calib_frame.png'), img)
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    cam = Camera()

    per_family = {}
    print('measured colors (H 0-180, S, V):')
    for name, (x, y, yaw, fam, local, h) in START.items():
        s = sample(hsv, cam, x, y, yaw, local, h)
        print('  %-14s H=%3d S=%3d V=%3d' % (name, s[0], s[1], s[2]))
        if s[1] < 50 or s[2] < 40:
            print('    !! this does not look like an item color - is %s at its start place?' % name)
            continue
        per_family.setdefault(fam, []).append(s)

    colors = {fam: ranges_for(ss, fam) for fam, ss in per_family.items()}
    with open(COLOR_FILE, 'w') as f:
        json.dump(colors, f, indent=1)
    print('saved', COLOR_FILE)

    dets = Detector(colors=load_colors()).detect(img)
    cv2.imwrite(os.path.join(HERE, 'calib_result.png'), draw(img, dets))
    print('\nfound %d items:' % len(dets))
    for d in dets:
        print('  %-14s %-4s x=%.3f y=%.3f yaw=%5.2f' % (d['name'], d['category'], d['x'], d['y'], d['yaw']))
    missing = [n for n in START if n not in {d['name'] for d in dets}]
    print('missing:', ', '.join(missing) if missing else 'none - all 7 items found')
    print('images: calib_frame.png, calib_result.png')


if __name__ == '__main__':
    main()
