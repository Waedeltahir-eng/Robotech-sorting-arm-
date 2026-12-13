#!/usr/bin/env python3
"""
live_test.py - accuracy test inside Gazebo (for the "tests" part of Sprint 3).

Compares what the camera says (/vision/detections) with the TRUE positions:
  - from Gazebo (/get_entity_state) when that service exists,
  - otherwise from the start table (run it before the arm moves anything).
Run (world + vision_node running):  python3 tests/live_test.py
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import rclpy                                   # noqa: E402
from vision_client import read_detections      # noqa: E402

TABLE_Z = 0.40
START = {'red_cube': (0.30, 0.10), 'blue_cylinder': (0.25, -0.20), 'book_yellow': (0.20, 0.30),
         'book_green': (0.38, -0.05), 'book_purple': (0.10, -0.32), 'teddy_bear': (-0.28, -0.25),
         'toy_car': (-0.05, -0.38)}
TRUE_CATEGORY = {n: 'book' if n.startswith('book') else 'toy' for n in START}


def gazebo_truth(node):
    try:
        from gazebo_msgs.srv import GetEntityState
    except ImportError:
        return None
    cli = node.create_client(GetEntityState, '/get_entity_state')
    if not cli.wait_for_service(timeout_sec=2.0):
        return None
    truth = {}
    for name in START:
        req = GetEntityState.Request()
        req.name, req.reference_frame = name, 'world'
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=3.0)
        r = fut.result()
        if r is not None and r.success:
            truth[name] = (r.state.pose.position.x, r.state.pose.position.y)   # base is at world (0, 0)
    return truth or None


def main():
    rclpy.init()
    node = rclpy.create_node('vision_live_test')
    truth = gazebo_truth(node)
    source = 'Gazebo (true positions)' if truth else 'start table (items must be at their start places)'
    truth = truth or START
    dets = read_detections(timeout=15.0)
    node.destroy_node()
    rclpy.shutdown()

    print('ground truth from: %s\n' % source)
    print('%-14s %-9s %-9s %-16s %-16s %s' % ('item', 'true', 'camera', 'true x,y (m)', 'camera x,y (m)', 'error'))
    errs, ok = [], 0
    for name, (tx, ty) in truth.items():
        d = dets.get(name)
        if d is None:
            print('%-14s %-9s %-9s (%.3f, %.3f)   NOT FOUND' % (name, TRUE_CATEGORY[name], '-', tx, ty))
            continue
        e = math.hypot(d['x'] - tx, d['y'] - ty) * 1000
        errs.append(e)
        ok += d['category'] == TRUE_CATEGORY[name]
        print('%-14s %-9s %-9s (%.3f, %.3f)   (%.3f, %.3f)   %.1f mm' % (
            name, TRUE_CATEGORY[name], d['category'], tx, ty, d['x'], d['y'], e))
    extra = [n for n in dets if n not in truth]
    print('\nfound %d / %d items, book/toy correct %d / %d' % (len(errs), len(truth), ok, len(errs)))
    if errs:
        print('position error: mean %.1f mm, max %.1f mm' % (sum(errs) / len(errs), max(errs)))
    if extra:
        print('extra detections (should be none):', ', '.join(extra))


if __name__ == '__main__':
    main()
