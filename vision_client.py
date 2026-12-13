"""
vision_client.py - how Pick & Place gets the item positions FROM THE CAMERA.

Copy this file next to the pick-and-place script (the folder that has arm_kinematics.py).

Two ways to use it:

1) ik_demo_world.py  (reads positions from Gazebo with get_object_xyz):
       from vision_client import get_object_xyz
   and delete the old get_object_xyz function. Same name, same output (world x, y, z),
   so nothing else in the script changes.

2) ik_demo_orders.py  (ITEMS table typed by hand):
       from vision_client import get_items
       ITEMS = get_items()
   Same format as the table: dict(xy=(x, y), z=pick height, shape=('box', sx, sy, yaw) or ('round', d)).

Both wait for /vision/detections (vision_node.py must be running).
"""
import json
import time

import rclpy

# sizes of each kind of item (from the environment). The camera tells WHAT the item is and WHERE it is;
# for the gripper we use the real size of that kind of item, which is more exact than measuring pixels.
SIZE = {'cube': ('box', 0.05, 0.05), 'book': ('box', 0.07, 0.05), 'car': ('box', 0.07, 0.036),
        'cylinder': ('round', 0.05), 'teddy': ('round', 0.052)}
# height of each model's origin above the table (what Gazebo's get_entity_state returns)
ORIGIN_Z = {'cube': 0.025, 'cylinder': 0.035, 'book': 0.015, 'teddy': 0.001, 'car': 0.001}
TABLE_Z = 0.40

_cache = {}


def read_detections(timeout=15.0, need=None, settle=1.5):
    """Wait for vision results. need = list of item names that must be visible (optional).
    Returns {name: item_dict} (positions in base_link, meters)."""
    from std_msgs.msg import String
    started_here = not rclpy.ok()
    if started_here:
        rclpy.init()
    node = rclpy.create_node('vision_client_%d' % (int(time.time() * 1000) % 100000))
    latest = {}

    def cb(msg):
        data = json.loads(msg.data)
        latest.clear()
        # also items the arm hides right now: vision_node keeps their last good position
        latest.update({it['name']: it for it in data['items']})
    node.create_subscription(String, '/vision/detections', cb, 10)

    t0 = time.time()
    first = None
    while time.time() - t0 < timeout:
        rclpy.spin_once(node, timeout_sec=0.1)
        if latest and first is None:
            first = time.time()
        if first and time.time() - first > settle and (not need or all(n in latest for n in need)):
            break
    node.destroy_node()
    if started_here:
        rclpy.shutdown()
    if not latest:
        raise RuntimeError('no vision data on /vision/detections - is vision_node.py running?')
    missing = [n for n in (need or []) if n not in latest]
    if missing:
        raise RuntimeError('the camera does not see: ' + ', '.join(missing))
    return dict(latest)


def get_items(timeout=15.0, need=None):
    """Same format as ITEMS in ik_demo_orders.py."""
    items = {}
    for name, it in read_detections(timeout, need).items():
        size = SIZE[it['kind']]
        shape = ('box', size[1], size[2], it['yaw']) if size[0] == 'box' else ('round', size[1])
        items[name] = dict(xy=(it['x'], it['y']), z=it['z'], shape=shape,
                           category=it['category'], location=it['location'], visible=it['visible'])
    return items


def get_object_xyz(name):
    """Drop-in replacement for the Gazebo version in ik_demo_world.py: WORLD (x, y, z) of the model origin.
    The camera snapshot is taken once and reused for the next calls."""
    if name not in _cache:
        _cache.clear()
        _cache.update(read_detections(need=[name]))
    it = _cache.get(name)
    if it is None:
        raise RuntimeError('the camera does not see %s' % name)
    return it['x'], it['y'], TABLE_Z + ORIGIN_Z[it['kind']]


if __name__ == '__main__':
    for n, it in sorted(get_items().items()):
        print('%-14s %-4s xy=(%.3f, %.3f) z=%.3f shape=%s %s' % (
            n, it['category'], it['xy'][0], it['xy'][1], it['z'], it['shape'], it['location'] if it['visible'] else 'NOT SEEN NOW (last place)'))
