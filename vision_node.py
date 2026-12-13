#!/usr/bin/env python3
"""
vision_node.py - RoboTech: camera recognition of books and toys (ROS 2 Humble)

Replaces the starter ~/robot_ws/vision_node.py (sim.launch.py starts it automatically).
detector.py must be in the same folder.

Subscribes : /overhead_cam/image/image_raw, /overhead_cam/image/camera_info
Publishes  : /vision/detections   std_msgs/String  JSON with every item (name, book/toy, x, y, z, yaw, bin...)
             /vision/<item_name>  geometry_msgs/PointStamped  (frame base_link, meters; same style as the starter)
             /vision/debug_image  sensor_msgs/Image  camera image with boxes and labels (open it in rqt_image_view)
"""
import json
import statistics
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from detector import Camera, Detector, bin_of, draw

PROCESS_EVERY = 3        # camera gives ~12-15 images/s, 4-5 detections/s is enough
HISTORY = 5              # median of the last 5 good positions (removes jitter)
LOST_AFTER = 1.5         # seconds without a detection -> "visible": false (position is kept)


class Track:
    """Memory of one item. Keeps the last good position when the arm hides the item."""

    def __init__(self, det):
        self.det = det
        self.xs, self.ys, self.yaws = [], [], []
        self.last_seen = 0.0
        self.update(det, time.time())

    def update(self, det, now):
        self.det = det
        self.last_seen = now
        if det['occluded']:            # half hidden by the arm: do not trust its position
            return
        for buf, val in ((self.xs, det['x']), (self.ys, det['y']), (self.yaws, det['yaw'])):
            buf.append(val)
            del buf[:-HISTORY]

    def item(self, now):
        d = dict(self.det)
        d.pop('box', None)
        d.pop('pixel', None)
        if self.xs:
            d['x'] = round(statistics.median(self.xs), 4)
            d['y'] = round(statistics.median(self.ys), 4)
            d['yaw'] = round(statistics.median(self.yaws), 3)
        d['location'] = bin_of(d['x'], d['y'])
        d['visible'] = (now - self.last_seen) < LOST_AFTER
        d['age'] = round(now - self.last_seen, 2)
        return d


class VisionNode(Node):
    def __init__(self):
        super().__init__('vision_node')
        self.bridge = CvBridge()
        self.detector = Detector(Camera())
        self.tracks = {}
        self.point_pubs = {}
        self.count = 0
        self.last_log = 0.0
        self.got_info = False

        self.create_subscription(Image, '/overhead_cam/image/image_raw', self.on_image, 10)
        self.create_subscription(CameraInfo, '/overhead_cam/image/camera_info', self.on_info, 10)
        self.pub_json = self.create_publisher(String, '/vision/detections', 10)
        self.pub_debug = self.create_publisher(Image, '/vision/debug_image', 10)
        self.get_logger().info('vision node started: waiting for /overhead_cam/image/image_raw')

    def on_info(self, msg):
        if not self.got_info and msg.k[0] > 0:
            self.detector.cam = Camera(fx=msg.k[0], fy=msg.k[4], cx=msg.k[2], cy=msg.k[5])
            self.detector._roi = None
            self.got_info = True
            self.get_logger().info('camera_info: fx=%.1f fy=%.1f cx=%.1f cy=%.1f' % (msg.k[0], msg.k[4], msg.k[2], msg.k[5]))

    def on_image(self, msg):
        self.count += 1
        if self.count % PROCESS_EVERY:
            return
        img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        dets = self.detector.detect(img)
        now = time.time()
        for d in dets:
            if d['name'] in self.tracks:
                self.tracks[d['name']].update(d, now)
            else:
                self.tracks[d['name']] = Track(d)
                self.get_logger().info('new item: %s (%s)' % (d['name'], d['category']))

        items = [t.item(now) for t in self.tracks.values()]
        items.sort(key=lambda d: d['name'])
        self.publish(items, msg.header.stamp)

        if self.pub_debug.get_subscription_count() > 0:
            out = self.bridge.cv2_to_imgmsg(draw(img, dets), 'bgr8')
            out.header = msg.header
            self.pub_debug.publish(out)

        if now - self.last_log > 3.0:
            self.last_log = now
            seen = [i for i in items if i['visible']]
            self.get_logger().info('%d items (%d books, %d toys): %s' % (
                len(seen), sum(i['category'] == 'book' for i in seen), sum(i['category'] == 'toy' for i in seen),
                ', '.join('%s(%.2f,%.2f)' % (i['name'], i['x'], i['y']) for i in seen)))

    def publish(self, items, stamp):
        self.pub_json.publish(String(data=json.dumps({'frame_id': 'base_link', 'items': items})))
        for it in items:
            if not it['visible']:
                continue
            pub = self.point_pubs.get(it['name'])
            if pub is None:
                pub = self.point_pubs[it['name']] = self.create_publisher(PointStamped, '/vision/' + it['name'], 10)
            p = PointStamped()
            p.header.stamp = stamp
            p.header.frame_id = 'base_link'
            p.point.x, p.point.y, p.point.z = float(it['x']), float(it['y']), float(it['z'])
            pub.publish(p)


def main():
    rclpy.init()
    node = VisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
