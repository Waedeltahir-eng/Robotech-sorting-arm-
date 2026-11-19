#!/usr/bin/env python3
"""Draws a simple warehouse scene in RViz: table, 3 bins, objects, camera stand.
Everything here is static and visual only (Sprint 2 will add real objects/camera)."""
import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray

BOX, SPHERE, CYL = Marker.CUBE, Marker.SPHERE, Marker.CYLINDER

# kind, x, y, z, size x, size y, size z, (r, g, b, a)
SCENE = [
    (BOX, 0.15, -0.10, -0.01, 0.90, 1.10, 0.02, (0.55, 0.40, 0.25, 1.0)),  # table
    (BOX, 0.10, -0.35, 0.03, 0.14, 0.14, 0.06, (0.90, 0.30, 0.30, 0.85)),  # bin 1
    (BOX, 0.25, -0.30, 0.03, 0.16, 0.16, 0.06, (0.30, 0.55, 0.95, 0.85)),  # bin 2 (place spot)
    (BOX, 0.40, -0.25, 0.03, 0.14, 0.14, 0.06, (0.30, 0.80, 0.40, 0.85)),  # bin 3
    (SPHERE, 0.35, 0.10, 0.03, 0.06, 0.06, 0.06, (0.95, 0.45, 0.65, 1.0)),  # toy (pick spot)
    (BOX, 0.30, 0.22, 0.01, 0.12, 0.08, 0.02, (0.95, 0.85, 0.30, 1.0)),     # book
    (BOX, 0.42, 0.04, 0.02, 0.04, 0.04, 0.04, (0.60, 0.40, 0.90, 1.0)),     # toy cube
    (CYL, 0.55, 0.30, 0.30, 0.03, 0.03, 0.60, (0.20, 0.20, 0.23, 1.0)),     # camera stand pole
    (BOX, 0.425, 0.30, 0.60, 0.25, 0.03, 0.03, (0.20, 0.20, 0.23, 1.0)),    # camera stand bar
    (BOX, 0.30, 0.30, 0.57, 0.07, 0.05, 0.05, (0.15, 0.15, 0.18, 1.0)),     # camera body
    (CYL, 0.30, 0.30, 0.54, 0.03, 0.03, 0.02, (0.20, 0.80, 0.90, 1.0)),     # camera lens
]


def make(i, row):
    kind, x, y, z, sx, sy, sz, rgba = row
    m = Marker()
    m.header.frame_id = 'base_link'
    m.ns, m.id = 'scene', i
    m.type, m.action = kind, Marker.ADD
    m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
    m.pose.orientation.w = 1.0
    m.scale.x, m.scale.y, m.scale.z = sx, sy, sz
    m.color.r, m.color.g, m.color.b, m.color.a = rgba
    return m


class SceneMarkers(Node):
    def __init__(self):
        super().__init__('scene_markers')
        self.pub = self.create_publisher(MarkerArray, 'scene_markers', 10)
        self.create_timer(1.0, self.tick)

    def tick(self):
        arr = MarkerArray()
        arr.markers = [make(i, row) for i, row in enumerate(SCENE)]
        stamp = self.get_clock().now().to_msg()
        for m in arr.markers:
            m.header.stamp = stamp
        self.pub.publish(arr)


def main():
    rclpy.init()
    node = SceneMarkers()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
