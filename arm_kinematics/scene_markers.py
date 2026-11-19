#!/usr/bin/env python3
"""Draws a simple scene in RViz: table, toy at the pick spot, bin at the place spot.
Objects are static for now (Sprint 2 pick-and-place will move them)."""
import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray


def box(i, kind, x, y, z, sx, sy, sz, rgba):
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
        arr.markers = [
            box(0, Marker.CUBE, 0.15, -0.10, -0.01, 0.90, 1.10, 0.02, (0.55, 0.40, 0.25, 1.0)),    # table
            box(1, Marker.SPHERE, 0.35, 0.10, 0.03, 0.06, 0.06, 0.06, (0.95, 0.45, 0.65, 1.0)),    # toy
            box(2, Marker.CUBE, 0.25, -0.30, 0.03, 0.16, 0.16, 0.06, (0.30, 0.55, 0.95, 0.8)),     # bin
        ]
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
