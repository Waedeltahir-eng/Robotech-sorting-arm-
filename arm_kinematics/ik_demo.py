#!/usr/bin/env python3
"""Demo: the arm moves through pick -> place poses using our own IK."""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker
from arm_kinematics import ik

JOINTS = ['base_yaw', 'shoulder_pitch', 'elbow_pitch', 'wrist_pitch',
          'finger_left_joint', 'finger_right_joint']
OPEN, CLOSED = 0.045, 0.0

# name, x, y, z (tool tip, meters, base_link frame), gripper
STEPS = [
    ('ready',      0.30,  0.00, 0.20, OPEN),
    ('above_pick', 0.35,  0.10, 0.15, OPEN),
    ('pick',       0.35,  0.10, 0.03, OPEN),
    ('grasp',      0.35,  0.10, 0.03, CLOSED),
    ('lift',       0.35,  0.10, 0.15, CLOSED),
    ('above_bin',  0.25, -0.30, 0.15, CLOSED),
    ('place',      0.25, -0.30, 0.08, CLOSED),
    ('release',    0.25, -0.30, 0.08, OPEN),
    ('back_ready', 0.30,  0.00, 0.20, OPEN),
]


class IkDemo(Node):
    def __init__(self):
        super().__init__('ik_demo')
        self.pub = self.create_publisher(JointState, 'joint_states', 10)
        self.mpub = self.create_publisher(Marker, 'target_marker', 10)
        self.poses = []
        for name, x, y, z, g in STEPS:
            q = ik(x, y, z)  # our inverse kinematics
            self.poses.append((name, (x, y, z), list(q) + [g, g]))
            self.get_logger().info(f'{name}: IK -> {[round(v, 3) for v in q]}')
        self.i, self.t = 0, 0.0
        self.dt, self.dur = 1.0 / 30.0, 2.0  # 30 Hz, 2 s per move
        self.create_timer(self.dt, self.tick)

    def tick(self):
        a = self.poses[self.i]
        b = self.poses[(self.i + 1) % len(self.poses)]
        s = min(self.t / self.dur, 1.0)
        s = s * s * (3 - 2 * s)  # smooth start/stop
        q = [pa + (pb - pa) * s for pa, pb in zip(a[2], b[2])]

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINTS
        msg.position = q
        self.pub.publish(msg)

        m = Marker()
        m.header.frame_id = 'base_link'
        m.header.stamp = msg.header.stamp
        m.ns, m.id = 'target', 0
        m.type, m.action = Marker.SPHERE, Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = b[1]
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.03
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.8, 0.0, 0.8
        self.mpub.publish(m)

        self.t += self.dt
        if self.t >= self.dur + 0.3:  # small pause at each pose
            self.t = 0.0
            self.i = (self.i + 1) % len(self.poses)
            self.get_logger().info(f'moving to: {b[0]}')


def main():
    rclpy.init()
    node = IkDemo()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
