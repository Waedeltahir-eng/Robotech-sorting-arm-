#!/usr/bin/env python3
"""Pick-and-place with the environment's real object positions, and the angles are sent to Gazebo
(topic /arm_trajectory) instead of /joint_states.
Run:  python3 ik_demo_gazebo.py   (from the folder that holds arm_kinematics.py)
"""
import math
import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

try:
    from arm_kinematics import ik
except ImportError:
    from arm_kinematics.arm_kinematics import ik

JOINTS = ['base_yaw', 'shoulder_pitch', 'elbow_pitch', 'wrist_pitch',
          'finger_left_joint', 'finger_right_joint']
OPEN, CLOSED = 0.045, 0.0
STEPS = [  # name, (x, y, z) RELATIVE TO THE BASE (object - (0,0,0.40)), gripper
    ('ready',        (0.30, 0.00, 0.20), OPEN),
    # --- red cube (0.30, 0.10) -> green zone ---
    ('above_cube',   (0.30, 0.10, 0.15), OPEN),
    ('pick_cube',    (0.30, 0.10, 0.025), OPEN),
    ('grasp_cube',   (0.30, 0.10, 0.025), CLOSED),
    ('lift_cube',    (0.30, 0.10, 0.15), CLOSED),
    ('above_zone1',  (-0.34, 0.04, 0.15), CLOSED),
    ('drop_cube',    (-0.34, 0.04, 0.07), CLOSED),
    ('release_cube', (-0.34, 0.04, 0.07), OPEN),
    ('lift_free1',   (-0.34, 0.04, 0.15), OPEN),
    # --- blue cylinder (0.25, -0.20) -> green zone ---
    ('above_cyl',    (0.25, -0.20, 0.15), OPEN),
    ('pick_cyl',     (0.25, -0.20, 0.035), OPEN),
    ('grasp_cyl',    (0.25, -0.20, 0.035), CLOSED),
    ('lift_cyl',     (0.25, -0.20, 0.15), CLOSED),
    ('above_zone2',  (-0.26, -0.04, 0.15), CLOSED),
    ('drop_cyl',     (-0.26, -0.04, 0.08), CLOSED),
    ('release_cyl',  (-0.26, -0.04, 0.08), OPEN),
    ('back_ready',   (0.30, 0.00, 0.20), OPEN),
]
RATE, MOVE_T = 20.0, 2.0


def smooth(t):
    return t * t * (3 - 2 * t)


class Demo(Node):
    def __init__(self):
        super().__init__('ik_demo_gazebo')
        self.pub = self.create_publisher(JointTrajectory, 'arm_trajectory', 10)
        self.targets = []
        for name, xyz, g in STEPS:
            try:
                q = tuple(ik(*xyz))[:4]
            except ValueError as e:
                self.get_logger().error(f'IK FAILED at step "{name}" target {xyz}: {e}')
                raise SystemExit(1)
            self.targets.append((name, list(q) + [g, g]))
        self.cur = self.targets[0][1][:]
        self.idx, self.k = 0, 0
        self.start = self.cur[:]
        self.timer = self.create_timer(1.0 / RATE, self.tick)
        self.send(self.cur)

    def send(self, q):
        m = JointTrajectory()
        m.header.frame_id = 'world'          # plugin REQUIRES this
        m.joint_names = JOINTS
        p = JointTrajectoryPoint()
        p.positions = [float(v) for v in q]
        p.time_from_start.sec = 0
        m.points = [p]
        self.pub.publish(m)

    def tick(self):
        n = int(MOVE_T * RATE)
        name, goal = self.targets[self.idx]
        s = smooth(min(self.k / n, 1.0))
        q = [a + (b - a) * s for a, b in zip(self.start, goal)]
        self.send(q)
        if self.k == 0:
            self.get_logger().info(f'-> {name}')
        self.k += 1
        if self.k > n:
            self.start, self.k = goal[:], 0
            self.idx = (self.idx + 1) % len(self.targets)


def main():
    rclpy.init()
    rclpy.spin(Demo())


if __name__ == '__main__':
    main()
