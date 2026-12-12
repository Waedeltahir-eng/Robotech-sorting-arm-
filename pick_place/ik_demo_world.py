#!/usr/bin/env python3
"""Pick-and-place with the environment's real object positions, and the angles are sent to Gazebo
(topic /arm_trajectory) instead of /joint_states.
Run:  python3 ik_demo_gazebo.py   (from the folder that holds arm_kinematics.py)
"""
import math
import re
import subprocess
import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

try:
    from arm_kinematics import ik
except ImportError:
    from arm_kinematics.arm_kinematics import ik

JOINTS = ['base_yaw', 'shoulder_pitch', 'elbow_pitch', 'wrist_pitch',
          'finger_left_joint', 'finger_right_joint']
OPEN, CLOSED = 0.045, 0.021
STEPS = [  # name, (x, y, z) RELATIVE TO THE BASE (object - (0,0,0.40)), gripper
    ('ready',        (0.30, 0.00, 0.20), OPEN),
    # --- red cube (0.30, 0.10) -> green zone ---
    ('above_cube',   (0.30, 0.10, 0.15), OPEN),
    ('pick_cube',    (0.30, 0.10, -0.005), OPEN),
    ('grasp_cube',   (0.30, 0.10, -0.005), CLOSED),
    ('lift_cube',    (0.30, 0.10, 0.15), CLOSED),
    ('above_zone1',  (-0.34, 0.04, 0.15), CLOSED),
    ('drop_cube',    (-0.34, 0.04, 0.07), CLOSED),
    ('release_cube', (-0.34, 0.04, 0.07), OPEN),
    ('lift_free1',   (-0.34, 0.04, 0.15), OPEN),
    # --- blue cylinder (0.25, -0.20) -> green zone ---
    ('above_cyl',    (0.25, -0.20, 0.15), OPEN),
    ('pick_cyl',     (0.25, -0.20, 0.005), OPEN),
    ('grasp_cyl',    (0.25, -0.20, 0.005), CLOSED),
    ('lift_cyl',     (0.25, -0.20, 0.15), CLOSED),
    ('above_zone2',  (-0.26, -0.04, 0.15), CLOSED),
    ('drop_cyl',     (-0.34, -0.04, 0.08), CLOSED),
    ('release_cyl',  (-0.34, -0.04, 0.08), OPEN),
    ('back_ready',   (0.30, 0.00, 0.20), OPEN),
]
RATE, MOVE_T = 20.0, 2.0


def smooth(t):
    return t * t * (3 - 2 * t)

def get_object_xyz(name):
    r = subprocess.run(
        ['ros2', 'service', 'call', '/get_entity_state',
         'gazebo_msgs/srv/GetEntityState',
         f"{{name: '{name}', reference_frame: 'world'}}"],
        capture_output=True, text=True, timeout=5
    )
    m = re.search(
        r"position=geometry_msgs\.msg\.Point\(x=([-+0-9.eE]+), y=([-+0-9.eE]+), z=([-+0-9.eE]+)\)",
        r.stdout
    )
    if r.returncode != 0 or m is None:
        raise RuntimeError(f"ما قدرت أقرأ موقع {name} من Gazebo")
    return tuple(float(m.group(i)) for i in (1, 2, 3))


def live_steps():
    cube = get_object_xyz('red_cube')
    cyl = get_object_xyz('blue_cylinder')
    car = get_object_xyz('toy_car')
    kx, ky, kz = car[0], car[1], car[2] - 0.40
    yb = get_object_xyz('book_yellow')
    gb = get_object_xyz('book_green')
    pb = get_object_xyz('book_purple')
    yx, yy, yz = yb[0], yb[1], yb[2] - 0.40
    gx, gy, gz = gb[0], gb[1], gb[2] - 0.40
    px, py, pz = pb[0], pb[1], pb[2] - 0.40
    bear = get_object_xyz('teddy_bear')
    bx, by, bz = bear[0], bear[1], bear[2] - 0.40

    # موقع الذراع الأساسي ارتفاعه 0.40 متر
    cx, cy, cz = cube[0], cube[1], cube[2] - 0.40
    sx, sy, sz = cyl[0], cyl[1], cyl[2] - 0.40

    return [
        ('ready', (0.30, 0.00, 0.20), OPEN),

        ('above_cube', (cx, cy, cz + 0.15), OPEN),
        ('pick_cube', (cx, cy, cz - 0.015), OPEN),
        ('hold_cube_open', (cx, cy, cz - 0.015), OPEN),
        ('grasp_cube', (cx, cy, cz - 0.015), CLOSED),
        ('lift_cube', (cx, cy, cz + 0.15), CLOSED),
        ('above_zone1', (-0.34, 0.04, 0.15), CLOSED),
        ('drop_cube', (-0.34, 0.04, 0.07), CLOSED),
        ('release_cube', (-0.34, 0.04, 0.07), OPEN),
        ('lift_free1', (-0.34, 0.04, 0.15), OPEN),

        ('above_cyl', (sx, sy, sz + 0.15), OPEN),
        ('pick_cyl', (sx, sy, sz - 0.015), OPEN),
        ('hold_cyl_open', (sx, sy, sz - 0.015), OPEN),
        ('grasp_cyl', (sx, sy, sz - 0.015), CLOSED),
        ('lift_cyl', (sx, sy, sz + 0.15), CLOSED),
        ('above_zone2', (-0.26, -0.04, 0.15), CLOSED),
        ('drop_cyl', (-0.34, -0.04, 0.08), CLOSED),
        ('release_cyl', (-0.34, -0.04, 0.08), OPEN),
        ('lift_free2', (-0.34, -0.04, 0.15), OPEN),

        ('above_teddy', (bx, by, bz + 0.15), OPEN),
        ('pick_teddy', (bx, by, bz - 0.015), OPEN),
        ('hold_teddy_open', (bx, by, bz - 0.015), OPEN),
        ('grasp_teddy', (bx, by, bz - 0.015), CLOSED),
        ('lift_teddy', (bx, by, bz + 0.15), CLOSED),
        ('above_bin2', (-0.26, 0.219, 0.15), CLOSED),
        ('drop_teddy', (-0.26, 0.219, 0.08), CLOSED),
        ('release_teddy', (-0.26, 0.219, 0.08), OPEN),
        ('lift_free_teddy', (-0.26, 0.219, 0.15), OPEN),

        ('above_car', (kx, ky, kz + 0.15), OPEN),
        ('pick_car', (kx, ky, kz - 0.015), OPEN),
        ('hold_car_open', (kx, ky, kz - 0.015), OPEN),
        ('grasp_car', (kx, ky, kz - 0.015), CLOSED),
        ('lift_car', (kx, ky, kz + 0.15), CLOSED),
        ('above_bin1', (-0.059, 0.335, 0.15), CLOSED),
        ('drop_car', (-0.059, 0.335, 0.08), CLOSED),
        ('release_car', (-0.059, 0.335, 0.08), OPEN),
        ('lift_free_car', (-0.059, 0.335, 0.15), OPEN),

        ('above_yellow', (yx, yy, yz + 0.15), OPEN),
        ('pick_yellow', (yx, yy, yz - 0.015), OPEN),
        ('hold_yellow_open', (yx, yy, yz - 0.015), OPEN),
        ('grasp_yellow', (yx, yy, yz - 0.015), CLOSED),
        ('lift_yellow', (yx, yy, yz + 0.15), CLOSED),
        ('above_bin_yellow', (-0.27, 0.252, 0.15), CLOSED),
        ('drop_yellow', (-0.27, 0.252, 0.08), CLOSED),
        ('release_yellow', (-0.27, 0.252, 0.08), OPEN),
        ('lift_free_yellow', (-0.27, 0.252, 0.15), OPEN),

        ('above_green', (gx, gy, gz + 0.15), OPEN),
        ('pick_green', (gx, gy, gz - 0.015), OPEN),
        ('hold_green_open', (gx, gy, gz - 0.015), OPEN),
        ('grasp_green', (gx, gy, gz - 0.015), CLOSED),
        ('lift_green', (gx, gy, gz + 0.15), CLOSED),
        ('above_bin_green', (-0.27, 0.252, 0.15), CLOSED),
        ('drop_green', (-0.27, 0.252, 0.11), CLOSED),
        ('release_green', (-0.27, 0.252, 0.11), OPEN),
        ('lift_free_green', (-0.27, 0.252, 0.15), OPEN),

        ('above_purple', (px, py, pz + 0.15), OPEN),
        ('pick_purple', (px, py, pz - 0.015), OPEN),
        ('hold_purple_open', (px, py, pz - 0.015), OPEN),
        ('grasp_purple', (px, py, pz - 0.015), CLOSED),
        ('lift_purple', (px, py, pz + 0.15), CLOSED),
        ('above_bin_purple', (-0.04, 0.335, 0.15), CLOSED),
        ('drop_purple', (-0.04, 0.335, 0.08), CLOSED),
        ('release_purple', (-0.04, 0.335, 0.08), OPEN),
        ('lift_free_purple', (-0.04, 0.335, 0.15), OPEN),

        ('back_ready', (0.30, 0.00, 0.20), OPEN),
    ]
class Demo(Node):
    def __init__(self):
        super().__init__('ik_demo_gazebo')
        self.pub = self.create_publisher(JointTrajectory, 'arm_trajectory', 10)
        self.targets = []
        for name, xyz, g in live_steps():
            try:
                q = tuple(ik(*xyz))[:4]
            except ValueError as e:
                self.get_logger().error(f'IK FAILED at step "{name}" target {xyz}: {e}')
                raise SystemExit(1)
            self.targets.append((name, list(q) + [g, g]))
        self.cur = self.targets[0][1][:]
        self.idx, self.k = 0, 0
        self.start = self.cur[:]
        self._vg_init()
        self.timer = self.create_timer(1.0 / RATE, self.tick)
        self.send(self.cur)

    def _vg_init(self):
        from gazebo_msgs.srv import GetEntityState, SetEntityState
        self._GetES, self._SetES = GetEntityState, SetEntityState
        self.vg_hand_name = 'sorting_arm::gripper_base'
        self.vg_objects = {'cube': 'red_cube', 'cyl': 'blue_cylinder', 'teddy': 'teddy_bear', 'car': 'toy_car', 'yellow': 'book_yellow', 'green': 'book_green', 'purple': 'book_purple'}
        self.vg_max_dist = 0.25
        self.vg_get = self.create_client(GetEntityState, '/get_entity_state')
        self.vg_set = self.create_client(SetEntityState, '/set_entity_state')
        self.vg_obj = None
        self.vg_pending = None
        self.vg_off = None
        self.vg_quat = None
        self.vg_res = {}
        self.vg_busy = False
        self.vg_timer = self.create_timer(0.02, self._vg_loop)

    @staticmethod
    def _vg_rot(q, v, inverse=False):
        x, y, z, w = q
        if inverse:
            x, y, z = -x, -y, -z
        tx = 2 * (y * v[2] - z * v[1])
        ty = 2 * (z * v[0] - x * v[2])
        tz = 2 * (x * v[1] - y * v[0])
        return (v[0] + w * tx + (y * tz - z * ty),
                v[1] + w * ty + (z * tx - x * tz),
                v[2] + w * tz + (x * ty - y * tx))

    def _vg_on_step(self, name):
        parts = name.split('_', 1)
        if len(parts) != 2 or parts[1] not in self.vg_objects:
            return
        obj = self.vg_objects[parts[1]]
        if parts[0] == 'grasp':
            self.vg_obj = None
            self.vg_pending = obj
            self.vg_res = {}
            if not (self.vg_get.service_is_ready() and self.vg_set.service_is_ready()):
                self.get_logger().error('VG: get/set_entity_state not available')
                self.vg_pending = None
                return
            for key, ent in (('hand', self.vg_hand_name), ('obj', obj)):
                req = self._GetES.Request()
                req.name = ent
                req.reference_frame = 'world'
                fut = self.vg_get.call_async(req)
                fut.add_done_callback(lambda f, k=key: self._vg_got(k, f))
        elif parts[0] == 'release':
            if self.vg_obj:
                self.get_logger().info(f'VG: released {self.vg_obj}')
            self.vg_obj = None
            self.vg_pending = None

    def _vg_got(self, key, fut):
        if self.vg_pending is None:
            return
        try:
            r = fut.result()
        except Exception:
            r = None
        if r is None or not r.success:
            self.get_logger().error(f'VG: cannot read {key} state, no attach')
            self.vg_pending = None
            return
        self.vg_res[key] = r.state.pose
        if len(self.vg_res) == 2:
            self._vg_attach()

    def _vg_attach(self):
        h, o = self.vg_res['hand'], self.vg_res['obj']
        d = (o.position.x - h.position.x,
             o.position.y - h.position.y,
             o.position.z - h.position.z)
        dist = (d[0] ** 2 + d[1] ** 2 + d[2] ** 2) ** 0.5
        if dist > self.vg_max_dist:
            self.get_logger().warn(f'VG: {self.vg_pending} is {dist:.3f} m from hand, no attach')
            self.vg_pending = None
            return
        q = (h.orientation.x, h.orientation.y, h.orientation.z, h.orientation.w)
        self.vg_off = self._vg_rot(q, d, True)
        self.vg_quat = o.orientation
        self.vg_obj = self.vg_pending
        self.vg_pending = None
        self.get_logger().info(f'VG: attached {self.vg_obj} dist={dist:.3f} m')

    def _vg_loop(self):
        if self.vg_obj is None or self.vg_busy:
            return
        self.vg_busy = True
        req = self._GetES.Request()
        req.name = self.vg_hand_name
        req.reference_frame = 'world'
        self.vg_get.call_async(req).add_done_callback(self._vg_follow)

    def _vg_follow(self, fut):
        sent = False
        try:
            r = fut.result()
            if self.vg_obj is not None and r is not None and r.success:
                h = r.state.pose
                q = (h.orientation.x, h.orientation.y, h.orientation.z, h.orientation.w)
                v = self._vg_rot(q, self.vg_off)
                req = self._SetES.Request()
                req.state.name = self.vg_obj
                req.state.reference_frame = 'world'
                req.state.pose.position.x = h.position.x + v[0]
                req.state.pose.position.y = h.position.y + v[1]
                req.state.pose.position.z = h.position.z + v[2]
                req.state.pose.orientation = self.vg_quat
                self.vg_set.call_async(req).add_done_callback(self._vg_set_done)
                sent = True
        except Exception as e:
            self.get_logger().error(f'VG follow error: {e}')
        if not sent:
            self.vg_busy = False

    def _vg_set_done(self, fut):
        self.vg_busy = False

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
            self._vg_on_step(name)
        self.k += 1
        if self.k > n:
            self.start, self.k = goal[:], 0
            self.idx = (self.idx + 1) % len(self.targets)


def main():
    rclpy.init()
    rclpy.spin(Demo())


if __name__ == '__main__':
    main()
