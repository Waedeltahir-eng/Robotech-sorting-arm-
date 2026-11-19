"""Kinematics of the RoboTech arm (4 revolute joints + gripper).
Angles in radians, lengths in meters. Zero pose = arm straight up.
Positive pitch tilts forward (+x). Frame: base_link, z up.
"""
import math

H = 0.20   # base_link origin -> shoulder joint (height)
L1 = 0.30  # shoulder -> elbow
L2 = 0.25  # elbow -> wrist
L3 = 0.10  # wrist -> fingertip (tool tip)

LIMITS = {
    "base_yaw": (-3.14, 3.14),
    "shoulder_pitch": (-1.57, 1.57),
    "elbow_pitch": (-2.6, 2.6),
    "wrist_pitch": (-3.14, 3.14),
}


def fk(q1, q2, q3, q4):
    """Joint angles -> tool tip (x, y, z)."""
    a = q2
    b = q2 + q3
    c = q2 + q3 + q4
    r = L1 * math.sin(a) + L2 * math.sin(b) + L3 * math.sin(c)
    z = H + L1 * math.cos(a) + L2 * math.cos(b) + L3 * math.cos(c)
    return (r * math.cos(q1), r * math.sin(q1), z)


def ik(x, y, z, elbow_up=True):
    """Tool tip (x, y, z), gripper pointing DOWN -> (q1, q2, q3, q4).
    Raises ValueError if the target cannot be reached."""
    q1 = math.atan2(y, x)
    r = math.hypot(x, y)
    # wrist is directly above the tool tip (gripper points down)
    dx = r
    dz = (z + L3) - H
    d2 = dx * dx + dz * dz
    c3 = (d2 - L1 ** 2 - L2 ** 2) / (2 * L1 * L2)
    if abs(c3) > 1.0:
        raise ValueError("target out of reach")
    q3 = math.acos(c3) if elbow_up else -math.acos(c3)
    q2 = math.atan2(dx, dz) - math.atan2(L2 * math.sin(q3), L1 + L2 * math.cos(q3))
    q4 = math.pi - q2 - q3
    q4 = math.atan2(math.sin(q4), math.cos(q4))  # wrap to [-pi, pi]
    q = (q1, q2, q3, q4)
    for name, v in zip(LIMITS, q):
        lo, hi = LIMITS[name]
        if not lo <= v <= hi:
            raise ValueError(f"{name}={v:.2f} outside limits")
    return q


if __name__ == "__main__":
    tests = [(0.35, 0.10, 0.03), (0.30, -0.20, 0.05), (0.25, 0.0, 0.10), (0.45, 0.15, 0.03)]
    for t in tests:
        q = ik(*t)
        back = fk(*q)
        err = max(abs(a - b) for a, b in zip(t, back))
        print(f"target={t}  q={[round(v, 3) for v in q]}  fk={[round(v, 3) for v in back]}  err={err:.1e}")
    try:
        ik(0.9, 0.0, 0.03)
    except ValueError as e:
        print("far target ->", e)
