#!/usr/bin/env python3
"""Order-driven pick-and-place (RoboTech, order & sorting module).

Reuses ik_demo_world_vision.py unchanged (arm motion, IK, gripper attach) and
replaces only live_steps(): instead of a fixed list of 7 items going to fixed
places, the OrderManager decides which item goes into which ORDER BIN.

Run (same folder as ik_demo_world_vision.py, vision_client.py, order_manager.py,
with the world and vision node already running):
    python3 ik_demo_orders.py
"""
import math

from order_manager import OrderManager
from vision_client import get_object_xyz

# ---------------------------------------------------------------- settings --
# Edit the orders here. Categories: "book" / "toy".
ORDERS = {
    "order_1": {"book": 1, "toy": 1},
    "order_2": {"book": 1, "toy": 1},
    "order_3": {"book": 1, "toy": 1},
}

# The three order bins of storybook_toy_warehouse.world (order_bin_1/2/3).
# x, y relative to the arm base (= world x, y, because the base is at 0, 0);
# each bin is 16 x 16 cm with 4 cm walls. All three sit 0.34 m from the base.
# z0 = first drop height (same value the old script used).
ORDER_BINS = {
    "order_1": {"xy": (-0.059, 0.335), "z0": 0.08},   # order_bin_1 (teal, 1 dot)
    "order_2": {"xy": (-0.260, 0.219), "z0": 0.08},   # order_bin_2 (white, 2 dots)
    "order_3": {"xy": (-0.340, 0.000), "z0": 0.08},   # order_bin_3 (dark, 3 dots)
}
SLOT_OFFSETS = (-0.035, 0.035)   # two slots side by side in each bin (metres)
STACK_DZ = 0.03                  # 3rd and 4th item go on top, 3 cm higher

# item name in vision / Gazebo -> (short key used in step names, category)
# The short key MUST stay as is: the gripper attach code looks for
# "grasp_<key>" and "release_<key>" step names.
ITEMS = {
    "red_cube":      ("cube",   "toy"),
    "blue_cylinder": ("cyl",    "toy"),
    "teddy_bear":    ("teddy",  "toy"),
    "toy_car":       ("car",    "toy"),
    "book_yellow":   ("yellow", "book"),
    "book_green":    ("green",  "book"),
    "book_purple":   ("purple", "book"),
}

OPEN, CLOSED = 0.045, 0.021   # same gripper values as the old script
BASE_Z = 0.40                 # arm base height in the world
READY = (0.30, 0.00, 0.20)


# ------------------------------------------------------------------ steps ---
def pick_and_place(key, pos, bin_xy, drop_z):
    """The 9 steps for one item (same motion as the old script)."""
    x, y, z = pos[0], pos[1], pos[2] - BASE_Z
    bx, by = bin_xy
    above = max(0.15, drop_z + 0.05)
    return [
        (f"above_{key}",     (x, y, z + 0.15),   OPEN),
        (f"pick_{key}",      (x, y, z - 0.015),  OPEN),
        (f"hold_{key}_open", (x, y, z - 0.015),  OPEN),
        (f"grasp_{key}",     (x, y, z - 0.015),  CLOSED),
        (f"lift_{key}",      (x, y, z + 0.15),   CLOSED),
        (f"above_bin_{key}", (bx, by, above),    CLOSED),
        (f"drop_{key}",      (bx, by, drop_z),   CLOSED),
        (f"release_{key}",   (bx, by, drop_z),   OPEN),
        (f"lift_free_{key}", (bx, by, above),    OPEN),
    ]


def slot_xy(center, index):
    """Position of the index-th item in a bin: two slots side by side.
    The offset runs along the circle around the arm base, so the distance
    from the base (the reach) stays the same as for the bin centre."""
    bx, by = center
    r = math.hypot(bx, by)
    tx, ty = -by / r, bx / r
    off = SLOT_OFFSETS[index % 2]
    return bx + tx * off, by + ty * off


def read_detections():
    """Ask the camera for every known item; skip the ones it cannot see."""
    dets = []
    for name, (_key, category) in ITEMS.items():
        try:
            pos = get_object_xyz(name)
        except Exception as e:
            print(f"[orders] {name}: camera error ({e}), skipped")
            continue
        if pos is None:
            print(f"[orders] {name}: not seen by camera, skipped")
            continue
        dets.append({"name": name, "category": category,
                     "x": pos[0], "y": pos[1], "z": pos[2],
                     "yaw": 0.0, "visible": True, "score": 1.0})
    return dets


def order_steps():
    """Drop-in replacement for live_steps()."""
    assert set(ORDERS) <= set(ORDER_BINS), "every order needs an entry in ORDER_BINS"
    mgr = OrderManager(ORDERS)
    tasks = mgr.plan(read_detections())

    steps = [("ready", READY, OPEN)]
    placed = {oid: 0 for oid in ORDER_BINS}
    for t in tasks:
        key = ITEMS[t["item"]][0]
        b = ORDER_BINS[t["bin"]]
        n = placed[t["bin"]]
        placed[t["bin"]] += 1
        drop_z = b["z0"] + STACK_DZ * (n // 2)
        bin_xy = slot_xy(b["xy"], n)
        print(f"[orders] {t['item']} -> {t['bin']} (slot {n % 2}, drop z {drop_z:.2f})")
        steps += pick_and_place(key, (t["x"], t["y"], t["z"]), bin_xy, drop_z)
    steps.append(("back_ready", READY, OPEN))

    for name, why in mgr.rejected:
        print(f"[orders] left on table: {name} ({why})")
    left = mgr.missing()
    print("[orders] all orders complete" if not left else f"[orders] STILL MISSING: {left}")
    return steps


def main():
    import ik_demo_world_vision as base   # the existing pick-and-place script
    base.live_steps = order_steps          # Demo.__init__ calls live_steps()
    base.main()


if __name__ == "__main__":
    main()
