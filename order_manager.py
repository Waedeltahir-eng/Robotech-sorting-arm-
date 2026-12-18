"""order_manager.py - order and sorting logic for the RoboTech sorting arm.

Input : detections from vision (/vision/detections JSON list), each item has
        name, category ("book"/"toy"), x, y, z, yaw, visible, score, location.
Output: pick tasks for Pick & Place: item name, pick position, target order bin.

No ROS needed, so it can be tested in a plain terminal first.
"""
import json

# TODO: replace with the real bin names/positions from storybook_toy_warehouse.world
MIN_SCORE = 0.5


class OrderManager:
    def __init__(self, orders):
        """orders example: {"order_1": {"book": 2, "toy": 1}, "order_2": {"toy": 2}}"""
        self.need = {oid: dict(items) for oid, items in orders.items()}
        self.filled = {oid: {c: 0 for c in items} for oid, items in orders.items()}
        self.assigned = {}      # item name -> order bin
        self.rejected = []      # (item name, reason)

    def _open_order_for(self, category):
        """First order that still needs this category, or None."""
        for oid, items in self.need.items():
            if self.filled[oid].get(category, 0) < items.get(category, 0):
                return oid
        return None

    def assign(self, item):
        """Return a pick task dict for one detected item, or None if rejected."""
        name = item.get("name", "?")
        category = item.get("category")
        if name in self.assigned:
            return None  # already handled
        if not item.get("visible", True) or item.get("score", 1.0) < MIN_SCORE:
            self.rejected.append((name, "not visible or low score"))
            return None
        if category not in ("book", "toy"):
            self.rejected.append((name, f"unknown category {category!r}"))
            return None
        oid = self._open_order_for(category)
        if oid is None:
            self.rejected.append((name, f"no open order needs a {category}"))
            return None
        self.filled[oid][category] += 1
        self.assigned[name] = oid
        return {"item": name, "category": category, "bin": oid,
                "x": item.get("x"), "y": item.get("y"), "z": item.get("z"),
                "yaw": item.get("yaw")}

    def plan(self, detections):
        """detections: list of dicts or the raw JSON string from vision."""
        if isinstance(detections, str):
            detections = json.loads(detections)
        tasks = []
        for item in detections:
            task = self.assign(item)
            if task:
                tasks.append(task)
        return tasks

    def missing(self):
        """What each order is still missing."""
        out = {}
        for oid, items in self.need.items():
            left = {c: n - self.filled[oid][c] for c, n in items.items()
                    if n - self.filled[oid][c] > 0}
            if left:
                out[oid] = left
        return out

    def is_complete(self):
        return not self.missing()


if __name__ == "__main__":
    # Fake detections in the same format as /vision/detections
    fake = [
        {"name": "book_green", "category": "book", "x": 0.30, "y": 0.10, "z": 0.02, "yaw": 0.2, "visible": True, "score": 0.9},
        {"name": "book_blue", "category": "book", "x": 0.28, "y": -0.05, "z": 0.02, "yaw": 1.1, "visible": True, "score": 0.9},
        {"name": "toy_cube_red", "category": "toy", "x": 0.35, "y": 0.00, "z": 0.03, "yaw": 0.0, "visible": True, "score": 0.8},
        {"name": "toy_car_yellow", "category": "toy", "x": 0.32, "y": 0.12, "z": 0.03, "yaw": 0.5, "visible": True, "score": 0.8},
        {"name": "toy_bear_brown", "category": "toy", "x": 0.25, "y": 0.08, "z": 0.05, "yaw": 0.0, "visible": True, "score": 0.8},
        {"name": "mystery", "category": "other", "x": 0.2, "y": 0.0, "z": 0.0, "yaw": 0.0, "visible": True, "score": 0.9},
    ]
    mgr = OrderManager({"order_1": {"book": 2, "toy": 1}, "order_2": {"toy": 1}})
    for t in mgr.plan(fake):
        print("PICK", t["item"], "->", t["bin"])
    print("Rejected:", mgr.rejected)
    print("Missing :", mgr.missing() or "nothing, all orders complete")
