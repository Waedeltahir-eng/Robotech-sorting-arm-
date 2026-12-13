"""
render_scene.py - draws a simple overhead-camera image of the work cell (no Gazebo needed).

It uses the same camera as the world file (z = 1.8 m, 640x480, f = 585.7 px) and the real sizes
and colors of the items, so the detector can be tested offline on many layouts.
Only used for testing; the real images come from Gazebo.
"""
import math

import cv2
import numpy as np

F, CX, CY, H_CAM = 585.7, 320.0, 240.0, 1.40      # camera height above the TABLE top

ITEM_COLORS = {
    'red':    (1.00, 0.00, 0.00), 'blue': (0.00, 0.00, 1.00), 'cream': (0.95, 0.92, 0.80),
    'book_yellow': (0.95, 0.78, 0.10), 'book_green': (0.15, 0.55, 0.25), 'book_purple': (0.55, 0.25, 0.70),
    'teddy': (0.72, 0.50, 0.28), 'snout': (0.92, 0.70, 0.48), 'car': (1.00, 0.75, 0.00),
    'dark': (0.08, 0.08, 0.09), 'roof': (0.20, 0.20, 0.24), 'white': (0.95, 0.95, 0.95),
    'teal': (0.00, 0.60, 0.60), 'bin_dark': (0.20, 0.20, 0.22), 'table': (0.62, 0.64, 0.66),
    'floor': (0.70, 0.70, 0.70), 'orange': (1.00, 0.51, 0.05),
}

# start layout from the world file / README: name -> (x, y, yaw)
START = {
    'red_cube': (0.30, 0.10, 0.0), 'blue_cylinder': (0.25, -0.20, 0.0),
    'book_yellow': (0.20, 0.30, 0.3), 'book_green': (0.38, -0.05, -0.4), 'book_purple': (0.10, -0.32, 0.9),
    'teddy_bear': (-0.28, -0.25, 0.7289), 'toy_car': (-0.05, -0.38, 1.44),
}
BINS = [((-0.059, 0.335), 'teal'), ((-0.260, 0.219), 'white'), ((-0.340, 0.000), 'bin_dark')]


def proj(x, y, z):
    d = H_CAM - z
    return CX - y * F / d, CY - x * F / d


class Scene:
    def __init__(self, top_gain=1.27, side_gain=0.78, seed=0):
        self.prims = []          # (top_z, draw_function)
        self.top_gain, self.side_gain = top_gain, side_gain
        self.rng = np.random.default_rng(seed)

    def col(self, name, gain):
        r, g, b = ITEM_COLORS[name] if isinstance(name, str) else name
        return tuple(int(min(1.0, c * gain) * 255) for c in (b, g, r))   # BGR

    # ---- primitives (positions in the BASE frame, z above the table)
    def box(self, cx, cy, cz, sx, sy, sz, yaw, color, top_color=None):
        c, s = math.cos(yaw), math.sin(yaw)

        def corners(z):
            out = []
            for dx, dy in ((1, 1), (1, -1), (-1, -1), (-1, 1)):
                lx, ly = dx * sx / 2, dy * sy / 2
                out.append(proj(cx + lx * c - ly * s, cy + lx * s + ly * c, z))
            return np.array(out)

        bot, top = corners(cz - sz / 2), corners(cz + sz / 2)
        side, topc = self.col(color, self.side_gain), self.col(top_color or color, self.top_gain)

        def draw(img):
            for i in range(4):
                j = (i + 1) % 4
                cv2.fillConvexPoly(img, np.int32(np.round([bot[i], bot[j], top[j], top[i]])), side, cv2.LINE_AA)
            cv2.fillConvexPoly(img, np.int32(np.round(top)), topc, cv2.LINE_AA)
        self.prims.append((cz + sz / 2, draw))

    def cylinder(self, cx, cy, cz, r, h, color):
        ang = np.linspace(0, 2 * math.pi, 48, endpoint=False)

        def ring(z):
            return np.array([proj(cx + r * math.cos(a), cy + r * math.sin(a), z) for a in ang])
        bot, top = ring(cz - h / 2), ring(cz + h / 2)

        def draw(img):
            hull = cv2.convexHull(np.float32(np.vstack([bot, top])))
            cv2.fillConvexPoly(img, np.int32(np.round(hull)), self.col(color, self.side_gain), cv2.LINE_AA)
            cv2.fillConvexPoly(img, np.int32(np.round(top)), self.col(color, self.top_gain), cv2.LINE_AA)
        self.prims.append((cz + h / 2, draw))

    def sphere(self, cx, cy, cz, r, color):
        u, v = proj(cx, cy, cz)
        rad = r * F / (H_CAM - cz)

        def draw(img):
            cv2.circle(img, (int(round(u)), int(round(v))), max(1, int(round(rad))),
                       self.col(color, 0.5 * (self.top_gain + self.side_gain)), -1, cv2.LINE_AA)
        self.prims.append((cz + r, draw))

    def line(self, p, q, width, color):
        def draw(img):
            a, b = proj(*p), proj(*q)
            px = int(width * F / (H_CAM - max(p[2], q[2])))
            cv2.line(img, (int(a[0]), int(a[1])), (int(b[0]), int(b[1])), self.col(color, 1.1), px, cv2.LINE_AA)
        self.prims.append((max(p[2], q[2]), draw))

    # ---- items
    def add_item(self, name, x, y, yaw, z0=0.0):
        c, s = math.cos(yaw), math.sin(yaw)

        def local(lx, ly):
            return x + lx * c - ly * s, y + lx * s + ly * c
        if name.endswith('cube'):
            self.box(x, y, z0 + 0.025, 0.05, 0.05, 0.05, yaw, 'red')
        elif name.endswith('cylinder'):
            self.cylinder(x, y, z0 + 0.035, 0.025, 0.07, 'blue')
        elif name.startswith('book'):
            self.box(x, y, z0 + 0.015, 0.07, 0.05, 0.03, yaw, 'cream', top_color=name)   # pages on the sides
            lx, ly = local(0.0, 0.0)
            self.box(lx, ly, z0 + 0.015 + 0.0152, 0.04, 0.025, 0.0005, yaw, 'cream')              # title label
        elif name == 'teddy_bear':
            parts = [((0, 0, .030), .026, 'teddy'), ((0, 0, .068), .0188, 'teddy'), ((0, -.014, .082), .008, 'teddy'),
                     ((.004, -.03, .038), .0088, 'teddy'), ((.014, -.016, .012), .012, 'teddy'),
                     ((0, .014, .082), .008, 'teddy'), ((.004, .03, .038), .0088, 'teddy'),
                     ((.014, .016, .012), .012, 'teddy'), ((.016, 0, .064), .008, 'snout')]
            for (lx, ly, lz), r, col in parts:
                px, py = local(lx, ly)
                self.sphere(px, py, z0 + lz, r, col)
        elif name == 'toy_car':
            self.box(x, y, z0 + 0.010, 0.07, 0.035, 0.015, yaw, 'car')
            px, py = local(-0.006, 0.0)
            self.box(px, py, z0 + 0.0238, 0.0375, 0.030, 0.0125, yaw, 'car')
            for lx in (-0.0225, 0.0225):
                for ly in (-0.0180, 0.0180):
                    px, py = local(lx, ly)
                    self.box(px, py, z0 + 0.009, 0.018, 0.007, 0.018, yaw, 'dark')

    def add_bins(self):
        for (bx, by), col in BINS:
            self.box(bx, by, 0.002, 0.16, 0.16, 0.004, 0.0, col)
            for wx, wy, sx, sy in ((0, .075, .16, .01), (0, -.075, .16, .01), (.075, 0, .01, .16), (-.075, 0, .01, .16)):
                self.box(bx + wx, by + wy, 0.02, sx, sy, 0.04, 0.0, col)

    def add_arm(self, tool=(0.30, 0.0, 0.20)):
        tx, ty, tz = tool
        yaw = math.atan2(ty, tx)
        r = math.hypot(tx, ty)
        elbow = (0.45 * r * math.cos(yaw), 0.45 * r * math.sin(yaw), 0.36)
        wrist = (tx, ty, tz + 0.09)
        self.cylinder(0, 0, 0.04, 0.05, 0.08, 'orange')
        self.cylinder(0, 0, 0.10, 0.04, 0.04, 'white')
        self.line((0, 0, 0.12), elbow, 0.045, 'orange')
        self.line(elbow, wrist, 0.04, 'orange')
        self.line(wrist, (tx, ty, tz), 0.035, 'orange')

    def render(self, noise=3.0):
        img = np.zeros((480, 640, 3), np.uint8)
        img[:] = self.col('floor', 1.0)
        # table top (1 x 1 m) seen from above
        pts = np.int32([proj(sx * 0.5, sy * 0.5, 0.0) for sx, sy in ((1, 1), (1, -1), (-1, -1), (-1, 1))])
        cv2.fillConvexPoly(img, pts, self.col('table', self.top_gain))
        for _, draw in sorted(self.prims, key=lambda p: p[0]):
            draw(img)
        if noise:
            img = np.clip(img.astype(np.float32) + self.rng.normal(0, noise, img.shape), 0, 255).astype(np.uint8)
        return img
