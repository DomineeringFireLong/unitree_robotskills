"""Toy tabletop world for --sim: one cloth on an empty table, pinched at its edge and folded over.

Not physics. It exists so a fold plan can be exercised end to end without the robot: does every pinch land on
the cloth, is every edge carried across, where does the cloth end up. It says nothing about how neat the real
fold is. Rules:
  * the cloth is a flat rectangle: scene["cloth"] = {x_min, x_max, y_half, thickness} (base frame, metres);
  * a closing gripper whose TCP is over the cloth, 0-3.5 cm above the table, pinches the point under it. The
    cloth is thin, so the fingers stop at its thickness;
  * opening (> 0.5) puts the pinched point down where the TCP is. The fold line is midway between where the
    point was pinched and where it is put down: the part beyond that line, on the pinched side, flips over.
    An edge put down on the opposite edge halves the cloth; an end put down on the centre line folds that end
    to the middle;
  * a point put down on its own side of the centre line is laid back (no fold), a point put down off the cloth
    is dropped (the cloth keeps its shape), and a point pinched more than 6 cm from the edge does not fold it.
"""
from __future__ import annotations

import copy
import math
import threading

import numpy as np

GRIP_WIDTH_M = 0.09   # Dex1 inner gap when fully open (approx.)
PINCH_REACH_M = 0.035  # the TCP must be this close above the table to pinch the cloth
EDGE_REACH_M = 0.06   # a pinch further than this from the edge does not fold the cloth
LAND_SLACK_M = 0.02   # the put-down point may be this far outside the outline


def _quat_to_R(w, x, y, z):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class SimWorld:
    """One object, "cloth": rect [x0, x1, y0, y1] (its outline on the table), layers, thickness."""

    def __init__(self, scene: dict):
        self.scene = scene
        self.lock = threading.RLock()   # re-entrant: snapshot() / render() call success() while holding it
        self.reset()

    def reset(self, randomize=False, seed=None):
        sc = copy.deepcopy(self.scene)
        c = dict(sc.get("cloth") or {})
        if randomize:
            rng = np.random.default_rng(seed)
            for k in ("x_min", "x_max", "y_half"):
                if k in c:
                    c[k] = float(c[k]) + float(rng.uniform(-0.02, 0.02))
        x0, x1 = float(c.get("x_min", 0.30)), float(c.get("x_max", 0.58))
        yh = float(c.get("y_half", 0.22))
        if x1 - x0 < 0.05 or yh < 0.03:
            raise ValueError("scene cloth: need x_max - x_min >= 0.05 and y_half >= 0.03")
        with self.lock:
            self.objs = {"cloth": {"kind": "cloth", "state": "flat", "color": (232, 226, 205),
                                   "rect": [x0, x1, -yh, yh], "layers": 1,
                                   "thickness": float(c.get("thickness", 0.006))}}
            self._layout()
            self.attached = {"left": None, "right": None}
            self.grab = {"left": None, "right": None}
            self.folds = []
            self.tcp = {}
            self.grip = {}
            self.events = []

    def _layout(self):
        """Keep pos / size / R (what top() and render() read) in step with the outline and the layer count."""
        c = self.objs["cloth"]
        x0, x1, y0, y1 = c["rect"]
        h = c["thickness"] * c["layers"]
        c["size"] = np.array([x1 - x0, y1 - y0, h])
        c["pos"] = np.array([(x0 + x1) / 2, (y0 + y1) / 2, float(self.scene["table_z"]) + h / 2])
        c["R"] = np.eye(3)

    # ------------------------------------------------------------------ geometry
    def top(self, o):
        """Highest z of an object's box."""
        h = 0.5 * np.abs(o["R"]) @ o["size"]
        return float(o["pos"][2] + h[2])

    def _tool(self, side):
        t = self.tcp.get(side)
        if t is None:
            return None, None
        return np.asarray(t["pos"], float), _quat_to_R(*t["quat_wxyz"])

    def _grasp_candidate(self, side):
        p, _ = self._tool(side)
        if p is None:
            return None
        c = self.objs["cloth"]
        x0, x1, y0, y1 = c["rect"]
        tz = float(self.scene["table_z"])
        if (x0 - 0.01 <= p[0] <= x1 + 0.01 and y0 - 0.01 <= p[1] <= y1 + 0.01
                and tz - 0.005 <= p[2] <= tz + PINCH_REACH_M):
            return "cloth"
        return None

    # ------------------------------------------------------------------ hooks from the robot
    def blocker(self, side, q):
        """Called every control tick with the gripper's next position (rad, 0 = closed)."""
        with self.lock:
            name = self.attached.get(side)
            if name is None:
                name = self._grasp_candidate(side)
            if name is None:
                return q
            o = self.objs[name]
            width = o["thickness"] * (o["layers"] if self.attached.get(side) else 1)
            q_block = 5.4 * min(1.0, width / GRIP_WIDTH_M)
            return max(q, q_block)

    def sync(self, tcp: dict, grip: dict):
        """Update from a fresh robot state: pinch / hold / put down."""
        with self.lock:
            self.tcp, self.grip = tcp, grip
            for side in ("left", "right"):
                g = grip.get(side, {})
                cmd = g.get("cmd_opening")
                name = self.attached[side]
                p, _ = self._tool(side)
                closing = cmd is not None and (cmd < 0.05 or g.get("grasping"))
                if name is None and closing and g.get("opening", 0) > 0.04:
                    if self._grasp_candidate(side) and p is not None:
                        self.attached[side] = "cloth"
                        self.grab[side] = {"point": (float(p[0]), float(p[1])), "rect": list(self.objs["cloth"]["rect"])}
                        self.events.append(f"{side} pinched cloth at ({p[0]:.2f}, {p[1]:.2f})")
                elif name is not None:
                    if cmd is not None and cmd > 0.5 and not g.get("grasping") and p is not None:
                        self._release(side, (float(p[0]), float(p[1])))

    def _release(self, side, at):
        grab = self.grab[side]
        self.grab[side] = None
        self.attached[side] = None
        self.events.append(f"{side} put the cloth down at ({at[0]:.2f}, {at[1]:.2f}): {self._fold(grab, at)}")

    def _fold(self, grab, at) -> str:
        """Apply one put-down to the outline; returns what happened."""
        c = self.objs["cloth"]
        x0, x1, y0, y1 = grab["rect"]
        gx, gy = grab["point"]
        rx, ry = at
        if not (x0 - LAND_SLACK_M <= rx <= x1 + LAND_SLACK_M and y0 - LAND_SLACK_M <= ry <= y1 + LAND_SLACK_M):
            return "dropped beside the cloth, shape unchanged"
        dx, dy = abs(rx - gx), abs(ry - gy)
        if max(dx, dy) < 0.03:
            return "put back where it was pinched, no fold"
        axis = "x" if dx >= dy else "y"
        lo, hi, g, r = (x0, x1, gx, rx) if axis == "x" else (y0, y1, gy, ry)
        side = -1 if (g - lo) <= (hi - g) else 1  # which edge the pinch is nearer to
        if (r - g) * side > 0:                  # put down on the outer side of the pinch, toward its own edge
            return f"laid back toward the {axis} edge it was pinched on, no fold"
        if min(g - lo, hi - g) > EDGE_REACH_M:
            return f"pinched {min(g - lo, hi - g) * 100:.0f} cm from the {axis} edge, no fold"
        line = (g + r) / 2                       # the fold line: midway between pinch and put-down
        new_lo, new_hi = (line, hi) if side < 0 else (lo, line)
        rect, i = list(c["rect"]), (0 if axis == "x" else 2)
        if abs(rect[i] - new_lo) < 1e-6 and abs(rect[i + 1] - new_hi) < 1e-6:
            return f"{axis} fold already made by the other hand"
        if abs(rect[i] - lo) > 1e-6 or abs(rect[i + 1] - hi) > 1e-6:
            return f"clashes with an earlier {axis} fold, cloth left as it is"
        rect[i], rect[i + 1] = new_lo, new_hi
        c["rect"] = rect
        key = (axis, side)
        if key not in self.folds:
            self.folds.append(key)
            c["layers"] += 1
        self._layout()
        return (f"folded along {axis} at {(line - lo if side < 0 else hi - line) * 100:.0f} cm from the "
                f"{'near' if axis == 'x' and side < 0 else 'far' if axis == 'x' else 'right' if side < 0 else 'left'} "
                f"edge, {c['layers']} layers")

    def snapshot(self):
        with self.lock:
            c = self.objs["cloth"]
            x0, x1, y0, y1 = c["rect"]
            objs = {"cloth": {"kind": "cloth", "state": c["state"], "rect": [round(v, 4) for v in c["rect"]],
                              "size_xy": [round(x1 - x0, 4), round(y1 - y0, 4)], "layers": c["layers"],
                              "top_z": round(self.top(c), 4)}}
            return {"objects": objs, "attached": dict(self.attached), "events": list(self.events),
                    "success": self.success()}

    def success(self):
        """The toy goal of the skill's task: four layers, whichever route produced them (route A: the near edge
        folded over, then both ends folded to the centre line; route B: both long edges folded toward the
        centre line, then the near edge folded over)."""
        with self.lock:
            c = self.objs["cloth"]
            x0, x1, y0, y1 = c["rect"]
            return {"done": c["layers"] >= 4, "layers": c["layers"],
                    "folds": [f"{axis}{'+' if side > 0 else '-'}" for axis, side in self.folds],
                    "size_xy": [round(x1 - x0, 3), round(y1 - y0, 3)]}

    def render(self, w=544, h=448):
        """Top-down schematic (sim stand-in for the head camera)."""
        import cv2
        img = np.full((h, w, 3), 200, np.uint8)
        x0, x1, y0, y1 = 0.15, 0.75, 0.5, -0.5

        def px(x, y):
            return int((y - y0) / (y1 - y0) * w), int((x1 - x) / (x1 - x0) * h)

        with self.lock:
            c = self.objs["cloth"]
            cx0, cx1, cy0, cy1 = c["rect"]
            a, b = px(cx1, cy1), px(cx0, cy0)
            cv2.rectangle(img, a, b, c["color"], -1)
            cv2.rectangle(img, a, b, (120, 120, 120), 1)
            cv2.putText(img, f"cloth x{c['layers']}", (min(a[0], b[0]) + 4, min(a[1], b[1]) + 16),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1)
            for side, t in self.tcp.items():
                cv2.drawMarker(img, px(*t["pos"][:2]), (0, 0, 255) if side == "right" else (255, 0, 0),
                               cv2.MARKER_CROSS, 14, 2)
        cv2.putText(img, "SIM top view (x up, y left)", (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1)
        return img
