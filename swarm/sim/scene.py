"""Ground truth of the simulated site: obstacles, and the geometry queries that sensors and radio need.

Only the simulated sensors and the simulated radio channel use this module. Autonomy code never sees it:
drones know the surveyed map (`known` obstacles) and whatever their lidar reports.
"""
from __future__ import annotations

import math

import numpy as np


class Scene:
    def __init__(self, obstacles: list[dict], targets: list[dict] | None = None):
        self.obstacles = [dict(o) for o in obstacles]
        self.targets = [dict(t) for t in (targets or [])]
        self._rebuild()

    def _rebuild(self) -> None:
        box, cyl = [], []
        for o in self.obstacles:
            if o["kind"] == "box":
                a = math.radians(o.get("rot", 0))
                box.append((o["x"], o["y"], o["w"] / 2, o["d"] / 2, math.cos(a), math.sin(a), o["h"]))
            else:
                cyl.append((o["x"], o["y"], o["r"], o["h"]))
        self.box = np.array(box, float).reshape(-1, 7)
        self.cyl = np.array(cyl, float).reshape(-1, 4)

    def add(self, obstacle: dict) -> None:
        self.obstacles.append(dict(obstacle))
        self._rebuild()

    # ---- lidar -------------------------------------------------------------------------------
    def raycast(self, x: float, y: float, z: float, ca: np.ndarray, sa: np.ndarray, rng: float,
                discs: np.ndarray | None = None) -> np.ndarray:
        """Horizontal scan at height z. ca/sa are the cos/sin of each beam (east, north). Misses give inf."""
        best = np.full(ca.shape, np.inf)
        b = self.box
        if len(b):
            near = (b[:, 6] > z) & (np.hypot(b[:, 0] - x, b[:, 1] - y) - np.hypot(b[:, 2], b[:, 3]) < rng)
            if near.any():
                b = b[near]
                c, s = b[:, 4:5], b[:, 5:6]
                ox, oy = x - b[:, 0:1], y - b[:, 1:2]
                lx, ly = ox * c + oy * s, -ox * s + oy * c            # origin in the box frame
                dx, dy = ca * c + sa * s, -ca * s + sa * c            # beams in the box frame
                dx = np.where(np.abs(dx) < 1e-9, 1e-9, dx)
                dy = np.where(np.abs(dy) < 1e-9, 1e-9, dy)
                t1, t2 = (-b[:, 2:3] - lx) / dx, (b[:, 2:3] - lx) / dx
                t3, t4 = (-b[:, 3:4] - ly) / dy, (b[:, 3:4] - ly) / dy
                tin = np.maximum(np.minimum(t1, t2), np.minimum(t3, t4))
                tout = np.minimum(np.maximum(t1, t2), np.maximum(t3, t4))
                t = np.where((tout >= tin) & (tout > 0), np.maximum(tin, 0.0), np.inf)
                best = np.minimum(best, t.min(axis=0))
        c = self.cyl
        if len(c):
            c = c[(c[:, 3] > z) & (np.hypot(c[:, 0] - x, c[:, 1] - y) - c[:, 2] < rng)][:, :3]
        circles = [a for a in (c, discs) if a is not None and len(a)]
        if circles:
            c = np.concatenate(circles)
            ox, oy = c[:, 0:1] - x, c[:, 1:2] - y
            along = ox * ca + oy * sa
            off2 = ox * ox + oy * oy - along * along
            r2 = c[:, 2:3] ** 2
            t = np.where((off2 < r2) & (along > 0), along - np.sqrt(np.maximum(r2 - off2, 0.0)), np.inf)
            best = np.minimum(best, np.maximum(t, 0.0).min(axis=0))
        best[best > rng] = np.inf
        return best

    # ---- radio -------------------------------------------------------------------------------
    def blocked(self, P: np.ndarray, Q: np.ndarray) -> np.ndarray:
        """Number of obstacles cutting the straight 3-D segment P[k] -> Q[k]."""
        count = np.zeros(len(P), int)
        d = Q - P
        b = self.box
        if len(b):
            c, s = b[:, 4], b[:, 5]
            px, py = P[:, None, 0] - b[:, 0], P[:, None, 1] - b[:, 1]
            lx, ly = px * c + py * s, -px * s + py * c
            dx, dy = d[:, None, 0] * c + d[:, None, 1] * s, -d[:, None, 0] * s + d[:, None, 1] * c
            dx = np.where(np.abs(dx) < 1e-9, 1e-9, dx)
            dy = np.where(np.abs(dy) < 1e-9, 1e-9, dy)
            t1, t2 = (-b[:, 2] - lx) / dx, (b[:, 2] - lx) / dx
            t3, t4 = (-b[:, 3] - ly) / dy, (b[:, 3] - ly) / dy
            tin = np.maximum(np.maximum(np.minimum(t1, t2), np.minimum(t3, t4)), 0.0)
            tout = np.minimum(np.minimum(np.maximum(t1, t2), np.maximum(t3, t4)), 1.0)
            low = np.minimum(P[:, None, 2] + tin * d[:, None, 2], P[:, None, 2] + tout * d[:, None, 2])
            count += ((tout > tin) & (low < b[:, 6])).sum(axis=1)
        c = self.cyl
        if len(c):
            c = c[c[:, 2] > 3.0]  # thin masts and trees do not shadow a 2.4 GHz link
            fx, fy = P[:, None, 0] - c[:, 0], P[:, None, 1] - c[:, 1]
            a = (d[:, 0] ** 2 + d[:, 1] ** 2)[:, None] + 1e-9
            half = fx * d[:, None, 0] + fy * d[:, None, 1]
            disc = half ** 2 - a * (fx ** 2 + fy ** 2 - c[:, 2] ** 2)
            root = np.sqrt(np.maximum(disc, 0.0))
            tin, tout = np.maximum((-half - root) / a, 0.0), np.minimum((-half + root) / a, 1.0)
            low = np.minimum(P[:, None, 2] + tin * d[:, None, 2], P[:, None, 2] + tout * d[:, None, 2])
            count += ((disc > 0) & (tout > tin) & (low < c[:, 3])).sum(axis=1)
        return count

    # ---- collisions --------------------------------------------------------------------------
    def inside(self, x: float, y: float, z: float, margin: float = 0.0) -> str | None:
        """Id of the obstacle that contains the point, if any."""
        for o in self.obstacles:
            if z > o["h"]:
                continue
            dx, dy = x - o["x"], y - o["y"]
            if o["kind"] == "cyl":
                if dx * dx + dy * dy < (o["r"] + margin) ** 2:
                    return o["id"]
            else:
                a = math.radians(o.get("rot", 0))
                c, s = math.cos(a), math.sin(a)
                if abs(dx * c + dy * s) < o["w"] / 2 + margin and abs(-dx * s + dy * c) < o["d"] / 2 + margin:
                    return o["id"]
        return None
