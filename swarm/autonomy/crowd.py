"""Getting in and out of a formation.

Drones that keep their place in a formation stand closer together than another drone may pass between them. One that has
to leave from the middle (empty battery, new order) or comes back to its place is therefore walled in at that height.
The way out is the third dimension: straight up or down, across below or above the others, and up or down again at the
end. Where the vertical way is closed as well, as inside a sphere, the way leads around the outside.

`next_point` plans this from scratch every time it is asked, from where everybody is now, and returns only the next
point. The avoidance layer still checks every command; this module makes sure that it does not have to stop anybody.
"""
from __future__ import annotations

import math

import numpy as np

SIDE = 4.6          # sideways room next to a drone at my height (the avoidance layer insists on a little over 4 m)
COLUMN = 4.8        # sideways room to climb or sink past a drone
LEVEL = 5.2         # drones this much higher or lower do not matter for flying across
STACK = 7.2         # nobody climbs or sinks closer than this towards a drone in the same column
FAR = 30.0          # drones further from the direct way than this are ignored
HEIGHTS = np.arange(6.0, 111.0, 2.0)


def _to_segment(c: np.ndarray, ax, ay, bx, by) -> np.ndarray:
    """Horizontal distance of every drone to the line from a to b."""
    dx, dy = bx - ax, by - ay
    l2 = dx * dx + dy * dy
    t = np.clip(((c[:, 0] - ax) * dx + (c[:, 1] - ay) * dy) / l2, 0.0, 1.0) if l2 > 1e-6 else np.zeros(len(c))
    return np.hypot(c[:, 0] - ax - t * dx, c[:, 1] - ay - t * dy)


def travel_height(a, b, c: np.ndarray, prefer: float, floor: float = 0.0) -> tuple[float, float] | None:
    """(cost, height) of the best way "vertical at a, across, vertical at b" past the drones c, or None if there is none."""
    h = np.concatenate([[prefer, a[2], b[2]], HEIGHTS])
    h = h[h >= max(floor, 5.0)][:, None]
    if not len(h):
        return None
    z = c[:, 2]
    at_a, at_b = np.hypot(c[:, 0] - a[0], c[:, 1] - a[1]) < COLUMN, np.hypot(c[:, 0] - b[0], c[:, 1] - b[1]) < COLUMN
    bad = (_to_segment(c, a[0], a[1], b[0], b[1]) < SIDE) & (np.abs(z - h) < LEVEL)
    bad |= at_a & (h > a[2] + 0.5) & (z > a[2] + 0.5) & (z < h + STACK)
    bad |= at_a & (h < a[2] - 0.5) & (z < a[2] - 0.5) & (z > h - STACK)
    bad |= at_b & (b[2] > h + 0.5) & (z > h + 0.5) & (z < b[2] + LEVEL)
    bad |= at_b & (b[2] < h - 0.5) & (z < h - 0.5) & (z > b[2] - LEVEL)
    h = h[~bad.any(axis=1), 0]
    if not len(h):
        return None
    cost = np.abs(h - a[2]) + np.abs(h - b[2]) + 2.0 * np.abs(h - prefer) + 2.0 * np.maximum(15.0 - h, 0.0)
    k = int(np.argmin(cost))
    return float(cost[k]) + math.hypot(b[0] - a[0], b[1] - a[1]) * 0.3, float(h[k])


def _first_leg(a, b, c: np.ndarray, h: float) -> tuple[float, float, float]:
    """Straight for b while changing height if that is free, otherwise up or down first."""
    if math.hypot(b[0] - a[0], b[1] - a[1]) < 1.5:
        return b
    lo, hi = min(a[2], h) - LEVEL + 0.5, max(a[2], h) + LEVEL - 0.5
    beside = _to_segment(c, a[0], a[1], b[0], b[1]) < SIDE
    if (beside & (c[:, 2] > lo) & (c[:, 2] < hi)).any():
        return a[0], a[1], h
    return b[0], b[1], h


class WayThrough:
    """Finds the next point on the way from a to b past drones that stay where they are."""

    def __init__(self):
        self.around: tuple | None = None        # a spot that is free from top to bottom, and the height to go there at
        self.t_search = -99.0

    def next_point(self, now: float, a, b, crowd: np.ndarray, prefer: float, floor=lambda x, y: 0.0) -> tuple[float, float, float]:
        """a and b are (x, y, z), crowd is an (n, 3) array of positions, prefer the usual travelling height and floor(x, y)
        the lowest height that is free of buildings at a place."""
        c = crowd[_to_segment(crowd, a[0], a[1], b[0], b[1]) < FAR] if len(crowd) else crowd
        if not len(c):
            return (b[0], b[1], prefer) if math.hypot(b[0] - a[0], b[1] - a[1]) > 1.5 else b
        fa = min(floor(a[0], a[1]), a[2])
        low = max(fa, min(floor(b[0], b[1]), max(b[2], prefer)))
        best = travel_height(a, b, c, prefer, low)
        if best:
            return _first_leg(a, b, c, best[1])
        # no single height will do: go around, through a spot that is free from top to bottom
        if now - self.t_search > 1.0 or self.around is None:
            self.t_search, self.around = now, self.search(a, b, c, prefer, floor, fa, low)
        if self.around is None:
            return b[0], b[1], prefer
        p, h = self.around
        if math.dist(a[:2], p) < 1.5:
            return (*p, prefer)
        best = travel_height(a, (*p, h), c, h, fa)
        return _first_leg(a, (*p, h), c, best[1] if best else h)

    @staticmethod
    def search(a, b, c: np.ndarray, prefer: float, floor, fa: float, low: float) -> tuple | None:
        x0, y0 = min(c[:, 0].min(), a[0]) - 9.0, min(c[:, 1].min(), a[1]) - 9.0
        x1, y1 = max(c[:, 0].max(), a[0]) + 9.0, max(c[:, 1].max(), a[1]) + 9.0
        step = max(2.5, math.sqrt((x1 - x0) * (y1 - y0) / 2500.0))
        px, py = (g.ravel() for g in np.meshgrid(np.arange(x0, x1, step), np.arange(y0, y1, step)))
        free = np.hypot(px[:, None] - c[:, 0], py[:, None] - c[:, 1]).min(axis=1) > COLUMN + 0.7
        px, py = px[free], py[free]
        length = np.hypot(px - a[0], py - a[1]) + 0.5 * np.hypot(px - b[0], py - b[1])
        found, cost = None, math.inf
        for k in np.argsort(length)[:100]:
            p = (float(px[k]), float(py[k]))
            f = floor(*p)
            out = travel_height(a, (*p, a[2]), c, a[2], max(fa, f))
            if out is None or out[0] >= cost:
                continue
            on = travel_height((*p, out[1]), b, c, prefer, max(low, f))
            if on and out[0] + on[0] < cost:
                found, cost = (p, out[1]), out[0] + on[0]
        return found
