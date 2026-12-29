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


def travel_heights(a: np.ndarray, b: np.ndarray, c: np.ndarray, prefer: np.ndarray, floor: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """The best way "vertical at a, across, vertical at b" past the drones c, for many ways at once: a and b are (m, 3), prefer and
    floor (m,). Returns (cost, height) of each, the cost is infinite where there is no way."""
    h = np.concatenate([np.stack([prefer, a[:, 2], b[:, 2]], axis=1), np.broadcast_to(HEIGHTS, (len(a), len(HEIGHTS)))], axis=1)
    x, y, z = c[None, :, 0], c[None, :, 1], c[:, 2]
    ax, ay, bx, by = a[:, :1], a[:, 1:2], b[:, :1], b[:, 1:2]
    dx, dy = bx - ax, by - ay
    t = np.clip(((x - ax) * dx + (y - ay) * dy) / np.maximum(dx * dx + dy * dy, 1e-6), 0.0, 1.0)
    beside = np.hypot(x - ax - t * dx, y - ay - t * dy)[:, None] < SIDE
    at_a, at_b = np.hypot(x - ax, y - ay)[:, None] < COLUMN, np.hypot(x - bx, y - by)[:, None] < COLUMN
    k, az, bz = h[:, :, None], a[:, 2, None, None], b[:, 2, None, None]
    bad = beside & (np.abs(z - k) < LEVEL)
    bad |= at_a & (k > az + 0.5) & (z > az + 0.5) & (z < k + STACK)
    bad |= at_a & (k < az - 0.5) & (z < az - 0.5) & (z > k - STACK)
    bad |= at_b & (bz > k + 0.5) & (z > k + 0.5) & (z < bz + LEVEL)
    bad |= at_b & (bz < k - 0.5) & (z < k - 0.5) & (z > bz - LEVEL)
    cost = np.abs(h - a[:, 2:]) + np.abs(h - b[:, 2:]) + 2.0 * np.abs(h - prefer[:, None]) + 2.0 * np.maximum(15.0 - h, 0.0)
    cost[bad.any(axis=2) | (h < np.maximum(floor, 5.0)[:, None])] = np.inf
    row, best = np.arange(len(a)), cost.argmin(axis=1)
    return cost[row, best] + 0.3 * np.hypot(dx, dy)[:, 0], h[row, best]


def travel_height(a, b, c: np.ndarray, prefer: float, floor: float = 0.0) -> tuple[float, float] | None:
    """(cost, height) of the best way from a to b, or None if there is none."""
    cost, h = travel_heights(np.array([a], float), np.array([b], float), c, np.array([prefer], float), np.array([floor], float))
    return (float(cost[0]), float(h[0])) if np.isfinite(cost[0]) else None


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
        near = np.argsort(length)[:100]
        if not len(near):
            return None
        there = np.stack([px[near], py[near], np.full(len(near), a[2])], axis=1)
        ground = np.array([floor(x, y) for x, y, _ in there.tolist()], float)
        out, there[:, 2] = travel_heights(np.tile(np.array(a, float), (len(near), 1)), there, c, there[:, 2], np.maximum(ground, fa))
        on, _ = travel_heights(there, np.tile(np.array(b, float), (len(near), 1)), c, np.full(len(near), float(prefer)), np.maximum(ground, low))
        k = int(np.argmin(out + on))
        return ((float(there[k, 0]), float(there[k, 1])), float(there[k, 2])) if np.isfinite(out[k] + on[k]) else None
