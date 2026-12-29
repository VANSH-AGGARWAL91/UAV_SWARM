"""Onboard mission planning.

* `survey_tasks` turns "look at this area" into coverage cells and relay posts. It is deterministic, so every drone
  derives the identical task list from the same signed order and nobody has to hand out waypoints.
* `AirspaceMap` is the drone's own picture of what is in the way: the surveyed map, no-fly zones, and obstacles any
  drone has detected with its lidar. Paths around them come from A* with line-of-sight shortening.
"""
from __future__ import annotations

import heapq
import math

import numpy as np

from .cbba import FOREVER, INSPECT, RELAY, SURVEY, VISIT, Task

MAX_CELLS = 140
LANE = 10.0


def survey_tasks(order: dict, gcs: tuple[float, float], speed: float, relay_spacing: float, redundancy: int) -> list[Task]:
    """Relay posts between the ground station and the area, then lawnmower cells covering the area."""
    x0, y0, x1, y1 = order["area"]
    alt = float(order["alt"])
    x0, x1, y0, y1 = min(x0, x1), max(x0, x1), min(y0, y1), max(y0, y1)
    w, h = max(x1 - x0, 1.0), max(y1 - y0, 1.0)
    cell = max(30.0, math.sqrt(w * h / MAX_CELLS))
    nx, ny = max(1, round(w / cell)), max(1, round(h / cell))
    cw, ch = w / nx, h / ny
    out: list[Task] = []
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    dist = math.hypot(cx - gcs[0], cy - gcs[1])
    hops = int(dist // relay_spacing)
    ux, uy = (cx - gcs[0]) / max(dist, 1.0), (cy - gcs[1]) / max(dist, 1.0)
    for i in range(hops):
        f = dist * (i + 1) / (hops + 1)
        for r in range(redundancy):
            side = (r - (redundancy - 1) / 2) * 24.0
            out.append(Task(1000 + i * 10 + r, RELAY, gcs[0] + ux * f - uy * side, gcs[1] + uy * f + ux * side,
                            FOREVER, 900.0, alt + 20.0))
    for iy in range(ny):
        for ix in range(nx):
            ax, ay = x0 + ix * cw, y0 + iy * ch
            path = lawnmower(ax, ay, cw, ch, LANE)
            length = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
            out.append(Task(iy * nx + ix, SURVEY, ax + cw / 2, ay + ch / 2, length / speed + 0.8 * len(path), 100.0, alt, path))
    return out


def lawnmower(x: float, y: float, w: float, h: float, lane: float) -> list[tuple[float, float]]:
    """Parallel passes along the longer side of a w x h cell whose corner is (x, y)."""
    swap = h > w
    a, b = (h, w) if swap else (w, h)
    lanes = max(1, math.ceil(b / lane))
    pts = []
    for i in range(lanes):
        v = b * (i + 0.5) / lanes
        ends = [(lane / 2, v), (max(a - lane / 2, lane / 2), v)]
        pts += ends if i % 2 == 0 else ends[::-1]
    return [(x + (q if swap else p), y + (p if swap else q)) for p, q in pts]


def popup_task(key: int, kind: int, x: float, y: float, alt: float) -> Task:
    """A task created in flight: inspect something a drone found, or visit a point the operator clicked."""
    if kind == INSPECT:
        ring = [(x + 12 * math.sin(a), y + 12 * math.cos(a)) for a in np.linspace(0, 2 * math.pi, 9)]
        return Task(key, INSPECT, x, y, 18.0, 300.0, max(alt - 5.0, 15.0), ring)
    return Task(key, VISIT, x, y, 6.0, 250.0, alt, [(x, y)])


def popup_key(x: float, y: float, kind: int) -> int:
    """Same place, same key: two drones that find the same thing create one task."""
    return 0x10000 + (kind << 24) + ((round(x / 16) + 128) << 8) + (round(y / 16) + 128)


class AirspaceMap:
    RES = 5.0
    CLEARANCE = 4.0        # vertical margin over a roof
    WALL = 999.0

    def __init__(self, bounds, known: list[dict], inflate: float):
        self.x0, self.y0, x1, y1 = bounds
        self.nx, self.ny = int((x1 - self.x0) / self.RES), int((y1 - self.y0) / self.RES)
        self.inflate = inflate
        gx = self.x0 + (np.arange(self.nx) + 0.5) * self.RES
        gy = self.y0 + (np.arange(self.ny) + 0.5) * self.RES
        self.gx, self.gy = np.meshgrid(gx, gy)
        self.known = np.zeros((self.ny, self.nx), np.float32)
        for o in known:
            m = self._footprint(o, inflate)
            self.known[m] = np.maximum(self.known[m], o["h"])
        self.zones: dict[int, tuple] = {}
        self.cells: dict[int, float] = {}        # detected obstacles: cell index -> height it was seen at
        self.version: dict[int, int] = {}
        self._refresh()

    def _footprint(self, o: dict, grow: float) -> np.ndarray:
        dx, dy = self.gx - o["x"], self.gy - o["y"]
        if o["kind"] == "cyl":
            return dx * dx + dy * dy < (o["r"] + grow) ** 2
        a = math.radians(o.get("rot", 0))
        c, s = math.cos(a), math.sin(a)
        return (np.abs(dx * c + dy * s) < o["w"] / 2 + grow) & (np.abs(-dx * s + dy * c) < o["d"] / 2 + grow)

    def _refresh(self) -> None:
        self.height = self.known.copy()
        for x0, y0, x1, y1 in self.zones.values():
            g = self.inflate
            m = (self.gx > x0 - g) & (self.gx < x1 + g) & (self.gy > y0 - g) & (self.gy < y1 + g)
            self.height[m] = self.WALL
        for cell, z in self.cells.items():
            if z > 0:
                self._stamp(cell, z)
        self._blocked: dict[int, tuple[np.ndarray, bytes]] = {}

    def _stamp(self, cell: int, z: float) -> None:
        iy, ix = divmod(cell, self.nx)
        r = 1
        block = self.height[max(iy - r, 0):iy + r + 1, max(ix - r, 0):ix + r + 1]
        np.maximum(block, z + 8.0, out=block)

    # ---- updates -----------------------------------------------------------------------------
    def set_zone(self, zid: int, rect: tuple | None) -> None:
        if rect is None:
            self.zones.pop(zid, None)
        else:
            x0, y0, x1, y1 = rect
            self.zones[zid] = (min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1))
        self._refresh()

    def cell_of(self, x: float, y: float) -> int | None:
        ix, iy = int((x - self.x0) // self.RES), int((y - self.y0) // self.RES)
        return iy * self.nx + ix if 0 <= ix < self.nx and 0 <= iy < self.ny else None

    def cell_center(self, cell: int) -> tuple[float, float]:
        iy, ix = divmod(cell, self.nx)
        return self.x0 + (ix + 0.5) * self.RES, self.y0 + (iy + 0.5) * self.RES

    def unexplained(self, pts: np.ndarray, z: float) -> tuple[np.ndarray, np.ndarray]:
        """(cell of each point, True where the surveyed map has nothing solid at height z)."""
        ix = ((pts[:, 0] - self.x0) // self.RES).astype(int)
        iy = ((pts[:, 1] - self.y0) // self.RES).astype(int)
        ok = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
        ok[ok] = self.known[iy[ok], ix[ok]] <= z - 1.0
        return iy * self.nx + ix, ok

    def add_detected(self, cell: int, z: float) -> bool:
        """Own sensors see something solid in this cell up to height z. True if that is news."""
        if self.cells.get(cell, 0.0) >= z - 6.0:
            return False
        return self.merge(cell, z, (self.version.get(cell, 0) + 1) & 0xFF)

    def clear(self, cell: int) -> bool:
        """Own sensors look straight through a cell that was reported as solid."""
        return self.cells.get(cell, 0.0) > 0 and self.merge(cell, 0.0, (self.version[cell] + 1) & 0xFF)

    def merge(self, cell: int, z: float, version: int) -> bool:
        """Apply an update, own or received. The newest version of each cell wins, so everyone ends up with the same map."""
        if not 0 <= cell < self.nx * self.ny:
            return False
        have, ahead = self.cells.get(cell, -1.0), (version - self.version.get(cell, 0)) & 0xFF
        if not (0 < ahead < 128 or (ahead == 0 and z > have)):
            return False
        self.cells[cell], self.version[cell] = z, version
        if 0 < z >= have:
            self._stamp(cell, z)
            self._blocked.clear()
        elif z < have:
            self._refresh()
        return True

    # ---- queries -----------------------------------------------------------------------------
    def _grid(self, z: float) -> tuple[np.ndarray, bytes]:
        q = int(z // 2)
        if q not in self._blocked:
            b = self.height > max(q * 2 - self.CLEARANCE, 0.5)          # bare ground is never in the way
            b[0, :] = b[-1, :] = b[:, 0] = b[:, -1] = True
            self._blocked[q] = (b, b.tobytes())
        return self._blocked[q]

    def is_blocked(self, x: float, y: float, z: float) -> bool:
        cell = self.cell_of(x, y)
        return cell is None or self._grid(z)[1][cell] != 0

    def lowest_free(self, x: float, y: float) -> float:
        """The lowest height at which nothing solid is in the way at a place."""
        cell = self.cell_of(x, y)
        h = self.WALL if cell is None else float(self.height[divmod(cell, self.nx)])
        return 0.0 if h <= 0.5 else h + self.CLEARANCE + 2.0

    def line_free(self, ax, ay, bx, by, z, skip: float = 0.0) -> bool:
        d = math.hypot(bx - ax, by - ay)
        n = int(d / 2.0) + 2
        t = np.linspace(0.0, 1.0, n)
        if skip:
            t = t[t * d >= skip]
            if not len(t):
                return True
        ix = ((ax + (bx - ax) * t - self.x0) / self.RES).astype(int)
        iy = ((ay + (by - ay) * t - self.y0) / self.RES).astype(int)
        if ix.min() < 0 or iy.min() < 0 or ix.max() >= self.nx or iy.max() >= self.ny:
            return False
        return not self._grid(z)[0][iy, ix].any()

    def nearest_free(self, x: float, y: float, z: float, margin: float = 0.0) -> tuple[float, float]:
        if not self.is_blocked(x, y, z):
            return x, y
        free = ~self._grid(z)[0]
        d = np.where(free, (self.gx - x) ** 2 + (self.gy - y) ** 2, np.inf)
        iy, ix = np.unravel_index(int(np.argmin(d)), d.shape)
        return float(self.gx[iy, ix]), float(self.gy[iy, ix])

    def plan(self, ax, ay, bx, by, z) -> list[tuple[float, float]]:
        """Waypoints from a to b at height z (without a). Falls back to the straight line if there is no route."""
        bx, by = self.nearest_free(bx, by, z)
        if self.line_free(ax, ay, bx, by, z):
            return [(bx, by)]
        sx, sy = self.nearest_free(ax, ay, z)
        start, goal = self.cell_of(sx, sy), self.cell_of(bx, by)
        blocked, nx = self._grid(z)[1], self.nx
        gy, gx = divmod(goal, nx)
        steps = [(1, 1.0, 1, 0), (-1, 1.0, -1, 0), (nx, 1.0, 0, 1), (-nx, 1.0, 0, -1),
                 (nx + 1, 1.4142, 1, 1), (nx - 1, 1.4142, -1, 1), (-nx + 1, 1.4142, 1, -1), (-nx - 1, 1.4142, -1, -1)]
        g = {start: 0.0}
        came: dict[int, int] = {}
        done = set()
        heap = [(0.0, start)]
        while heap:
            _, cur = heapq.heappop(heap)
            if cur == goal:
                break
            if cur in done:
                continue
            done.add(cur)
            cy, cx = divmod(cur, nx)
            gc = g[cur]
            for off, cost, dx, dy in steps:
                nb = cur + off
                if blocked[nb] or nb in done:
                    continue
                if dx and dy and (blocked[cur + dx] or blocked[cur + dy * nx]):
                    continue
                ng = gc + cost
                if ng < g.get(nb, 1e18):
                    g[nb] = ng
                    came[nb] = cur
                    hx, hy = abs(cx + dx - gx), abs(cy + dy - gy)
                    heapq.heappush(heap, (ng + 1.1 * (max(hx, hy) + 0.4142 * min(hx, hy)), nb))
        else:
            return [(bx, by)]
        chain = [goal]
        while chain[-1] != start:
            chain.append(came[chain[-1]])
        pts = [self.cell_center(c) for c in reversed(chain)]
        pts[0], pts[-1] = (sx, sy), (bx, by)
        out, i = [], 0
        while i < len(pts) - 1:                 # keep only the corners that are really needed
            j = len(pts) - 1
            while j > i + 1 and not self.line_free(*pts[i], *pts[j], z):
                j -= 1
            out.append(pts[j])
            i = j
        return out
