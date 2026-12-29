"""Formation shapes and slot assignment.

Slots are assigned by minimising the sum of squared distances (Hungarian algorithm). Turpin, Michael and Kumar,
"CAPT: Concurrent assignment and planning of trajectories for multiple robots" (IJRR 2014) show that synchronised
straight-line motion under that assignment does not cross when start and goal spacing is large enough: more than
2 sqrt(2) times the radius, which is 5.7 m here. ORCA covers the cases outside that guarantee. When a drone drops out,
the shape is rebuilt for n-1 and assigned again.
"""
from __future__ import annotations

import math

import numpy as np

SHAPES = ["grid", "line", "vee", "wedge", "circle", "star", "cross", "sphere"]
CLOSEST = 6.0                       # m between two places: with less, the ways to new places come too close to each other
MIN_SPACING = {"sphere": 7.0}       # drones above each other need more room than drones side by side


def slots(shape: str, n: int, spacing: float) -> np.ndarray:
    """(n, 3) offsets in the formation frame: right, forward, up. Centred on the centroid."""
    s = spacing
    if n <= 0:
        return np.zeros((0, 3))
    pts: list[tuple[float, float, float]] = []
    if shape == "line":
        pts = [((i - (n - 1) / 2) * s, 0.0, 0.0) for i in range(n)]
    elif shape == "vee":
        step = s / math.sqrt(2) * 1.05
        for i in range(n):
            k = (i + 1) // 2
            pts.append(((k if i % 2 else -k) * step, -k * step, 0.0))
    elif shape == "wedge":
        row = 0
        while len(pts) < n:                             # every row stands in the gaps of the one before, the last one too
            xs = sorted(((c - row / 2) * s for c in range(row + 1)), key=lambda x: (abs(x), x))
            pts += [(x, -row * s * 0.9, 0.0) for x in xs[:n - len(pts)]]
            row += 1
    elif shape == "circle":
        r = max(s / (2 * math.sin(math.pi / n)) if n > 2 else s / 2, 0.01)
        pts = [(r * math.sin(2 * math.pi * i / n), r * math.cos(2 * math.pi * i / n), 0.0) for i in range(n)]
    elif shape == "star":
        # points spread evenly along the outline of a five-pointed star, scaled until neighbours keep the spacing
        ang = [math.pi * k / 5 for k in range(11)]
        cor = np.array([((1.0 if k % 2 == 0 else 0.45) * math.sin(a), (1.0 if k % 2 == 0 else 0.45) * math.cos(a))
                        for k, a in enumerate(ang)])
        seg = np.linalg.norm(np.diff(cor, axis=0), axis=1)
        cum = np.concatenate([[0], np.cumsum(seg)])
        u = (np.arange(n) / n) * cum[-1]
        xy = np.stack([np.interp(u, cum, cor[:, 0]), np.interp(u, cum, cor[:, 1])], axis=1)
        pts = [(x, y, 0.0) for x, y in xy * _scale(xy, s)]
    elif shape == "cross":
        arm = [(0.0, 0.0)]
        k = 1
        while len(arm) < n:
            arm += [(k * s, 0.0), (-k * s, 0.0), (0.0, k * s), (0.0, -k * s)]
            k += 1
        pts = [(x, y, 0.0) for x, y in arm[:n]]
    elif shape == "sphere":
        k = np.arange(n) + 0.5
        phi, theta = np.arccos(1 - 2 * k / n), math.pi * (1 + 5 ** 0.5) * k
        p = np.stack([np.cos(theta) * np.sin(phi), np.sin(theta) * np.sin(phi), np.cos(phi)], axis=1)
        pts = [tuple(v) for v in p * _scale(p, s)]
    else:  # grid
        cols = math.ceil(math.sqrt(n))
        for i in range(n):
            r, c = divmod(i, cols)
            m = cols if (r + 1) * cols <= n else n - r * cols
            pts.append(((c - (m - 1) / 2) * s, -r * s, 0.0))
    out = np.array(pts, float)
    return out - out.mean(axis=0)


def _scale(p: np.ndarray, spacing: float) -> float:
    """Factor that brings the closest pair of points to `spacing`."""
    if len(p) < 2:
        return 1.0
    d = np.linalg.norm(p[:, None] - p[None], axis=2)
    np.fill_diagonal(d, np.inf)
    return spacing / max(d.min(), 1e-6)


def rotate(offsets: np.ndarray, heading_deg: float) -> np.ndarray:
    """Formation frame -> ENU for a formation facing `heading_deg`."""
    a = math.radians(heading_deg)
    c, s = math.cos(a), math.sin(a)
    out = offsets.copy()
    out[:, 0] = offsets[:, 0] * c + offsets[:, 1] * s
    out[:, 1] = -offsets[:, 0] * s + offsets[:, 1] * c
    return out


def hungarian(cost: np.ndarray) -> np.ndarray:
    """Optimal assignment for an (n, m) cost matrix with n <= m. Returns the column of each row. O(n^2 m)."""
    n, m = cost.shape
    if n > m:
        raise ValueError("needs at least as many columns as rows")
    a = np.zeros((n + 1, m + 1))
    a[1:, 1:] = cost
    u, v = np.zeros(n + 1), np.zeros(m + 1)
    match, way = np.zeros(m + 1, int), np.zeros(m + 1, int)
    for i in range(1, n + 1):
        match[0] = i
        j0 = 0
        minv = np.full(m + 1, np.inf)
        used = np.zeros(m + 1, bool)
        while True:
            used[j0] = True
            i0 = match[j0]
            cur = a[i0] - u[i0] - v
            better = ~used & (cur < minv)
            better[0] = False
            minv[better] = cur[better]
            way[better] = j0
            free = np.where(used, np.inf, minv)
            free[0] = np.inf
            j1 = int(np.argmin(free))
            delta = free[j1]
            u[match[used]] += delta
            v[used] -= delta
            minv[~used] -= delta
            j0 = j1
            if match[j0] == 0:
                break
        while j0:
            j1 = way[j0]
            match[j0] = match[j1]
            j0 = j1
    out = np.empty(n, int)
    out[match[1:][match[1:] > 0] - 1] = np.nonzero(match[1:] > 0)[0]
    return out


def assign(positions: np.ndarray, goals: np.ndarray) -> np.ndarray:
    """Goal index for each position, minimising total squared distance."""
    d = positions[:, None, :] - goals[None, :, :]
    return hungarian((d * d).sum(axis=2))
