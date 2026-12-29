"""Simulated sensors, and the shared table of true positions they are computed from.

This is the only place where a drone process touches ground truth. On a real drone these two classes are replaced by
the lidar and camera drivers.
"""
from __future__ import annotations

import math
import random
from multiprocessing import shared_memory

import numpy as np

from .scene import Scene

# columns of the truth table, one row per node
X, Y, Z, VX, VY, VZ, YAW, STAMP, ARMED, RADIO, BATT, DEAD, CHAN, MEMBER, ROLL, PITCH = range(16)
COLS = 16


class Truth:
    """Positions of all vehicles in shared memory. Written by whoever hosts a drone, read by the simulator."""

    def __init__(self, name: str, create: bool = False):
        size = 64 * COLS * 8
        try:
            self.shm = shared_memory.SharedMemory(name=name, create=create, size=size)
        except FileExistsError:                       # a 3-D view of the previous run still holds it: use it again
            self.shm = shared_memory.SharedMemory(name=name, size=size)
        self.a = np.ndarray((64, COLS), np.float64, buffer=self.shm.buf)
        if create:
            self.a[:] = 0.0
            self.a[:, RADIO] = 1.0

    def at(self, t: float) -> np.ndarray:
        """All positions moved to the same moment. Every row was written a little earlier, each at its own time, and at
        8 m/s a tenth of a second is 0.8 m."""
        return self.a[:, :3] + self.a[:, VX:VZ + 1] * np.clip(t - self.a[:, STAMP], -0.1, 1.0)[:, None]

    def close(self) -> None:
        self.a = None
        self.shm.close()


class Lidar:
    """Spinning 2-D lidar: sees obstacles and other drones at the drone's own height."""

    def __init__(self, cfg: dict, scene: Scene, truth: Truth, me: int):
        self.scene, self.truth, self.me = scene, truth, me
        self.range, self.noise = cfg["range"], cfg["noise"]
        a = np.linspace(0, 2 * math.pi, cfg["beams"], endpoint=False)
        self.ca, self.sa = np.sin(a), np.cos(a)                       # angle clockwise from north
        self.rng = np.random.default_rng(me)

    def scan(self) -> tuple[np.ndarray, np.ndarray]:
        """(ranges, (k, 2) hit offsets east/north from the drone)."""
        t = self.truth.a
        x, y, z = t[self.me, X], t[self.me, Y], t[self.me, Z]
        near = (np.abs(t[:, Z] - z) < 1.2) & (t[:, STAMP] > 0) & (t[:, Z] > 1.0)
        near[self.me] = near[0] = False
        discs = None
        if near.any():
            d = np.hypot(t[near, X] - x, t[near, Y] - y)
            close = d < 25.0
            if close.any():
                discs = np.stack([t[near, X][close], t[near, Y][close], np.full(int(close.sum()), 0.35)], axis=1)
        r = self.scene.raycast(x, y, z, self.ca, self.sa, self.range, discs)
        hit = np.isfinite(r)
        r[hit] += self.rng.normal(0.0, self.noise, int(hit.sum()))
        return r, np.stack([self.ca[hit] * r[hit], self.sa[hit] * r[hit]], axis=1)


class Camera:
    """Downward camera with an onboard detector: finds targets inside its footprint with some probability."""

    def __init__(self, cfg: dict, scene: Scene, truth: Truth, me: int):
        self.scene, self.truth, self.me = scene, truth, me
        self.tan, self.p = math.tan(math.radians(cfg["half_fov_deg"])), cfg["p_detect"]
        self.rng = random.Random(me)

    def look(self) -> list[tuple[float, float]]:
        x, y, z = self.truth.a[self.me, :3]
        out = []
        for t in self.scene.targets:
            if math.hypot(t["x"] - x, t["y"] - y) < z * self.tan * 0.8 and self.rng.random() < self.p:
                out.append((t["x"] + self.rng.gauss(0, 1.0), t["y"] + self.rng.gauss(0, 1.0)))
        return out
