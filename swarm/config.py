"""Configuration, shared clock and coordinate helpers.

Coordinates used everywhere above the autopilot link are local ENU metres: x east, y north, z up,
relative to the pad area. Headings are compass degrees (0 = north, clockwise).
"""
from __future__ import annotations

import ctypes
import json
import math
import os
import pathlib
import socket
import sys
import time
import tomllib

ROOT = pathlib.Path(__file__).resolve().parent.parent
GCS_ID = 0
M_PER_DEG = 111318.84502145034  # ArduPilot's LOCATION_SCALING_FACTOR * 1e7

# A second swarm can run beside the first one (launch --instance 1): own ports, own files, own web address.
INSTANCE = int(os.environ.get("SWARM_INSTANCE", "0"))
RUN = ROOT / "sitl" / (f"run{INSTANCE}" if INSTANCE else "run")
TRUTH = f"swarm_truth{INSTANCE or ''}"

# UDP ports on localhost
_P = 1000 * INSTANCE
PORT_FC = 14600 + _P        # + drone id: autopilot <-> companion agent
PORT_WORLD = 15000 + _P     # radio medium
PORT_SIMCTL = 15001 + _P    # fault injection (JSON)
PORT_LAUNCH = 15002 + _P    # process supervisor (JSON)
PORT_GCS = 15099 + _P       # ground station's radio
PORT_WORKER = 15100 + _P    # + worker index: radio of the drones hosted there

_T0 = float(os.environ.get("SWARM_T0", "0"))


def now() -> float:
    """Seconds since launch, identical in every process. Stands in for GPS time on real drones."""
    return time.perf_counter() - _T0


def udp_socket(port: int, buffer: int = 1 << 22) -> socket.socket:
    """Non-blocking UDP socket on localhost."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, buffer)
    s.bind(("127.0.0.1", port))
    s.setblocking(False)
    if sys.platform == "win32":               # do not raise on recv because some peer was restarting (SIO_UDP_CONNRESET)
        off, got = ctypes.c_ulong(0), ctypes.c_ulong(0)
        ctypes.WinDLL("ws2_32").WSAIoctl(ctypes.c_size_t(s.fileno()), ctypes.c_ulong(0x9800000C), ctypes.byref(off), 4, None, 0,
                                         ctypes.byref(got), None, None)
    return s


class Config(dict):
    """TOML sections as attributes: cfg.flight['cruise'], plus derived values."""

    def __init__(self, path: pathlib.Path | None = None, **override):
        data = tomllib.loads((path or ROOT / "config" / "swarm.toml").read_text(encoding="utf-8"))
        super().__init__(data)
        self.__dict__.update(data)
        self.n = int(override.get("n") or os.environ.get("SWARM_N") or data["swarm"]["drones"])
        self.web_port = data["swarm"]["web_port"] + INSTANCE
        self.workers = min(int(override.get("workers") or os.environ.get("SWARM_WORKERS") or data["swarm"]["workers"]), self.n)
        if not 1 <= self.n <= 62:
            raise ValueError("swarm.drones must be between 1 and 62")
        self.scene = json.loads((ROOT / "config" / "scene.json").read_text(encoding="utf-8"))

    def pad(self, i: int) -> tuple[float, float]:
        """East/north position of drone i's launch pad."""
        cols, gap = self.pads["cols"], self.pads["spacing"]
        rows = math.ceil(self.n / cols)
        r, c = divmod(i - 1, cols)
        return (c - (cols - 1) / 2) * gap, (r - (rows - 1) / 2) * gap

    def worker_of(self, i: int) -> int:
        return (i - 1) % self.workers

    def to_latlon(self, x: float, y: float) -> tuple[float, float]:
        lat0, lon0 = self.site["lat"], self.site["lon"]
        return lat0 + y / M_PER_DEG, lon0 + x / (M_PER_DEG * math.cos(math.radians(lat0)))

    def to_xy(self, lat: float, lon: float) -> tuple[float, float]:
        lat0, lon0 = self.site["lat"], self.site["lon"]
        return (lon - lon0) * M_PER_DEG * math.cos(math.radians(lat0)), (lat - lat0) * M_PER_DEG


def callsign(i: int) -> str:
    return "GCS" if i == GCS_ID else f"D{i:02d}"
