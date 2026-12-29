"""The simulated world: radio propagation, collisions and fault injection.

Everything in here is replaced by reality on real drones. It decides which frames reach whom from positions, buildings
in the way, interference and channel, and it is the referee: it measures true separation and wrecks drones that touch.
"""
from __future__ import annotations

import json
import math
import os
import random
import select
import struct
from collections import deque

import numpy as np

from ..config import PORT_GCS, PORT_LAUNCH, PORT_SIMCTL, PORT_WORKER, PORT_WORLD, TRUTH, Config, callsign, now, udp_socket
from ..mesh.security import HDR
from ..worker import fine_timer
from . import sensors as tt
from .scene import Scene

ROGUE = 63
HIT_DRONE, NEAR_MISS = 0.7, 2.0


class World:
    def __init__(self):
        self.cfg = cfg = Config()
        self.n = cfg.n + 1
        self.truth = tt.Truth(TRUTH, create=True)
        self.truth.a[0, :3] = cfg.site["gcs"]
        self.truth.a[0, tt.STAMP] = 1
        self.scene = Scene(cfg.scene["obstacles"], cfg.scene["targets"])
        self.radio, self.ctl = udp_socket(PORT_WORLD), udp_socket(PORT_SIMCTL)
        self.rng = np.random.default_rng(cfg.swarm.get("seed", 1))
        s = self.rng.normal(0.0, cfg.radio["shadow_sigma"], (64, 64))
        self.shadow = (s + s.T) / math.sqrt(2)
        self.p_ok = np.zeros((64, 64))
        self.rssi = np.full((64, 64), -120.0)
        self.noise = np.full(64, cfg.radio["noise_dbm"])
        self.jammers: list[dict] = []
        self.rogue: dict | None = None
        self.captured: deque = deque(maxlen=600)
        self.extra = 0
        self.jam_id = 0
        self.prev: np.ndarray | None = None
        self.events: list = []
        self.air = np.zeros(8)
        self.stats = {"min_sep": None, "min_sep_ever": None, "near": 0, "collisions": 0, "frames": 0, "lost": 0, "load": 0.0}
        self.near_pairs: dict[tuple[int, int], float] = {}
        self.falling: dict[int, float] = {}

    # ---- radio -------------------------------------------------------------------------------
    def update_links(self) -> None:
        r, a = self.cfg.radio, self.truth.a
        P = a[:, :3].copy()
        P[1:, 2] += 0.4
        alive = (a[:, tt.RADIO] > 0) & (a[:, tt.DEAD] == 0) & (a[:, tt.STAMP] > 0)
        alive[self.n:] = False
        if self.rogue:
            P[ROGUE], alive[ROGUE] = (self.rogue["x"], self.rogue["y"], 12.0), True
        ids = np.nonzero(alive)[0]
        iu, ju = np.triu_indices(len(ids), 1)
        i, j = ids[iu], ids[ju]
        d = np.linalg.norm(P[i] - P[j], axis=1)
        loss = r["path_loss_1m"] + 10 * r["path_loss_exp"] * np.log10(np.maximum(d, 1.0)) + self.shadow[i, j]
        near = d < 600
        if near.any():
            loss[near] += r["building_loss"] * np.minimum(self.scene.blocked(P[i[near]], P[j[near]]), 3)
        rx = r["tx_dbm"] + r["antenna_dbi"] - loss
        self.rssi[:] = -120.0
        self.rssi[i, j] = self.rssi[j, i] = rx
        chan = a[:, tt.CHAN]
        lin = np.full(64, 10 ** (r["noise_dbm"] / 10))
        for jam in self.jammers:
            hit = np.ones(64, bool) if jam["chan"] is None else chan == jam["chan"]
            dj = np.linalg.norm(P - (jam["x"], jam["y"], 5.0), axis=1)
            pj = jam["dbm"] - r["path_loss_1m"] - 10 * r["path_loss_exp"] * np.log10(np.maximum(dj, 1.0))
            lin += np.where(hit, 10 ** (pj / 10), 0.0)
        self.noise = 10 * np.log10(lin)
        snr = self.rssi - self.noise[None, :]
        self.p_ok = np.where(self.rssi > -119, 1 / (1 + np.exp(-(snr - r["snr50"]) / r["snr_width"])), 0.0)

    def deliver(self, tx: int, dst: int, chan: int, frame: bytes) -> None:
        self.stats["frames"] += 1
        self.air[chan % 8] += len(frame) * 8 / (self.cfg.radio["phy_mbps"] * 1e6) + 150e-6
        p = self.p_ok[tx, :self.n]
        p = np.where(self.truth.a[:self.n, tt.CHAN] == chan, p, 0.0)
        if dst != 255:                          # unicast: the MAC layer retries up to three times
            q = 1 - (1 - p[dst]) ** 4 if dst < self.n else 0.0
            ids = [dst] if self.rng.random() < q else []
            self.stats["lost"] += not ids
        else:
            ids = np.nonzero(self.rng.random(self.n) < p)[0].tolist()
        groups: dict[int, list[int]] = {}
        for i in ids:
            groups.setdefault(PORT_GCS if i == 0 else PORT_WORKER + self.cfg.worker_of(i), []).append(i)
        for port, members in groups.items():
            head = b"R" + bytes([len(members)]) + b"".join(struct.pack("<Bb", i, max(-120, int(self.rssi[tx, i]))) for i in members)
            self.radio.sendto(head + frame, ("127.0.0.1", port))

    def phy_status(self) -> None:
        for w in range(self.cfg.workers):
            ids = [i for i in range(1, self.n) if self.cfg.worker_of(i) == w]
            self.radio.sendto(b"P" + b"".join(struct.pack("<Bb", i, int(self.noise[i])) for i in ids), ("127.0.0.1", PORT_WORKER + w))
        self.radio.sendto(b"P" + struct.pack("<Bb", 0, int(self.noise[0])), ("127.0.0.1", PORT_GCS))

    def attack(self) -> None:
        """A transmitter that has recorded traffic but owns no keys: replays, forged orders, fake join requests."""
        if self.captured and random.random() < 0.6:
            t, f = self.captured[0]
            if now() - t > 4.0:
                self.captured.popleft()
                for c in {int(c) for c in self.truth.a[:self.n, tt.CHAN]}:
                    self.deliver(ROGUE, 255, c, f)
        kind = random.choice((2, 4, 0))
        body = os.urandom(120) if kind else os.urandom(199)
        f = HDR.pack(kind, random.randrange(self.n), 1 if kind else 0, int(now() * 1e6)) + body
        for c in {int(c) for c in self.truth.a[:self.n, tt.CHAN]}:
            self.deliver(ROGUE, 255, c, f)

    # ---- referee -----------------------------------------------------------------------------
    def referee(self, t: float) -> None:
        a = self.truth.a[:self.n]
        P = self.truth.at(t)[:self.n]
        up = (a[:, tt.ARMED] > 0) & (P[:, 2] > 1.5) & (a[:, tt.DEAD] == 0)
        up[0] = False
        ids = np.nonzero(up)[0]
        sep = None
        if len(ids) > 1 and self.prev is not None:
            i, j = np.triu_indices(len(ids), 1)
            i, j = ids[i], ids[j]
            r1, r0 = P[i] - P[j], self.prev[i] - self.prev[j]        # closest approach within the last step
            d = r1 - r0
            u = np.clip(-(r0 * d).sum(1) / np.maximum((d * d).sum(1), 1e-9), 0, 1)
            gap = np.linalg.norm(r0 + d * u[:, None], axis=1)
            sep = float(gap.min())
            for k in np.nonzero(gap < NEAR_MISS)[0]:
                pair = (int(i[k]), int(j[k]))
                if t - self.near_pairs.get(pair, -99) > 5.0:
                    self.stats["near"] += 1
                    self.events.append(["warn", f"{callsign(pair[0])} and {callsign(pair[1])} came within {gap[k]:.1f} m"])
                self.near_pairs[pair] = t
                if gap[k] < HIT_DRONE and self.cfg.sim["crash_on_collision"]:
                    self.stats["collisions"] += 1
                    self.events.append(["bad", f"collision: {callsign(pair[0])} and {callsign(pair[1])}"])
                    self.wreck(pair[0], t)
                    self.wreck(pair[1], t)
        for i in ids:
            hit = self.scene.inside(*P[i], margin=0.25)
            if hit and i not in self.falling:
                self.stats["collisions"] += 1
                self.events.append(["bad", f"collision: {callsign(int(i))} hit {hit}"])
                self.wreck(int(i), t)
        self.stats["min_sep"] = sep
        if sep is not None:
            e = self.stats["min_sep_ever"]
            self.stats["min_sep_ever"] = sep if e is None else min(e, sep)
        for i, t0 in list(self.falling.items()):
            if P[i, 2] < 1.0 or t - t0 > 12.0:                       # impact: everything on board is gone
                self.truth.a[i, tt.DEAD] = 1
                del self.falling[i]
        self.prev = P

    def wreck(self, i: int, t: float) -> None:
        if i not in self.falling and not self.truth.a[i, tt.DEAD]:
            self.falling[i] = t
            self.to_workers({"op": "param", "ids": [i], "name": "SIM_ENGINE_FAIL", "value": 15})

    # ---- fault injection ---------------------------------------------------------------------
    def to_workers(self, m: dict) -> None:
        d = b"S" + json.dumps(m).encode()
        for w in range(self.cfg.workers):
            self.radio.sendto(d, ("127.0.0.1", PORT_WORKER + w))

    def control(self, m: dict) -> None:
        op, t, ids = m["op"], now(), m.get("ids", [])
        names = ", ".join(callsign(i) for i in ids[:6])
        if op == "kill":
            for i in ids:
                self.wreck(i, t)
            self.events.append(["sim", f"motors cut on {names}"])
        elif op == "radio":
            for i in ids:
                self.truth.a[i, tt.RADIO] = 1.0 if m["on"] else 0.0
            self.events.append(["sim", f"radio {'restored' if m['on'] else 'failed'} on {names}"])
        elif op == "battery":
            for i in ids:
                self.to_workers({"op": "battery", "id": i, "pct": m["pct"]})
            self.events.append(["sim", f"battery of {names} set to {m['pct']} %"])
        elif op == "jam":
            self.jam_id += 1
            chan = None if m.get("wide") else int(self.truth.a[0, tt.CHAN])
            self.jammers.append({"id": self.jam_id, "x": m["x"], "y": m["y"], "dbm": m.get("dbm", 26.0), "chan": chan})
            self.events.append(["sim", f"jammer switched on ({'all channels' if chan is None else f'channel {chan + 1}'})"])
        elif op == "jam_clear":
            self.jammers.clear()
            self.events.append(["sim", "jammers switched off"])
        elif op == "obstacle":
            self.extra += 1
            self.scene.add({"id": f"N{self.extra}", "kind": "cyl", "x": m["x"], "y": m["y"], "r": m.get("r", 4.0), "h": m.get("h", 90.0), "known": False})
            self.to_workers({"op": "scene", "obstacles": self.scene.obstacles})
            self.events.append(["sim", "new obstacle placed, not on any map"])
        elif op == "obstacle_clear":
            self.scene.obstacles = [o for o in self.scene.obstacles if not o["id"].startswith("N")]
            self.scene._rebuild()
            self.to_workers({"op": "scene", "obstacles": self.scene.obstacles})
        elif op == "rogue":
            self.rogue = {"x": m["x"], "y": m["y"]} if m["on"] else None
            self.captured.clear()
            self.events.append(["sim", "intruder transmitter " + ("active" if m["on"] else "removed")])
        elif op == "wind":
            self.to_workers({"op": "param", "ids": list(range(1, self.n)), "name": "SIM_WIND_SPD", "value": m["speed"]})
            self.to_workers({"op": "param", "ids": list(range(1, self.n)), "name": "SIM_WIND_TURB", "value": m["speed"] * 0.25})
            self.events.append(["sim", f"wind set to {m['speed']} m/s"])
        elif op == "restart":
            for i in ids:
                self.falling.pop(i, None)
                self.radio.sendto(json.dumps({"op": "restart", "id": i}).encode(), ("127.0.0.1", PORT_LAUNCH))
                self.to_workers({"op": "restart", "id": i})
                self.truth.a[i, :] = 0.0
                self.truth.a[i, tt.RADIO] = 1.0
            self.events.append(["sim", f"replacement for {names} powering up on the pad"])
        elif op == "reset_stats":
            self.stats.update(near=0, collisions=0, min_sep_ever=None, frames=0, lost=0)

    def report(self) -> None:
        a = self.truth.a[:self.n]
        link = (self.p_ok[:self.n, :self.n] > 0.3) & (self.p_ok[:self.n, :self.n].T > 0.3)
        todo, seen = [0], {0}
        while todo:
            for j in np.nonzero(link[todo.pop()])[0]:
                if int(j) not in seen:
                    seen.add(int(j))
                    todo.append(int(j))
        self.stats["load"] = round(float(self.air.max()) / 0.5, 3)
        self.air[:] = 0
        msg = {"stats": self.stats, "events": self.events, "jammers": self.jammers, "rogue": self.rogue, "reach": len(seen) - 1,
               "extra": [o for o in self.scene.obstacles if o["id"].startswith("N")], "dead": [int(i) for i in np.nonzero(a[:, tt.DEAD])[0]],
               "radio_off": [int(i) for i in np.nonzero(a[:, tt.RADIO] == 0)[0]]}
        self.events = []
        self.radio.sendto(b"W" + json.dumps(msg).encode(), ("127.0.0.1", PORT_GCS))

    # ---- loop --------------------------------------------------------------------------------
    def run(self) -> None:
        t_link = t_ref = t_phy = t_atk = 0.0
        while True:
            ready, _, _ = select.select([self.radio, self.ctl], [], [], 0.01)
            t = now()
            for s in ready:
                for _ in range(300):
                    try:
                        d = s.recv(65535)
                    except (BlockingIOError, ConnectionResetError):
                        break
                    if s is self.ctl:
                        self.control(json.loads(d))
                    elif d[0] == 82 and self.truth.a[d[1], tt.RADIO] and not self.truth.a[d[1], tt.DEAD]:
                        self.deliver(d[1], d[2], d[3], d[4:])
                        if self.rogue and self.rng.random() < 0.1:
                            self.captured.append((t, d[4:]))
            if t >= t_link:
                t_link = t + 0.25
                self.update_links()
            if t >= t_ref:
                t_ref = t + 0.1
                self.referee(t)
            if self.rogue and t >= t_atk:
                t_atk = t + 0.12
                self.attack()
            if t >= t_phy:
                t_phy = t + 0.5
                self.phy_status()
                self.report()


def main() -> None:
    fine_timer()
    World().run()


if __name__ == "__main__":
    main()
