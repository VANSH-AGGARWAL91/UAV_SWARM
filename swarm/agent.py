"""The software that runs on every drone's companion computer.

One Agent = one drone. It knows its own autopilot, its own sensors and whatever arrives over the mesh, nothing else.
Orders from the ground say *what* the swarm should do; everything below that is decided on board:

  who does what          CBBA auction (autonomy/cbba.py)
  where to stand         leader keeps the formation reference and slot list; any drone can take over as leader
  how to get there       A* around the known map plus everything the swarm's lidars have found (autonomy/planner.py)
  not hitting anything   ORCA and lidar limits on every velocity command (autonomy/orca.py)
  when to give up        low battery, lost link, autopilot trouble
"""
from __future__ import annotations

import json
import math
import random
import struct
from collections import deque

import numpy as np

from . import fc as autopilot
from .autonomy import crowd, formation, orca
from .autonomy.cbba import INSPECT, RELAY, SURVEY, VISIT, Cbba
from .autonomy.planner import AirspaceMap, popup_key, popup_task, survey_tasks
from .config import Config, callsign
from .mesh.node import REC, MeshNode, cs
from .mesh.security import Identity

MODES = ["boot", "init", "ready", "arming", "takeoff", "hold", "formation", "transit", "task", "relay", "standby",
         "return", "landing", "lost_link", "fault"]
(BOOT, INIT, READY, ARMING, TAKEOFF, HOLD, FORMATION, TRANSIT, TASK, RELAYING, STANDBY, RETURN, LANDING, LOST_LINK,
 FAULT) = range(len(MODES))
CAN_WORK = {READY, ARMING, TAKEOFF, HOLD, FORMATION, TRANSIT, TASK, RELAYING, STANDBY}
ON_BREAK = {BOOT, INIT, READY, ARMING, TAKEOFF, RETURN, LANDING}      # away from the formation, but coming back
F_ARMED, F_AIRBORNE, F_HEALTHY, F_LEADER, F_JAMMED, F_AVOIDING = 1, 2, 4, 8, 16, 32
APP_CBBA = 1
UNI_REPORT, UNI_ACK = 1, 2
LOST_LINK_ALT = 70.0        # a drone that is alone travels at 70, 75, ... 95 m, above the usual traffic, the lowest first

_SW = struct.Struct("<HBHIHBBhhhhhHIHBB")
MAP_CELL = struct.Struct("<HBB")          # cell, height / 2 m (0 = clear), version


class SwarmState:
    """Shared state published by the leader and relayed by everyone, so a successor can carry on from it."""

    __slots__ = ("term", "leader", "epoch", "stamp", "goal", "shape", "leg", "x", "y", "z", "vx", "vy", "heading",
                 "t0", "dur", "spacing", "members")

    def __init__(self):
        self.term, self.leader, self.epoch, self.stamp, self.goal = 0, 0, 0, 0.0, 0
        self.shape, self.leg = 0, 0
        self.x = self.y = self.z = self.vx = self.vy = self.heading = self.t0 = self.dur = 0.0
        self.spacing = 6.0
        self.members = b""

    def pack(self) -> bytes:
        return _SW.pack(self.term, self.leader, self.epoch, cs(self.stamp), self.goal, self.shape, self.leg,
                        round(self.x * 10), round(self.y * 10), round(self.z * 10), round(self.vx * 100),
                        round(self.vy * 100), round(self.heading * 10) % 3600, cs(self.t0), round(self.dur * 100),
                        round(self.spacing * 10), len(self.members)) + self.members

    @classmethod
    def unpack(cls, d: bytes) -> "SwarmState":
        s = cls()
        (s.term, s.leader, s.epoch, st, s.goal, s.shape, s.leg, x, y, z, vx, vy, h, t0, dur, sp, n) = _SW.unpack_from(d)
        s.stamp, s.t0, s.dur, s.spacing, s.heading = st / 100, t0 / 100, dur / 100, sp / 10, h / 10
        s.x, s.y, s.z, s.vx, s.vy = x / 10, y / 10, z / 10, vx / 100, vy / 100
        s.members = d[_SW.size:_SW.size + n]
        return s

    def beats(self, o: "SwarmState") -> bool:
        """Higher term wins, then the lower id, then the newer state."""
        if self.term != o.term:
            return self.term > o.term
        if self.leader != o.leader:
            return self.leader < o.leader
        return self.stamp > o.stamp

    def ref(self, now: float) -> tuple[float, float]:
        age = min(max(now - self.stamp, 0.0), 1.5)
        return self.x + self.vx * age, self.y + self.vy * age


class Agent:
    def __init__(self, cfg: Config, me: int, ident: Identity, send, fc: autopilot.Autopilot, lidar, camera):
        self.cfg, self.me, self.n, self.fc, self.lidar, self.camera = cfg, me, cfg.n + 1, fc, lidar, camera
        self.f, self.s = cfg.flight, cfg.safety
        self.rng = random.Random(me * 7919)
        self.mesh = MeshNode(ident, self.n, cfg.mesh, cfg.radio["channels"], send, self, seed=cfg.swarm.get("seed", 1))
        self.map = AirspaceMap(cfg.site["bounds"], [o for o in cfg.scene["obstacles"] if o["known"]], 5.5)
        self.cbba = Cbba(me, speed=self.f["survey_speed"])
        self.sw = SwarmState()
        self.goal: dict = {"kind": "idle"}
        self.goal_seq = 0
        self.goal_t = 0.0
        self.override: dict | None = None
        self.pad = cfg.pad(me)
        self.mode = BOOT
        self.hold: tuple[float, float, float] | None = None
        self.landing = False
        self.t_prev = self.t_sense = self.t_look = self.t_auction = self.t_report = self.t_arm = self.t_up = 0.0
        self.t_plan = self.t_bid = 0.0
        self.t_joined: float | None = None
        self.hits = np.zeros((0, 2))
        self.tracks: list[tuple] = []         # x, y, vx, vy, times seen
        self.t_track = 0.0
        self.near_obstacle = 99.0
        self.near_drone = 99.0
        self.avoiding = False
        self.ordered: tuple[float, float] | None = None      # the speed I ask my autopilot for, smoothed
        self.said = 0.0, 0.0                                 # the speed I announced last
        self.evidence: dict[int, tuple[int, float]] = {}
        self.misses: dict[int, int] = {}
        self.map_out: deque = deque()
        self.map_turn = me
        self.path: list = []
        self.path_goal = None
        self.leg = 0                         # progress along the path of the current task
        self.t_leg = 0.0
        self.regroup: tuple[float, float] | None = None
        self.heard_at: tuple[float, float, float] | None = None      # my place when I last heard anybody
        self.layer = me % 6
        self.t_alone = -99.0                 # last time I was on the ground and heard nobody
        self.away: dict[int, float] = {}
        self.above_traffic = self.sinking = False
        self.epoch_seen = (-1, -1)
        self.start_off = (0.0, 0.0, 0.0)
        self.through = crowd.WayThrough()
        self.t_shift = 0.0
        self.way: list = []                   # leader: next points for the middle of the formation
        self.way_key: tuple | None = None
        self.t_height = self.t_needed = 0.0   # next look at the ground ahead, last time the extra height was needed
        self.change_t: float | None = None
        self.events: deque = deque(maxlen=60)
        self.ev_seq = 0
        self.report_n = 0
        self.fault: str | None = None
        self.mission_done_t: float | None = None
        self.need_swap = False
        self.t_init = 0.0
        self.turn: float | None = None        # when my row may leave, once the whole swarm is on its way home

    # =========================================================================================
    # callbacks from the mesh
    # =========================================================================================
    def log(self, text: str, level: str = "info") -> None:
        self.ev_seq += 1
        self.events.append((self.ev_seq, level, text, round(self.t_prev, 1)))

    def record(self, now: float) -> bytes:
        fc, r = self.fc, np.zeros(1, REC)
        flags = (F_ARMED * fc.armed) | (F_AIRBORNE * fc.airborne) | (F_LEADER * (self.sw.leader == self.me))
        flags |= (F_HEALTHY * self.healthy(now)) | (F_JAMMED * (self.mesh.jam_since is not None)) | (F_AVOIDING * self.avoiding)
        vx, vy = fc.vx, fc.vy
        if self.ordered:                                            # this is old news when the others use it, so say what I am
            vx, vy = (vx + self.ordered[0]) / 2, (vy + self.ordered[1]) / 2          # about to do and not only what I do now
        self.said = vx, vy
        for k, v, scale in (("x", fc.x, 10), ("y", fc.y, 10), ("z", fc.z, 10), ("vx", vx, 100), ("vy", vy, 100), ("vz", fc.vz, 100)):
            r[k] = max(-32768, min(32767, round(v * scale)))
        r["hdg"], r["batt"], r["mode"], r["flags"] = int(fc.yaw / 360 * 256) & 255, max(0, min(fc.batt, 100)), self.mode, flags
        t = self.cbba.current() if self.goal["kind"] == "survey" and self.mode in (TRANSIT, TASK, RELAYING) else None
        r["task"] = min(self.cbba.index[t.key], 254) if t else 255
        r["slot"] = self.sw.members.find(self.me) & 255 if self.mode == FORMATION else 255
        return r.tobytes()

    def swarm_block(self, now: float) -> bytes:
        return self.sw.pack() if self.sw.term else b""

    def on_swarm_block(self, data: bytes) -> None:
        s = SwarmState.unpack(data)
        if s.beats(self.sw):
            if self.sw.leader == self.me and s.leader != self.me:
                self.log(f"handed the lead to {callsign(s.leader)}")
            self.sw = s

    def map_block(self) -> bytes:
        out = []
        for _ in range(min(len(self.map_out), 30)):
            cell, left = self.map_out.popleft()
            out.append(cell)
            if left > 1:
                self.map_out.append((cell, left - 1))
        if not out and self.map.cells and self.rng.random() < 0.2:  # repeat old news slowly for those who missed it
            known = list(self.map.cells)
            out = [known[(self.map_turn + k) % len(known)] for k in range(min(5, len(known)))]
            self.map_turn += 5
        return b"".join(MAP_CELL.pack(c, int(self.map.cells[c] / 2), self.map.version[c]) for c in out)

    def on_map_block(self, data: bytes) -> None:
        for cell, z, version in MAP_CELL.iter_unpack(data):
            if self.map.merge(cell, z * 2.0, version):
                self.pass_on(cell)

    def pass_on(self, cell: int) -> None:
        self.map_out.append((cell, 3))
        self.path_goal = None                                       # replan with the new picture

    def on_app(self, src: int, kind: int, data: bytes) -> None:
        if kind == APP_CBBA and self.goal["kind"] == "survey":
            alt = self.goal["alt"]
            self.cbba.merge(src, data, lambda key, k, x, y: popup_task(key, k, x, y, alt))

    def on_unicast(self, origin: int, kind: int, data: bytes, path: list[int]) -> None:
        if kind == UNI_ACK:
            upto = struct.unpack("<I", data)[0]
            while self.events and self.events[0][0] <= upto:
                self.events.popleft()

    def on_order(self, body: dict, seq: int) -> None:
        op = body.get("op")
        if op == "goal":
            self.goal, self.goal_seq, self.goal_t = body, seq, self.t_prev
            self.override, self.hold, self.path_goal, self.mission_done_t, self.turn = None, None, None, None, None
            if body["kind"] not in ("idle", "return", "land"):
                self.landing = False
            self.map.zones = {}
            self.map._refresh()
            for z in body.get("zones", []):
                self.map.set_zone(z[0], tuple(z[1:]))
            if body["kind"] == "survey":
                gcs = self.cfg.site["gcs"]
                self.cbba.load(body["mid"], survey_tasks(body, (gcs[0], gcs[1]), self.f["survey_speed"],
                                                         self.cfg.mesh["relay_spacing"], self.cfg.mesh["relay_redundancy"]))
                self.cbba.seed([tuple(t) for t in body.get("team", [])])
                self.leg = 0
        elif op == "drone" and self.me in body["ids"]:
            self.override = None if body["cmd"] == "resume" else body
            self.hold, self.path_goal = None, None
            if body["cmd"] not in ("return", "land"):
                self.landing = False
        elif op == "zone":
            self.map.set_zone(body["zid"], tuple(body["rect"]) if body["rect"] else None)
            self.path_goal = None
        elif op == "task" and self.goal["kind"] == "survey":
            self.cbba.add(popup_task(body["key"], body["kind"], body["x"], body["y"], self.goal["alt"]))

    # =========================================================================================
    # main loop, 10 Hz
    # =========================================================================================
    def healthy(self, now: float) -> bool:
        return self.fault is None and self.fc.alive(now) and self.fc.online and self.mode not in (LOST_LINK, FAULT)

    def tick(self, now: float) -> None:
        dt = min(max(now - self.t_prev, 0.02), 0.3)
        self.t_prev = now
        self.fc.tick(now)
        self.mesh.tick(now)
        if self.mesh.joined and self.t_joined is None:
            self.t_joined = now
        if self.fc.airborne and now >= self.t_sense:
            self.t_sense = now + 0.2
            self.sense(now)
        if self.mesh.joined:
            self.elect(now)
            if self.sw.leader == self.me:
                self.lead(now, dt)
            if self.goal["kind"] == "survey":
                self.auction(now)
        self.fly(now, dt)
        if self.mesh.joined and now >= self.t_report:
            self.t_report = now + 1.0
            self.report(now)

    # ---- perception --------------------------------------------------------------------------
    def sense(self, now: float) -> None:
        fc = self.fc
        ranges, off = self.lidar.scan()
        self.near_obstacle = 99.0
        if len(off):
            pts = off + (fc.x, fc.y)
            nx, ny, nz, *_ = self.others(now)
            if len(nx):                                             # returns from drones that report by radio are not obstacles
                same = np.abs(nz - fc.z) < 3.0
                d = np.hypot(pts[:, 0:1] - nx[same], pts[:, 1:2] - ny[same])
                pts = pts[~(d < 2.4).any(axis=1)]
            if len(pts):
                w = pts - (fc.x, fc.y)
                d = np.hypot(w[:, 0], w[:, 1])
                self.near_obstacle = float(d.min())
                sector = ((np.arctan2(w[:, 0], w[:, 1]) + math.pi) / (2 * math.pi) * 16).astype(int) % 16
                order = np.argsort(d)
                _, first = np.unique(sector[order], return_index=True)
                keep = order[first]
                self.hits = pts[keep[d[keep] < 28.0]]
                cells, new = self.map.unexplained(pts, fc.z)
                self.track(pts[new & (d < 32.0)], now)
                self.remember(pts, cells, new & (d < 36.0), now)
            else:
                self.hits, self.tracks = np.zeros((0, 2)), []
        else:
            self.hits, self.tracks = np.zeros((0, 2)), []
        self.forget(ranges)
        if self.goal["kind"] == "survey" and self.mode == TASK and now >= self.t_look:
            self.t_look = now + 0.5
            for x, y in self.camera.look():
                if not any(t.kind == INSPECT and math.hypot(t.x - x, t.y - y) < 20 for t in self.cbba.tasks):
                    self.cbba.add(popup_task(popup_key(x, y, INSPECT), INSPECT, x, y, self.goal["alt"]))
                    self.log(f"target found at {x:.0f} E, {y:.0f} N", "find")

    def track(self, pts, now: float) -> None:
        """Follow small moving things that neither map nor radio explains: a colleague with a dead radio, or a bird."""
        dt, self.t_track = min(max(now - self.t_track, 0.05), 1.0), now
        groups: list[list] = []
        for p in pts.tolist():                                      # beam order, so neighbours belong together
            if groups and math.dist(p, groups[-1][-1]) < 2.5:
                groups[-1].append(p)
            else:
                groups.append([p])
        old, self.tracks = self.tracks, []
        for g in groups:
            if math.dist(g[0], g[-1]) > 3.0:
                continue
            cx, cy = sum(p[0] for p in g) / len(g), sum(p[1] for p in g) / len(g)
            near = min(old, key=lambda t: math.hypot(t[0] + t[2] * dt - cx, t[1] + t[3] * dt - cy), default=None)
            if near is not None and math.hypot(near[0] + near[2] * dt - cx, near[1] + near[3] * dt - cy) < 3.0:
                old.remove(near)
                x, y, vx, vy, seen = near
                if seen == 1:                                       # the second sighting gives the speed ...
                    vx, vy = (cx - x) / dt, (cy - y) / dt
                ex, ey = cx - x - vx * dt, cy - y - vy * dt         # ... and an alpha-beta filter smooths the rest
                self.tracks.append((cx - 0.4 * ex, cy - 0.4 * ey, vx + 0.35 * ex / dt, vy + 0.35 * ey / dt, seen + 1))
            else:
                self.tracks.append((cx, cy, 0.0, 0.0, 1))

    def remember(self, pts, cells, new, now: float) -> None:
        """Put solid things that no map mentions on the shared obstacle map, after a few consistent scans."""
        if self.mesh.isolated_for(now) > 2.0:                       # cannot tell obstacles from colleagues right now
            return
        t, ages = self.mesh.tab[:self.n], self.mesh.ages(now)[:self.n]
        silent = (ages > 1.5) & (ages < 90.0) & ((t["flags"] & F_AIRBORNE) != 0)
        silent[self.me] = False
        if silent.any():                                            # a silent drone near its last position is no building
            gap = np.hypot(t["x"][silent][:, None] / 10.0 - pts[:, 0], t["y"][silent][:, None] / 10.0 - pts[:, 1])
            new = new & ~(gap < 15.0).any(axis=0)
        for cell in set(cells[new].tolist()):
            count, last = self.evidence.get(cell, (0, now))
            count = count + 1 if now - last < 1.0 else 1
            self.evidence[cell] = (count, now)
            if count >= 5:
                first = self.map.cells.get(cell, 0.0) <= 0
                if self.map.add_detected(cell, self.fc.z):
                    self.pass_on(cell)
                    nx = self.map.nx
                    if first and not any(self.map.cells.get(cell + o, 0.0) > 0 for o in (1, -1, nx, -nx, nx + 1, nx - 1, -nx + 1, -nx - 1)):
                        x, y = self.map.cell_center(cell)
                        self.log(f"found an unmapped obstacle at {x:.0f} E, {y:.0f} N", "warn")

    def forget(self, ranges) -> None:
        """Take cells off the shared map again when the lidar looks straight through them."""
        fc, beams = self.fc, len(ranges)
        for cell, z in list(self.map.cells.items()):
            if z < fc.z - 1.5:                                      # I may simply be looking over the top of it
                continue
            x, y = self.map.cell_center(cell)
            d = math.hypot(x - fc.x, y - fc.y)
            if not 4.0 < d < 15.0:
                continue
            mid, half = math.atan2(x - fc.x, y - fc.y) / (2 * math.pi) * beams, math.atan2(3.5, d) / (2 * math.pi) * beams
            window = np.arange(math.ceil(mid - half), math.floor(mid + half) + 1) % beams
            if ranges[window].min() < d + 4.0:
                self.misses.pop(cell, None)
                continue
            self.misses[cell] = self.misses.get(cell, 0) + 1
            if self.misses[cell] >= 6:
                del self.misses[cell]
                if self.map.clear(cell):
                    self.pass_on(cell)

    def others(self, now: float):
        """Extrapolated state of every other flying drone I currently know of."""
        t = self.mesh.tab[:self.n]
        stamp = t["t"].astype(np.int64)
        age = np.maximum((cs(now) - stamp) / 100.0, 0.0)
        ok = (stamp > 0) & (age < 4.0) & ((t["flags"] & F_AIRBORNE) != 0)
        ok[0] = ok[self.me] = False
        r, a = t[ok], age[ok]
        vx, vy, vz = r["vx"] / 100.0, r["vy"] / 100.0, r["vz"] / 100.0
        return r["x"] / 10.0 + vx * a, r["y"] / 10.0 + vy * a, r["z"] / 10.0 + vz * a, vx, vy, vz, a, r["mode"], r["id"]

    # ---- leadership --------------------------------------------------------------------------
    def elect(self, now: float) -> None:
        sw = self.sw
        fit = self.healthy(now) and self.mode in CAN_WORK
        if sw.leader == self.me and sw.term:
            if fit:
                return
        elif sw.term and now - sw.stamp < self.cfg.mesh["leader_timeout"]:
            return
        if not fit or self.t_joined is None or now - self.t_joined < 1.5:
            return
        if self.mesh.disturbed(now) or (self.mesh.isolated_for(now) > 1.0 and self.n > 2):
            return                                                  # the silence is my radio's problem, not the leader's
        t = self.mesh.tab[:self.n]
        alive = (self.mesh.ages(now)[:self.n] < 2.0) & ((t["flags"] & F_HEALTHY) != 0) & np.isin(t["mode"], list(CAN_WORK))
        alive[0] = alive[self.me] = False
        if sw.leader < self.n:
            alive[sw.leader] = False
        lower = np.nonzero(alive)[0]
        if len(lower) and lower[0] < self.me:
            return
        old = sw.leader
        sw.term, sw.leader, sw.stamp = sw.term + 1, self.me, now
        self.change_t = None
        self.log(f"took over the lead from {callsign(old)}" if old else "elected leader", "lead")

    def lead(self, now: float, dt: float) -> None:
        sw, g = self.sw, self.goal
        sw.stamp = now
        if g["kind"] != "formation":
            sw.members, sw.goal, sw.vx, sw.vy = b"", self.goal_seq, 0.0, 0.0
            return
        t = self.mesh.tab[:self.n]
        age = self.mesh.ages(now)[:self.n]
        ok = (age < 3.0) & ((t["flags"] & F_AIRBORNE) != 0) & np.isin(t["mode"], [HOLD, FORMATION, STANDBY, TRANSIT, TASK, RELAYING])
        ok[0] = False
        ids = np.nonzero(ok)[0]
        if not len(ids):
            return
        pos = np.stack([t["x"][ids] / 10 + t["vx"][ids] / 100 * age[ids], t["y"][ids] / 10 + t["vy"][ids] / 100 * age[ids],
                        t["z"][ids] / 10.0], axis=1)
        route = g.get("route") or []
        if sw.goal != self.goal_seq:
            c = pos.mean(axis=0)
            sw.goal, sw.leg, sw.members = self.goal_seq, 0, b""
            sw.x, sw.y = float(c[0]), float(c[1])
            sw.shape, sw.z = formation.SHAPES.index(g["shape"]), g["alt"]
            sw.spacing = max(g["spacing"], formation.MIN_SPACING.get(g["shape"], formation.CLOSEST))
            sw.heading = self.leg_heading(sw, route, g)
            self.change_t = now - 9
            self.away.clear()
        present = set(ids.tolist())
        for m in sw.members:                                        # gone for a fresh battery: keep the place open for a while
            if m in present:
                self.away.pop(m, None)
            elif age[m] < 3.0 and int(t["mode"][m]) in ON_BREAK and now - self.away.setdefault(m, now) < 240.0:
                present.add(m)
        if present != set(sw.members):
            if self.change_t is None:
                self.change_t = now
            gone = set(sw.members) - present
            if now - self.change_t > (0.4 if gone else 1.5):
                if gone and sw.members:
                    self.log("closing the gap left by " + ", ".join(callsign(i) for i in sorted(gone)[:4]), "lead")
                self.assign_slots(ids, pos, now)
        else:
            self.change_t = None
        if not sw.members:
            return
        # advance the reference point once the formation has settled
        order = {int(i): k for k, i in enumerate(ids)}
        idx = [order[m] for m in sw.members if m in order]
        if not idx:                                                 # all of them are away for a fresh battery
            sw.vx = sw.vy = 0.0
            return
        off = self.offsets()
        way = self.way_ahead(route, off)
        if now >= self.t_height:
            self.t_height = now + 0.5
            deep = -float(off[:, 2].min())                          # a sphere: leave room below it for drones that come and go
            ordered = max(g["alt"], 14.0 + deep) if deep > 1.0 else g["alt"]
            self.set_height(way + route[sw.leg + 1:] + (route[:sw.leg + 1] if g.get("loop") else []), off, ordered, now)
        want = np.array([off[k] for k, m in enumerate(sw.members) if m in order]) + (sw.x, sw.y, sw.z)
        for w in want:                                              # a place inside something solid: its drone waits beside it
            if self.map.is_blocked(*w):
                w[:2] = self.map.nearest_free(*w)
        err = np.linalg.norm(pos[idx] - want, axis=1)
        settled = now > sw.t0 + sw.dur and float(np.quantile(err, 0.85)) < 5.0
        speed = 0.0
        if sw.leg < len(route):
            tx, ty = way[0]
            dx, dy = tx - sw.x, ty - sw.y
            d = math.hypot(dx, dy)
            if d < 1.0 and len(way) > 1:
                way.pop(0)
            elif d < 1.0:
                sw.leg += 1
                if sw.leg >= len(route) and g.get("loop"):
                    sw.leg = 0
                if sw.leg < len(route):
                    h = self.leg_heading(sw, route, g)
                    if abs((h - sw.heading + 180) % 360 - 180) > 25:
                        sw.heading = h
                        self.assign_slots(ids, pos, now)
            elif settled:
                slow = min(1.0, max(0.0, (9.0 - float(np.quantile(err, 0.85))) / 5.0))
                speed = min(g.get("speed", self.f["formation_speed"]) * slow, math.sqrt(2 * 0.8 * d))
        cur = math.hypot(sw.vx, sw.vy)
        speed = min(speed, cur + 0.8 * dt)
        if speed > 0.01:
            sw.vx, sw.vy = dx / d * speed, dy / d * speed
            sw.x += sw.vx * dt
            sw.y += sw.vy * dt
        else:
            sw.vx = sw.vy = 0.0

    def way_ahead(self, route: list, off: np.ndarray) -> list:
        """Next points for the middle of the formation: the route, led around no-fly zones with room for everybody."""
        sw, zones = self.sw, self.map.zones
        if sw.leg >= len(route):
            return []
        key = (sw.goal, sw.leg, sw.shape, len(off) // 5, tuple(zones.items()))
        if key != self.way_key:
            self.way_key, self.way = key, [tuple(route[sw.leg])]
            if zones:
                wide = AirspaceMap(self.cfg.site["bounds"], [], 5.5 + min(float(np.hypot(off[:, 0], off[:, 1]).max()), 60.0))
                for k, rect in zones.items():
                    wide.set_zone(k, rect)
                self.way = wide.plan(sw.x, sw.y, *route[sw.leg], 50.0)
        return self.way

    def set_height(self, way: list, off: np.ndarray, ordered: float, now: float) -> None:
        """Fly as high as ordered, or higher where the formation would not fit between the buildings.

        Looks at the ground under every place, here and along the next 60 m. One place in ten may be blocked: a drone gets
        around a mast on its own, and nobody else has to move for it.
        """
        sw, m = self.sw, self.map
        pts, x, y, left = [(sw.x, sw.y)], sw.x, sw.y, 60.0
        for tx, ty in way:
            d = max(math.hypot(tx - x, ty - y), 0.1)
            pts += [(x + (tx - x) * s / d, y + (ty - y) * s / d) for s in np.arange(5.0, min(d, left), 5.0)]
            x, y, left = tx, ty, left - d
            if left <= 0:
                break
        p = np.array(pts)[:, None, :] + off[None, :, :2]
        ix = np.clip((p[..., 0] - m.x0) // m.RES, 0, m.nx - 1).astype(int)
        iy = np.clip((p[..., 1] - m.y0) // m.RES, 0, m.ny - 1).astype(int)
        h = m.height[iy, ix]
        h = np.where(h >= m.WALL, 0.0, h) - off[None, :, 2]
        need = float(np.quantile(h, 0.9, axis=1, method="lower").max()) + m.CLEARANCE + 2.0
        z = ordered if need <= ordered else min(math.ceil(need / 5.0) * 5.0, 100.0)
        if z >= sw.z:
            self.t_needed = now
        elif now - self.t_needed < 8.0:                             # not down and up again at every gap
            return
        if z > ordered >= sw.z:
            self.log(f"the formation does not fit between the buildings at {ordered:.0f} m, passing over them", "lead")
        elif z == ordered < sw.z:
            self.log(f"clear of the buildings, back to {ordered:.0f} m", "lead")
        sw.z = z

    @staticmethod
    def leg_heading(sw: SwarmState, route: list, g: dict) -> float:
        if g.get("heading") is not None:
            return float(g["heading"])
        if sw.leg < len(route):
            dx, dy = route[sw.leg][0] - sw.x, route[sw.leg][1] - sw.y
            if math.hypot(dx, dy) > 10:
                return math.degrees(math.atan2(dx, dy)) % 360
        return sw.heading

    def assign_slots(self, ids, pos, now: float) -> None:
        sw = self.sw
        off = formation.rotate(formation.slots(formation.SHAPES[sw.shape], len(ids), sw.spacing), sw.heading)
        goal = formation.assign(pos, off + (sw.x, sw.y, sw.z))
        members = bytearray(len(ids))
        for k, slot in enumerate(goal):
            members[slot] = int(ids[k])
        far = float(np.linalg.norm(pos - (off[goal] + (sw.x, sw.y, sw.z)), axis=1).max())
        sw.members, sw.epoch = bytes(members), (sw.epoch + 1) & 0xFFFF
        # the straight ways do not cross as long as everybody keeps to the timetable: so make it one that a drone can fly
        sw.t0, sw.dur = now, min(max(far / 4.5, math.sqrt(6.0 * far / self.f["glide_accel"]), 3.0), 40.0)
        self.change_t = None

    def offsets(self) -> np.ndarray:
        sw = self.sw
        key = (sw.term, sw.epoch, len(sw.members), sw.shape, sw.heading, sw.spacing)
        if getattr(self, "_off_key", None) != key:
            self._off_key = key
            self._off = formation.rotate(formation.slots(formation.SHAPES[sw.shape], len(sw.members), sw.spacing), sw.heading)
        return self._off

    # ---- task allocation ---------------------------------------------------------------------
    def auction(self, now: float) -> None:
        c = self.cbba
        if now >= self.t_auction:
            self.t_auction = now + 1.0
            if self.t_joined is not None and now - self.t_joined > 8.0 and self.mesh.isolated_for(now) < 1.0:
                ages, modes = self.mesh.ages(now), self.mesh.tab["mode"]
                for h in c.holders():
                    if h == self.me or h >= self.n:
                        continue
                    if ages[h] > self.cfg.mesh["dead_after"] or int(modes[h]) not in CAN_WORK:
                        k = c.lost(int(h), cs(now))
                        if k and self.sw.leader == self.me:
                            self.log(f"{callsign(int(h))} dropped out, {k} task{'s' if k > 1 else ''} back to auction", "lead")
        if now >= self.t_bid:
            self.t_bid = now + 0.45 + self.rng.uniform(0, 0.1)
            able = self.mode in CAN_WORK and self.override is None and self.fc.batt > self.battery_floor() + 4 and self.fault is None
            if able:
                c.build(self.fc.x, self.fc.y)
            elif c.path or c.locked is not None:
                c.release_all()
            self.mesh.broadcast(APP_CBBA, c.pack(cs(now), self.n))
        cells = c.reward < 150.0
        if self.mission_done_t is None and len(c.tasks) and c.done[cells].all() and c.done[c.dur < 1000].all():
            self.mission_done_t = now
            if self.sw.leader == self.me:
                self.log("survey complete", "good")

    # =========================================================================================
    # flying
    # =========================================================================================
    def wants_flight(self, now: float) -> bool:
        if self.override and self.override["cmd"] in ("return", "land", "low_battery", "ground_lost"):
            return False
        k = self.goal["kind"]
        if k == "survey" and self.goal.get("after") == "return" and self.mission_done_t is not None:
            return False
        return k in ("takeoff", "formation", "survey")

    def fly(self, now: float, dt: float) -> None:
        fc, last = self.fc, self.ordered
        self.avoiding, self.ordered = False, None
        if not fc.online:
            self.mode = BOOT
            return
        if self.fault or not fc.alive(now):
            self.mode = FAULT
            return
        if not fc.airborne:
            self.on_ground(now)
            return
        self.t_up = self.t_up or now
        if abs(fc.roll) > 1.2 or abs(fc.pitch) > 1.2:               # tumbling: nothing the companion can do
            self.fault = "loss of control"
            self.mode = FAULT
            self.log("loss of control", "bad")
            return
        if self.mode in (ARMING, TAKEOFF) or self.mode <= READY:
            self.mode = TAKEOFF
            if fc.z < 7.0 and now - self.t_up < 20.0:
                return                                              # the autopilot is climbing out on its own
        if fc.fmode == autopilot.LAND and (self.landing or fc.batt <= 12):      # my order, or its own critical-battery landing
            if self.mode != LANDING and fc.z > 5.0:
                self.log(f"battery critical ({fc.batt} %), the autopilot is landing on its own", "bad")
            self.mode = LANDING
            return
        if fc.fmode != autopilot.GUIDED:
            if now - self.t_arm > 1.0:
                self.t_arm = now
                fc.set_mode(autopilot.GUIDED)
            return
        mode, x, y, z, speed, ff, yaw = self.decide(now, dt)
        self.mode = mode
        vx, vy = self.steer(x, y, z, speed, ff, now)
        vz = max(-self.f["descend"], min(self.f["climb"], 1.1 * (z - fc.z)))
        vx, vy, vz = self.avoid(vx, vy, vz, z, now)
        lx, ly = last or (vx, vy)
        self.ordered = (lx + vx) / 2, (ly + vy) / 2                 # smoothed, or two drones answer each other's every whim
        v = math.hypot(vx, vy)
        if yaw is None:
            yaw = math.degrees(math.atan2(vx, vy)) if v > 1.5 else fc.yaw
        fc.velocity(vx, vy, vz, yaw)

    def on_ground(self, now: float) -> None:
        fc = self.fc
        self.t_up, self.landing, self.path_goal = 0.0, False, None
        if self.mesh.isolated_for(now) > 2.0:                       # came home without a radio link: the old order has to wait
            self.t_alone = now                                      # until I have heard the swarm for a few seconds
        go = self.wants_flight(now) and now - self.t_alone > 5.0
        if fc.armed:
            self.mode = TAKEOFF if go else READY
            if go:
                if fc.fmode != autopilot.GUIDED:
                    fc.set_mode(autopilot.GUIDED)
                elif now - self.t_arm > 1.2:
                    self.t_arm = now
                    fc.takeoff(12.0)
            elif now - self.t_arm > 2.0:
                self.t_arm = now
                fc.disarm()
            return
        self.need_swap = fc.batt < max(self.f["min_battery_takeoff"], self.battery_floor() + 15.0)
        if self.override and self.override["cmd"] == "low_battery" and not self.need_swap:
            self.override = None                                    # fresh battery: back to work
        if not fc.prearm_ok:
            if self.mode != INIT:
                self.t_init = now
            elif now - self.t_init > 90.0 and fc.refusal:           # far longer than normal: say why
                self.t_init = now
                self.log(f"cannot start: {fc.refusal}", "warn")
            self.mode = INIT
            return
        self.mode = READY
        wave = 0.35 * ((self.me - 1) // self.cfg.pads["cols"])      # rows lift off one after the other
        if go and not self.need_swap and self.mesh.joined and now > self.goal_t + wave:
            self.mode = ARMING
            if now - self.t_arm > 1.0:
                self.t_arm = now
                fc.set_mode(autopilot.GUIDED)
                fc.arm()

    def battery_floor(self) -> float:
        """Percent at which I fly home: enough for the way, and staggered so that the swarm does not leave all at once."""
        home = math.hypot(self.fc.x - self.pad[0], self.fc.y - self.pad[1])
        return self.f["reserve_battery"] + home * 0.02 + self.f["reserve_spread"] * (self.me * 0.618 % 1.0)

    # ---- behaviour: what do I want right now? ------------------------------------------------
    def decide(self, now: float, dt: float):
        """(mode, x, y, z, speed, feed-forward velocity, yaw or None)."""
        fc, f = self.fc, self.f
        cruise, still = f["cruise"], (0.0, 0.0)
        if fc.batt < self.battery_floor() and not self.landing:
            if self.mode != RETURN and self.mode != LANDING:
                self.log(f"battery at {fc.batt} %, returning to the pad", "warn")
            self.landing = True
            self.override = self.override or {"cmd": "low_battery"}
        if (self.mesh.ages(now)[0] > self.cfg.safety["ground_timeout"] and not self.landing
                and self.goal["kind"] not in ("return", "land", "idle") and not (self.override and self.override["cmd"] in ("return", "land", "ground_lost"))):
            self.log(f"no contact with the ground station for {self.cfg.safety['ground_timeout']:.0f} s, returning to the pads", "warn")
            self.override, self.turn = {"cmd": "ground_lost"}, None  # until the operator gives a new order
        if self.landing and not (self.override and self.override["cmd"] == "land") and self.goal["kind"] != "land":
            return self.go_home(now)
        lost = self.mesh.isolated_for(now)
        if lost < 0.5 or self.heard_at is None:
            self.heard_at = fc.x, fc.y, fc.z
        if lost > 4.0:
            if self.mode in (RETURN, LANDING) and math.hypot(fc.x - self.pad[0], fc.y - self.pad[1]) < 8.0:
                return self.go_home(now)                            # coming down on my own pad: just finish that
            return self.lost_link(now, lost)
        if self.override:
            cmd = self.override["cmd"]
            if cmd == "ground_lost":
                return self.everybody_home(now)
            if cmd == "return":
                return self.go_home(now)
            if cmd == "land":
                return self.land_here(now)
            if cmd == "goto":
                x, y, z = self.override["x"], self.override["y"], self.override.get("alt", max(fc.z, 20.0))
                x, y, z, ff = self.past_the_others(now, x, y, z, z)
                return TRANSIT, x, y, z, cruise, ff if (x, y) == (fc.x, fc.y) else still, None
            return self.stay(now, HOLD)
        k = self.goal["kind"]
        if k == "formation":
            return self.in_formation(now)
        if k == "survey":
            if self.mission_done_t is not None and self.goal.get("after") == "return":
                relay = self.mode == RELAYING
                if now - self.mission_done_t > (25.0 if relay else 2.0) or not relay:
                    return self.everybody_home(now)
            return self.work(now)
        if k == "takeoff":
            return HOLD, self.hold_xy()[0], self.hold_xy()[1], self.goal["alt"], 3.0, still, 0.0
        if k == "land":
            return self.land_here(now)
        if k in ("return", "idle"):
            return self.everybody_home(now)
        return self.stay(now, HOLD)

    def hold_xy(self) -> tuple[float, float]:
        if self.hold is None:
            self.hold = (self.fc.x + self.fc.vx * 0.8, self.fc.y + self.fc.vy * 0.8, max(self.fc.z, 8.0))
        return self.hold[0], self.hold[1]

    def stay(self, now: float, mode: int, z: float | None = None):
        x, y = self.hold_xy()
        return mode, x, y, self.hold[2] if z is None else z, 4.0, (0.0, 0.0), None

    def past_the_others(self, now: float, x: float, y: float, z: float, prefer: float):
        """(x, y, z, their velocity) to fly to next on the way to a point, past drones that keep their place."""
        fc = self.fc
        ox, oy, oz, vx, vy, _, _, mode, _ = self.others(now)
        still = np.isin(mode, [FORMATION, HOLD])
        beside = still & (np.hypot(ox - fc.x, oy - fc.y) < 15.0) & (np.abs(oz - fc.z) < 8.0)
        ff = (float(vx[beside].mean()), float(vy[beside].mean())) if beside.any() else (0.0, 0.0)
        there = np.stack([ox[still], oy[still], oz[still]], axis=1)
        return (*self.through.next_point(now, (fc.x, fc.y, fc.z), (x, y, z), there, prefer, self.map.lowest_free), ff)

    def everybody_home(self, now: float):
        """The whole swarm goes home, one row after the other: only a few may cross the sky over the pads at the same time.
        Whoever waits keeps the place, and those on their way fly around the ones who wait."""
        if self.turn is None:
            before_me = int((self.others(now)[-1] < self.me).sum())
            self.turn, self.hold = now + self.f["home_gap"] * (before_me // self.cfg.pads["cols"]), None
        coming_down = self.mode == LOST_LINK and math.hypot(self.fc.x - self.pad[0], self.fc.y - self.pad[1]) < 8.0
        if now < self.turn and self.mode not in (RETURN, LANDING) and not coming_down:
            return self.stay(now, HOLD)
        return self.go_home(now)

    def go_home(self, now: float):
        fc = self.fc
        px, py = self.pad
        d = math.hypot(fc.x - px, fc.y - py)
        self.hold = None
        x, y, z, ff = self.past_the_others(now, px, py, 0.0, 24.0 + (self.me % 4) * 6.0)
        speed = self.f["home_speed" if d < 60.0 else "cruise"]      # slowly where the ways of all drones meet
        if self.mesh.isolated_for(now) > 1.5:                       # nobody tells me who is below me, and the lidar only looks level
            z, speed = max(fc.z, 20.0), self.f["home_speed"]
        if (x, y) != (px, py) or d > 1.5 and not (self.mode == LANDING and d < 3.5):
            return RETURN, x, y, z, speed, ff if (x, y) == (fc.x, fc.y) else (0.0, 0.0), None
        if fc.z < 4.0 and d < 1.2:
            self.landing = True
            fc.set_mode(autopilot.LAND)
        return LANDING, px, py, max(fc.z - 4.0, 0.0), 2.0, (0.0, 0.0), 0.0

    def land_here(self, now: float):
        fc = self.fc
        if self.hold is None or (fc.z > 5.0 and not self.clear_ground(*self.hold[:2])):
            spots = [(fc.x + r * math.sin(a), fc.y + r * math.cos(a)) for r in range(0, 61, 3) for a in np.linspace(0, 2 * math.pi, 12 if r else 1, endpoint=False)]
            self.hold = (*next((p for p in spots if self.clear_ground(*p)), self.pad), fc.z)
        x, y, _ = self.hold
        if math.hypot(fc.x - x, fc.y - y) > 2.5:
            return RETURN, x, y, fc.z, 4.0, (0.0, 0.0), None
        if fc.z < 4.0:
            self.landing = True
            fc.set_mode(autopilot.LAND)
        return LANDING, x, y, max(fc.z - 4.0, 0.0), 2.0, (0.0, 0.0), None

    def clear_ground(self, x: float, y: float) -> bool:
        """Could I land there? No obstacle, and nobody standing there or landing below me."""
        t = self.mesh.tab[1:self.n]
        on = (t["t"] > 0) & (t["id"] != self.me) & (((t["flags"] & F_AIRBORNE) == 0) | (t["mode"] == LANDING)) & (t["z"] / 10.0 < self.fc.z - 1.0)
        return not self.map.is_blocked(x, y, 1.0) and not (np.hypot(t["x"][on] / 10.0 - x, t["y"][on] / 10.0 - y) < 3.0).any()

    def lost_link(self, now: float, lost: float):
        """Nobody can hear me. Finish what is safe to finish, look for the swarm, then go home above all traffic.

        Slowly, because now only my lidar shows me other drones, and it sees them no further than about 25 m.
        The whole swarm may be in the same situation at the same time. So there are layers, and the lowest one leaves first:
        then nobody has to come down through others who are still travelling.
        """
        if self.mode != LOST_LINK:
            self.log("lost contact with the swarm", "bad")
            self.hold, self.turn, self.above_traffic, self.sinking = None, None, False, False
            self.layer, self.regroup = self.last_look(now - lost)
        alt = LOST_LINK_ALT + 5.0 * self.layer
        if lost < 12.0:
            return self.stay(now, LOST_LINK)
        if not self.above_traffic:                                  # straight up first, then travel above everyone else
            self.above_traffic = self.fc.z > alt - 3.0
            return self.stay(now, LOST_LINK, alt)
        if lost < 32.0 + self.f["home_gap"] * self.layer:
            if self.regroup and self.mesh.jam_since is None:        # out of range, not jammed: go to where the others were
                return LOST_LINK, *self.regroup, alt, self.f["home_speed"], (0.0, 0.0), None
            return self.stay(now, LOST_LINK, alt)
        px, py = self.pad
        d = math.hypot(self.fc.x - px, self.fc.y - py)
        self.sinking = self.sinking or d < 8.0
        if d > 1.5 and self.fc.z > 30.0 or d > 6.0:                 # pushed away while coming down: back, but never up again
            return LOST_LINK, px, py, 40.0 if d < 8.0 else self.fc.z if self.sinking else alt, self.f["home_speed"], (0.0, 0.0), None
        if self.fc.z < 4.0:
            self.landing = True
            self.fc.set_mode(autopilot.LAND)
        return LOST_LINK, px, py, max(self.fc.z - 4.0, 0.0), 2.0, (0.0, 0.0), 0.0

    def last_look(self, when: float):
        """What I knew of the others when the radio went silent: which layer is mine, and where to look for them.

        Everybody works this out alone and comes to the same answer: the number decides, but whoever was above somebody stays
        above. If somebody was close by, I am not out of range, and looking for them would only bring everybody to one place.
        """
        x, y, z, *_, ids = self.others(when)
        (mx, my, mz), layer = self.heard_at, {}
        seen = sorted([(mz, self.me, mx, my), *zip(z.tolist(), ids.tolist(), x.tolist(), y.tolist())])
        for zi, i, xi, yi in seen:
            below = [layer[j] for zj, j, xj, yj in seen if j in layer and zi - zj > 2.0 and math.hypot(xi - xj, yi - yj) < 4.0]
            layer[i] = max([i % 6, *(k + 1 for k in below)])
        far = len(x) > 0 and float(np.hypot(x - mx, y - my).min()) > 80.0
        return min(layer[self.me], 8), (float(np.mean(x)), float(np.mean(y))) if far else None

    def in_formation(self, now: float):
        sw, fc = self.sw, self.fc
        if sw.goal != self.goal_seq or self.me not in sw.members:
            return self.stay(now, HOLD, self.goal["alt"])
        rx, ry = sw.ref(now)
        if self.epoch_seen != (sw.term, sw.epoch):                  # new slot: glide from where I am to where I belong
            if self.epoch_seen[1] != sw.epoch or self.mode != FORMATION:
                self.start_off = (fc.x - rx, fc.y - ry, fc.z)
                self.t_shift = now
            self.epoch_seen = (sw.term, sw.epoch)
        ox, oy, oz = self.offsets()[sw.members.index(self.me)]
        dur = max(sw.t0 + sw.dur - self.t_shift, 2.0)
        u = min(max((now - self.t_shift) / dur, 0.0), 1.0)
        soon = min(max((now + 0.6 - self.t_shift) / dur, 0.0), 1.0)  # a drone needs a moment to follow, so the speed comes early
        s, ds = u * u * (3 - 2 * u), 6 * soon * (1 - soon) / dur
        sx, sy, sz = self.start_off
        x, y = rx + sx + (ox - sx) * s, ry + sy + (oy - sy) * s
        z = sz + (sw.z + oz - sz) * s
        self.hold = None
        yaw = sw.heading
        late = math.hypot(x - fc.x, y - fc.y)
        if u > 0.3 and late > 6.0 or u >= 1.0 and (late > 4.0 or abs(z - fc.z) > 4.0):
            # the timetable keeps us apart, but I am far behind it: past the others now, not through the middle of them
            x, y, z = rx + ox, ry + oy, sw.z + oz
            if self.map.is_blocked(x, y, z):
                x, y = self.map.nearest_free(x, y, z)
            x, y, z, ff = self.past_the_others(now, x, y, z, z - 8.0 if z >= 22.0 else z + 8.0)
            return FORMATION, x, y, max(z, 6.0), 7.5, (sw.vx, sw.vy), yaw
        if self.map.is_blocked(x, y, z):
            x, y = self.map.nearest_free(x, y, z)
            return FORMATION, x, y, max(z, 6.0), 6.0, (0.0, 0.0), yaw
        return FORMATION, x, y, max(z, 6.0), 7.5, (sw.vx + (ox - sx) * ds, sw.vy + (oy - sy) * ds), yaw

    def work(self, now: float):
        """Survey mission: fly the tasks this drone has won."""
        c, fc = self.cbba, self.fc
        base = self.goal["alt"]
        task = c.current()
        if task is None:
            return self.stay(now, STANDBY, base + 26.0)             # wait above the working drones
        self.hold = None
        key = (c.mission, task.key)
        if getattr(self, "_task_key", None) != key:
            self._task_key, self.leg, self.t_leg = key, 0, now
            self.path_goal = None
        if task.kind == RELAY:
            d = math.hypot(task.x - fc.x, task.y - fc.y)
            if d < 25.0:
                c.lock()
            return RELAYING, task.x, task.y, task.alt, self.f["cruise"], (0.0, 0.0), None
        layer = task.alt + (self.me % self.s["layers"]) * 5.0 if task.kind == SURVEY else task.alt
        pts = task.path or [(task.x, task.y)]
        if self.leg == 0 and c.locked is None and len(pts) > 1 and task.kind == SURVEY and \
                math.dist(pts[-1], (fc.x, fc.y)) + 3.0 < math.dist(pts[0], (fc.x, fc.y)):
            pts = task.path = pts[::-1]                             # start from the nearer end
        x, y = pts[self.leg]
        if self.map.is_blocked(x, y, layer):
            x, y = self.map.nearest_free(x, y, layer)
        d = math.hypot(x - fc.x, y - fc.y)
        if d < 25.0 and self.leg == 0:
            c.lock()
        if d < 2.5 or now - self.t_leg > 45.0:
            self.leg, self.t_leg = self.leg + 1, now
            if self.leg >= len(pts):
                if c.locked is not None:
                    if task.kind == INSPECT:
                        self.log(f"target at {task.x:.0f} E, {task.y:.0f} N confirmed", "find")
                    elif task.kind == VISIT:
                        self.log(f"visited {task.x:.0f} E, {task.y:.0f} N", "good")
                    c.finish()
                self._task_key = None
                return self.stay(now, TRANSIT, fc.z)
            x, y = pts[self.leg]
        working = self.leg > 0
        return (TASK if working else TRANSIT), x, y, layer, self.f["survey_speed"] if working else self.f["cruise"], (0.0, 0.0), None

    # ---- motion ------------------------------------------------------------------------------
    def steer(self, x, y, z, speed, ff, now) -> tuple[float, float]:
        """Preferred velocity towards (x, y), around whatever blocks the way."""
        fc = self.fc
        bx0, by0, bx1, by1 = self.cfg.site["bounds"]
        x, y = min(max(x, bx0 + 12), bx1 - 12), min(max(y, by0 + 12), by1 - 12)
        level = min(fc.z, z) if abs(z - fc.z) > 3 else z            # while climbing, plan for the height I am at
        d = math.hypot(x - fc.x, y - fc.y)
        if d > 6.0 and level > 5.0:
            g = self.path_goal
            if g is None or math.hypot(g[0] - x, g[1] - y) > 8.0 or abs(g[2] - level) > 3.0 or now - self.t_plan > 4.0:
                self.path = self.map.plan(fc.x, fc.y, x, y, level)
                self.path_goal, self.t_plan = (x, y, level), now
            p = self.path
            while len(p) > 1 and (math.hypot(p[0][0] - fc.x, p[0][1] - fc.y) < 4.0
                                  or self.map.line_free(fc.x, fc.y, *p[1], level)):
                p.pop(0)
            if len(p) > 1:
                rest = math.hypot(p[0][0] - fc.x, p[0][1] - fc.y)
                k = min(speed, 2.5 + 0.6 * rest) / max(rest, 0.1)
                return (p[0][0] - fc.x) * k, (p[0][1] - fc.y) * k
        else:
            self.path = [(x, y)]
        v = min(speed, 0.9 * d, math.sqrt(2 * 2.0 * d))
        vx, vy = ff if d < 1e-6 else ((x - fc.x) / d * v + ff[0], (y - fc.y) / d * v + ff[1])
        n = math.hypot(vx, vy)
        cap = max(speed, 1.0)
        return (vx, vy) if n <= cap else (vx / n * cap, vy / n * cap)

    def avoid(self, vx, vy, vz, z_goal, now) -> tuple[float, float, float]:
        """Last word on every command: change it as little as possible so that nothing gets too close."""
        fc, s = self.fc, self.s
        px, py, pz = fc.x, fc.y, fc.z
        hard, soft = [], []
        for hx, hy in self.hits:
            wx, wy = hx - px, hy - py
            d = math.hypot(wx, wy)
            if d > 0.05:
                hard.append(orca.obstacle_line(wx / d, wy / d, d, s["obstacle_radius"], s["obstacle_tau"], self.f["accel"]))
        for x0, y0, x1, y1 in self.map.zones.values():              # no-fly zones act like walls of any height
            cx, cy = min(max(px, x0), x1), min(max(py, y0), y1)
            wx, wy = cx - px, cy - py
            d = math.hypot(wx, wy)
            if 0.05 < d < 25.0:
                hard.append(orca.obstacle_line(wx / d, wy / d, d, 3.0, s["obstacle_tau"], self.f["accel"]))
        late = min(now - self.t_track, 0.5)
        for tx, ty, tvx, tvy, seen in self.tracks:                  # moving, but silent: perhaps it will not make room for me
            if seen >= 3 and math.hypot(tvx, tvy) > 1.0:            # ... and if it does, head-on we both keep to the right
                soft.append(orca.drone_line(px, py, fc.vx, fc.vy, tx + tvx * late, ty + tvy * late, tvx, tvy,
                                            2 * s["radius"], s["tau"], 0.3, 1.0, right=0.3))
        x, y, z, ux, uy, uz, age, mode, ids = self.others(now)
        self.near_drone = 99.0
        if len(x):
            dx, dy, dz = x - px, y - py, z - pz
            d = np.hypot(dx, dy)
            self.near_drone = float(np.sqrt(d * d + dz * dz).min())
            gap = s["layer_gap"]
            ahead = np.arange(4.0)[:, None]                         # will we share a height within the next 3 s?
            mine = pz + vz * ahead
            mine = np.minimum(mine, max(z_goal, pz)) if vz > 0 else np.maximum(mine, min(z_goal, pz))
            sel = np.nonzero((d < s["neighbour_range"]) & (np.abs(z + uz * ahead - mine) < gap).any(axis=0))[0]
            wx, wy = ux - fc.vx, uy - fc.vy
            t = np.maximum(-(dx * wx + dy * wy) / np.maximum(wx * wx + wy * wy, 0.01), 0.0)      # when we would be closest ...
            miss = np.hypot(dx + wx * t, dy + wy * t)                                            # ... and how close
            fast = wx * wx + wy * wy > 6.0 ** 2
            t = np.minimum(t, s["tau"])
            soon = np.hypot(dx + wx * t, dy + wy * t)
            for j in sel[np.argsort(soon[sel])][:10]:               # the ten that come closest within the next seconds
                r = 2 * s["radius"] + min(0.6 * float(age[j]), 1.5)
                share = 0.5                                         # each makes half of the room
                if mode[j] in (LOST_LINK, FAULT, LANDING) or mode[j] == TAKEOFF and z[j] < 7.0:
                    share = 1.0                                     # this one will not make room for me
                elif fast[j] and t[j] > 1.5 and miss[j] < 0.5 * r:  # head-on we might both dodge to the same side ...
                    share = 0.75 if self.me > ids[j] else 0.25      # ... so the higher number decides while there is time
                tau = s["tau"]
                if self.mode == FORMATION == mode[j]:               # we fly by the same timetable
                    tau = s["formation_tau"]
                elif share == 0.5 and self.mode in (RETURN, LANDING) and mode[j] == RETURN:     # on the way home the one in front goes first
                    first = 1 if self.mode == LANDING else orca.right_of_way(
                        float(dx[j]), float(dy[j]), *self.said, float(ux[j]), float(uy[j]))
                    close = max(-float(dx[j] * wx[j] + dy[j] * wy[j]) / max(float(d[j]), 0.1), 0.0)    # m/s
                    if first > 0 and d[j] - r > close * (0.5 + close / (2.0 * self.f["accel"])):
                        # the other one can still brake and makes room: I only help if it gets really close
                        tau, r = s["front_tau"], r - s["front_room"]
                    elif first < 0:
                        share = 1.0
                jump = 0.3 if abs(dz[j]) < gap or mode[j] == LOST_LINK else 2.0   # still far above or below: no reason to jump aside
                soft.append(orca.drone_line(px, py, fc.vx, fc.vy, float(x[j]), float(y[j]), float(ux[j]), float(uy[j]),
                                            r, tau, jump, share))
            column = (d < 2 * s["radius"] + 0.6) & (np.abs(dz) < gap + 2.5)
            if vz < 0 and (column & (dz < -0.5)).any():
                vz = 0.0
            elif vz > 0 and (column & (dz > 0.5)).any():
                vz = 0.0
        if soft or hard:
            j = 0.12                                                # a little noise breaks perfect symmetry
            want = (vx + self.rng.uniform(-j, j), vy + self.rng.uniform(-j, j))
            # whoever flees at full speed endangers the next one; but if somebody follows, I must be able to keep my speed
            limit = min(self.f["max_speed"], max(4.0, math.hypot(vx, vy) + 1.0, math.hypot(fc.vx, fc.vy)))
            nx, ny = orca.solve(hard, soft, want, limit)
            self.avoiding = math.hypot(nx - vx, ny - vy) > 1.2
            vx, vy = nx, ny
        return vx, vy, vz

    # ---- telemetry to the ground, routed over the mesh ---------------------------------------
    def report(self, now: float) -> None:
        fc, sec = self.fc, self.mesh.sec
        self.report_n += 1
        msg = {"n": self.report_n, "v": round(fc.volt, 2), "a": round(fc.amp, 1), "sat": fc.sats,
               "no": round(self.near_obstacle, 1), "nd": round(self.near_drone, 1), "rej": dict(sec.rejected),
               "noise": round(self.mesh.noise), "cells": len(self.map.cells), "nb": int(self.mesh.up.sum()),
               "path": [[round(a), round(b)] for a, b in self.path[:5]], "swap": self.need_swap,
               "fault": self.fault, "ev": [list(e) for e in list(self.events)[:4]]}
        self.mesh.send_to(0, UNI_REPORT, json.dumps(msg, separators=(",", ":")).encode(), now)
