"""Ground station: node 0 of the mesh plus a small web server for the control page.

The operator's picture is built only from what the mesh delivers: gossip records, routed reports, the leader's block
and the auction messages this node overhears. Simulator truth is passed through separately and marked as such.
"""
from __future__ import annotations

import asyncio
import json
import queue
import select
import struct
import threading
from collections import deque

import numpy as np
from aiohttp import WSMsgType, web

from .agent import APP_CBBA, CAN_WORK, F_AIRBORNE, F_ARMED, F_AVOIDING, F_JAMMED, MAP_CELL, MODES, UNI_ACK, UNI_REPORT, SwarmState
from .autonomy.cbba import KIND_NAMES, NONE, RELAY, SURVEY, VISIT, Cbba
from .autonomy.formation import CLOSEST, SHAPES, slots
from .autonomy.planner import AirspaceMap, popup_key, popup_task, survey_tasks
from .config import GCS_ID, PORT_GCS, PORT_LAUNCH, PORT_SIMCTL, PORT_WORLD, ROOT, TRUTH, Config, callsign, now, udp_socket
from .mesh.node import REC, MeshNode
from .mesh.security import Identity
from .sim import sensors as tt
from .worker import KEYS, fine_timer

SWARM_WIDE = ("interference on channel", "switched to channel", "no contact with the ground station")


class Station:
    """Mesh side of the ground station. Runs in its own thread; `lock` guards everything the web side reads."""

    def __init__(self):
        self.cfg = cfg = Config()
        self.n = cfg.n + 1
        self.lock = threading.RLock()
        self.radio = udp_socket(PORT_GCS)
        self.truth = tt.Truth(TRUTH)
        self.mesh = MeshNode(Identity.load(KEYS, GCS_ID), self.n, cfg.mesh, cfg.radio["channels"], self.send, self,
                             seed=cfg.swarm.get("seed", 1))
        self.mesh.bootstrap()
        self.todo: queue.Queue = queue.Queue()
        self.cbba = Cbba(GCS_ID, speed=cfg.flight["survey_speed"])
        self.sw = SwarmState()
        self.goal: dict = {"kind": "idle"}
        self.goal_seq = 0
        self.zones: dict[int, list] = {}
        self.zone_id = 0
        self.mission = 0
        self.mission_t0 = 0.0
        self.mission_t1: float | None = None
        self.reports: dict[int, dict] = {}
        self.report_t: dict[int, float] = {}
        self.route: dict[int, list[int]] = {}
        self.got: dict[int, deque] = {}
        self.ev_seen: dict[int, int] = {}
        self.map = AirspaceMap(cfg.site["bounds"], [], 5.5)
        self.map_out: deque = deque()
        self.events: deque = deque(maxlen=400)
        self.ev_id = 0
        self.status: dict[int, str] = {}
        self.said: dict[str, deque] = {}
        self.news: dict[str, tuple[float, list[int]]] = {}
        self.world: dict = {}
        self.leader = 0

    # ---- mesh callbacks ----------------------------------------------------------------------
    def send(self, frame: bytes, dst: int, channel: int) -> None:
        self.radio.sendto(b"R" + bytes((0, dst, channel)) + frame, ("127.0.0.1", PORT_WORLD))

    def log(self, text: str, level: str = "info", who: int = 0, at: float | None = None) -> None:
        t = now() if at is None else at
        if text.startswith(SWARM_WIDE):                     # every drone reports these, some much later: once is enough
            times = self.said.setdefault(text, deque(maxlen=200))
            known = any(abs(t - x) < 8.0 for x in times)
            times.append(t)
            if known:
                return
            who = 0
        self.ev_id += 1
        self.events.append({"id": self.ev_id, "t": round(t, 1), "who": who, "level": level, "text": text})

    def record(self, t: float) -> bytes:
        r = np.zeros(1, REC)
        g = self.cfg.site["gcs"]
        r["x"], r["y"], r["z"], r["batt"], r["mode"], r["task"], r["slot"] = g[0] * 10, g[1] * 10, g[2] * 10, 100, 255, 255, 255
        return r.tobytes()

    def swarm_block(self, t: float) -> bytes:
        return self.sw.pack() if self.sw.term else b""

    def on_swarm_block(self, data: bytes) -> None:
        s = SwarmState.unpack(data)
        if s.beats(self.sw):
            self.sw = s

    def map_block(self) -> bytes:
        out = []
        while self.map_out and len(out) < 30:
            c = self.map_out.popleft()
            out.append(MAP_CELL.pack(c, int(self.map.cells[c] / 2), self.map.version[c]))
        return b"".join(out)

    def on_map_block(self, data: bytes) -> None:
        for cell, z, version in MAP_CELL.iter_unpack(data):
            if self.map.merge(cell, z * 2.0, version):
                self.map_out.append(cell)

    def on_app(self, src: int, kind: int, data: bytes) -> None:
        if kind == APP_CBBA and self.goal["kind"] == "survey":
            alt = self.goal["alt"]
            self.cbba.merge(src, data, lambda key, k, x, y: popup_task(key, k, x, y, alt))

    def on_unicast(self, origin: int, kind: int, data: bytes, path: list[int]) -> None:
        if kind != UNI_REPORT:
            return
        t = now()
        m = json.loads(data)
        self.reports[origin], self.report_t[origin], self.route[origin] = m, t, path
        self.got.setdefault(origin, deque(maxlen=20)).append(m["n"])
        fresh = 0
        for seq, level, text, at in m["ev"]:
            fresh = max(fresh, seq)
            if seq > self.ev_seen.get(origin, 0):
                self.ev_seen[origin] = seq
                self.log(text, level, origin, at)
        if fresh:
            self.mesh.send_to(origin, UNI_ACK, struct.pack("<I", self.ev_seen[origin]), t)

    def on_order(self, body: dict, seq: int) -> None:
        if body["op"] == "goal":
            self.goal, self.goal_seq = body, seq
            if body["kind"] == "survey":
                self.cbba.load(body["mid"], self.tasks_for(body))
                self.cbba.seed([tuple(x) for x in body["team"]])
                self.mission_t0, self.mission_t1 = now(), None
        elif body["op"] == "task" and self.goal["kind"] == "survey":
            self.cbba.add(popup_task(body["key"], body["kind"], body["x"], body["y"], self.goal["alt"]))

    def tasks_for(self, body: dict):
        g = self.cfg.site["gcs"]
        return survey_tasks(body, (g[0], g[1]), self.cfg.flight["survey_speed"], self.cfg.mesh["relay_spacing"],
                            self.cfg.mesh["relay_redundancy"])

    # ---- radio thread ------------------------------------------------------------------------
    def run(self) -> None:
        nxt = now()
        while True:
            ready, _, _ = select.select([self.radio], [], [], max(0.0, min(nxt - now(), 0.05)))
            t = now()
            with self.lock:
                if ready:
                    for _ in range(300):
                        try:
                            d = self.radio.recv(65535)
                        except (BlockingIOError, ConnectionResetError):
                            break
                        if d[0] == 82:
                            self.mesh.on_frame(d[2 + 2 * d[1]:], struct.unpack_from("<b", d, 3)[0], t)
                        elif d[0] == 80:
                            self.mesh.on_phy(struct.unpack_from("<b", d, 2)[0], t)
                        elif d[0] == 87:
                            m = json.loads(d[1:])
                            for level, text in m.pop("events"):
                                self.log(text, level)
                            self.world = m
                while not self.todo.empty():
                    try:
                        self.command(self.todo.get(), t)
                    except (KeyError, ValueError, TypeError) as e:
                        self.log(f"command rejected: {e!r}", "bad")
                if t >= nxt:
                    nxt = max(nxt + 0.1, t)
                    self.mesh.tick(t)
                    self.truth.a[0, tt.CHAN] = self.mesh.channel()
                    self.supervise(t)

    def supervise(self, t: float) -> None:
        """Turn the raw picture into the few things an operator wants to be told."""
        ages = self.mesh.ages(t)
        for i in range(1, self.n):
            s = "never" if not np.isfinite(ages[i]) else "ok" if ages[i] < self.cfg.mesh["dead_after"] else "lost"
            old = self.status.get(i, "never")
            if s != old:
                self.status[i] = s
                if s == "lost" or old == "lost":
                    self.news.setdefault(s, (t, []))[1].append(i)
        for s, (since, ids) in list(self.news.items()):     # what happens to many drones at once becomes one message
            if t - since > 1.0:
                del self.news[s]
                names = ", ".join(map(callsign, ids)) if len(ids) < 7 else f"{len(ids)} drones"
                who = ids[0] if len(ids) == 1 else 0
                if s == "lost":
                    self.log(f"no contact with {names} for {self.cfg.mesh['dead_after']:.0f} s", "bad", who)
                else:
                    self.log(f"{names} back in the network", "good", who)
        if self.sw.term and self.sw.leader != self.leader and t - self.sw.stamp < 1.5:
            self.leader = self.sw.leader
        c = self.cbba
        if self.goal["kind"] == "survey" and self.mission_t1 is None and len(c.tasks) and c.done[c.dur < 1000].all():
            self.mission_t1 = t
            self.log(f"survey finished in {t - self.mission_t0:.0f} s", "good")

    # ---- operator commands -------------------------------------------------------------------
    def team(self, t: float) -> list:
        """Who can take part right now, and from where."""
        tab, ages = self.mesh.tab, self.mesh.ages(t)
        return [[i, round(float(tab["x"][i]) / 10), round(float(tab["y"][i]) / 10)] for i in range(1, self.n)
                if ages[i] < 4.0 and int(tab["mode"][i]) in CAN_WORK and tab["batt"][i] >= self.cfg.flight["min_battery_takeoff"]]

    def set_goal(self, body: dict, t: float) -> None:
        body = {"op": "goal", **body, "zones": [[k, *r] for k, r in self.zones.items()]}
        self.mesh.issue(body, t, supersedes=True)

    def command(self, m: dict, t: float) -> None:
        op = m["op"]
        f = self.cfg.flight
        if op in ("takeoff", "hold", "return", "land"):
            self.set_goal({"kind": op, "alt": float(np.clip(m.get("alt", 20), 8, 100))}, t)
            self.log({"takeoff": "take off", "hold": "hold position", "return": "return to pads", "land": "land here"}[op], "cmd")
        elif op == "formation":
            if m["shape"] not in SHAPES:
                raise ValueError("unknown shape")
            route = [[round(float(x), 1), round(float(y), 1)] for x, y in m.get("route", [])][:20]
            self.set_goal({"kind": "formation", "shape": m["shape"], "spacing": float(np.clip(m.get("spacing", 7), CLOSEST, 20)),
                           "alt": float(np.clip(m.get("alt", 40), 12, 100)), "route": route, "heading": m.get("heading"),
                           "speed": float(np.clip(m.get("speed", f["formation_speed"]), 1, 8)), "loop": bool(m.get("loop"))}, t)
            self.log(f"formation: {m['shape']}", "cmd")
        elif op == "survey":
            b = self.cfg.site["bounds"]
            x0, y0, x1, y1 = (float(v) for v in m["area"])
            area = [round(float(np.clip(v, lo + 15, hi - 15))) for v, lo, hi in ((x0, b[0], b[2]), (y0, b[1], b[3]), (x1, b[0], b[2]), (y1, b[1], b[3]))]
            if abs(area[2] - area[0]) < 30 or abs(area[3] - area[1]) < 30:
                raise ValueError("survey area is too small")
            self.mission = (self.mission + 1) & 0xFFFF
            self.set_goal({"kind": "survey", "mid": self.mission, "area": area, "alt": float(np.clip(m.get("alt", 35), 15, 80)),
                           "after": m.get("after", "hold"), "team": self.team(t)}, t)
            self.log(f"survey {abs(area[2] - area[0])} x {abs(area[3] - area[1])} m", "cmd")
        elif op == "drone":
            ids = [int(i) for i in m["ids"] if 0 < int(i) < self.n]
            body = {"op": "drone", "ids": ids, "cmd": m["cmd"]}
            if m["cmd"] == "goto":
                body.update(x=round(float(m["x"]), 1), y=round(float(m["y"]), 1), alt=float(np.clip(m.get("alt", 40), 8, 100)))
            self.mesh.issue(body, t)
            self.log(f"{', '.join(callsign(i) for i in ids[:6])}: {m['cmd']}", "cmd")
        elif op == "zone":
            self.zone_id += 1
            r = [round(float(v)) for v in m["rect"]]
            self.zones[self.zone_id] = [min(r[0], r[2]), min(r[1], r[3]), max(r[0], r[2]), max(r[1], r[3])]
            self.mesh.issue({"op": "zone", "zid": self.zone_id, "rect": self.zones[self.zone_id]}, t)
            self.log("no-fly zone added", "cmd")
        elif op == "zone_clear":
            for z in list(self.zones):
                self.mesh.issue({"op": "zone", "zid": z, "rect": None}, t)
            self.zones.clear()
            self.log("no-fly zones removed", "cmd")
        elif op == "task":
            if self.goal["kind"] != "survey":
                raise ValueError("points can be added while a survey is running")
            x, y = float(m["x"]), float(m["y"])
            self.mesh.issue({"op": "task", "key": popup_key(x, y, VISIT), "kind": VISIT, "x": round(x, 1), "y": round(y, 1)}, t)
            self.log(f"extra point at {x:.0f} E, {y:.0f} N", "cmd")
        elif op == "revoke":
            ids = [int(i) for i in m["ids"] if 0 < int(i) < self.n]
            self.mesh.rekey(ids, t)
            self.log(f"{', '.join(callsign(i) for i in ids)} locked out, keys renewed", "cmd")
        elif op == "sim":
            self.radio.sendto(json.dumps({k: v for k, v in m["cmd"].items()}).encode(), ("127.0.0.1", PORT_SIMCTL))
            if m["cmd"]["op"] == "restart":
                for i in m["cmd"]["ids"]:
                    self.ev_seen.pop(i, None)
        else:
            raise ValueError(f"unknown command {op}")

    # ---- what the control page sees ----------------------------------------------------------
    def snapshot(self) -> dict:
        with self.lock:
            t = now()
            tab, ages, n = self.mesh.tab, self.mesh.ages(t), self.n
            drones = []
            for i in range(1, n):
                r, a = tab[i], ages[i]
                rep = self.reports.get(i, {})
                got = self.got.get(i)
                pdr = None
                if got and len(got) > 3:
                    pdr = round(min(len(set(got)) / max(max(got) - min(got) + 1, 1), 1.0), 2)
                known = bool(np.isfinite(a))
                drones.append({
                    "id": i, "known": known, "age": round(float(a), 2) if known else None, "lost": self.status.get(i) == "lost",
                    "x": float(r["x"]) / 10, "y": float(r["y"]) / 10, "z": float(r["z"]) / 10,
                    "vx": float(r["vx"]) / 100, "vy": float(r["vy"]) / 100, "vz": float(r["vz"]) / 100,
                    "hdg": round(float(r["hdg"]) * 360 / 256), "batt": int(r["batt"]), "mode": MODES[min(int(r["mode"]), len(MODES) - 1)] if known else "offline",
                    "armed": bool(r["flags"] & F_ARMED), "air": bool(r["flags"] & F_AIRBORNE), "avoid": bool(r["flags"] & F_AVOIDING),
                    "jam": bool(r["flags"] & F_JAMMED), "task": int(r["task"]) if r["task"] != 255 else None,
                    "slot": int(r["slot"]) if r["slot"] != 255 else None, "ack": int(r["head"]),
                    "hops": len(self.route[i]) - 1 if i in self.route and t - self.report_t[i] < 4 else None,
                    "via": self.route.get(i), "pdr": pdr, "volt": rep.get("v"), "amp": rep.get("a"), "sat": rep.get("sat"),
                    "near": rep.get("nd"), "obst": rep.get("no"), "nb": rep.get("nb"), "path": rep.get("path"), "swap": rep.get("swap"),
                    "fault": rep.get("fault"), "revoked": i in self.mesh.sec.revoked})
            links = []
            fresh = ages[:n] < 4.0
            fresh[0] = True
            q = np.zeros((n, n), int)
            for i in np.nonzero(fresh)[0]:
                b = tab["links"][i]
                bits = np.stack([(b >> s) & 3 for s in (0, 2, 4, 6)], axis=1).ravel()
                q[i] = bits[:n]
            both = np.minimum(q, q.T)
            for i, j in zip(*np.nonzero(np.triu(both, 1))):
                if fresh[i] and fresh[j]:
                    links.append([int(i), int(j), int(both[i, j])])
            rej: dict[str, int] = dict(self.mesh.sec.rejected)
            for r in self.reports.values():
                for k, v in r.get("rej", {}).items():
                    rej[k] = rej.get(k, 0) + v
            heard = {0}
            todo = [0]
            while todo:
                for j in np.nonzero(both[todo.pop()])[0]:
                    if int(j) not in heard and fresh[j]:
                        heard.add(int(j))
                        todo.append(int(j))
            m = None
            if self.goal["kind"] == "survey" and self.cbba.tasks:
                c = self.cbba
                m = {"id": self.mission, "area": self.goal["area"], "alt": self.goal["alt"], "t": round((self.mission_t1 or t) - self.mission_t0, 1), "finished": self.mission_t1 is not None,
                     "tasks": [[k.key, KIND_NAMES[k.kind], round(k.x, 1), round(k.y, 1), int(c.z[j]) if c.z[j] != NONE else 0, int(c.done[j])]
                               for j, k in enumerate(c.tasks)]}
            sw = self.sw
            return {"type": "state", "t": round(t, 2), "drones": drones, "links": links, "leader": sw.leader if t - sw.stamp < 3 else 0, "term": sw.term,
                    "goal": {k: v for k, v in self.goal.items() if k not in ("team", "zones")}, "acked": sum(1 for d in drones if d["ack"] >= self.mesh.head and d["known"]),
                    "formation": {"x": sw.x, "y": sw.y, "z": sw.z, "heading": sw.heading, "shape": SHAPES[sw.shape], "members": list(sw.members)} if sw.members else None,
                    "mission": m, "zones": [[k, *r] for k, r in self.zones.items()], "cells": [[*self.map.cell_center(c), z] for c, z in self.map.cells.items() if z > 0],
                    "net": {"reach": len(heard) - 1, "channel": self.mesh.channel() + 1, "epoch": self.mesh.sec.epoch, "rejected": rej, "links": len(links), "noise": round(self.mesh.noise)},
                    "world": self.world, "events": list(self.events)[-80:],
                    "truth": [[round(float(v), 1) for v in self.truth.a[i, :3]] for i in range(n)]}

    @staticmethod
    def icons() -> dict:
        """The real slot pattern of each shape for 13 drones, drawn on the buttons."""
        return {k: [[round(x, 2), round(y * (0.45 if k == "sphere" else 1.0) + z, 2)] for x, y, z in slots(k, 13, 1.0).tolist()] for k in SHAPES}

    def scene(self) -> dict:
        c = self.cfg
        return {"type": "scene", "bounds": c.site["bounds"], "gcs": c.site["gcs"], "pads": [c.pad(i) for i in range(1, self.n)],
                "obstacles": c.scene["obstacles"], "targets": c.scene["targets"], "shapes": SHAPES, "icons": self.icons(), "n": c.n, "lat": c.site["lat"], "lon": c.site["lon"],
                "gazebo": (ROOT / "gazebo" / ".pixi" / "envs" / "default" / "python.exe").exists()}


# =============================================================================================
# web side
# =============================================================================================
def build_app(st: Station) -> web.Application:
    from .demo import Demo
    demo = Demo(st)
    app = web.Application()
    app["demo"] = demo

    def handle(m: dict) -> dict:
        if m.get("op") == "demo":
            demo.start() if m.get("on", True) else demo.stop()
        elif m.get("op") in ("quit", "gazebo"):            # for the launcher, not for the swarm
            st.radio.sendto(json.dumps({"op": m["op"]}).encode(), ("127.0.0.1", PORT_LAUNCH))
        elif m.get("op") == "plan":                       # preview only, nothing is sent to the swarm
            tasks = st.tasks_for({"area": m["area"], "alt": m.get("alt", 35)})
            cells = [k for k in tasks if k.kind == SURVEY]
            crew = max(1, len(st.team(now())) - sum(k.kind == RELAY for k in tasks))
            return {"type": "plan", "area": m["area"], "cells": len(cells), "relays": len(tasks) - len(cells),
                    "seconds": round(sum(k.dur + 6 for k in cells) / crew + 25), "at": [[k.x, k.y, k.kind] for k in tasks]}
        else:
            if m.get("manual", True):
                demo.stop()
            st.todo.put(m)
        return {"ok": True}

    async def ws(req: web.Request) -> web.WebSocketResponse:
        s = web.WebSocketResponse(heartbeat=20, max_msg_size=1 << 20)
        await s.prepare(req)
        await s.send_json(st.scene())

        async def feed():
            seen = 0
            while not s.closed:
                d = st.snapshot()
                d["demo"] = demo.status()
                with st.lock:
                    d["events"] = [e for e in st.events if e["id"] > seen][-150:]
                if d["events"]:
                    seen = d["events"][-1]["id"]
                await s.send_str(json.dumps(d, separators=(",", ":")))
                await asyncio.sleep(0.2)

        task = asyncio.create_task(feed())
        try:
            async for msg in s:
                if msg.type == WSMsgType.TEXT:
                    r = handle(json.loads(msg.data))
                    if r.get("type"):
                        await s.send_json(r)
        finally:
            task.cancel()
        return s

    async def state(req):
        d = st.snapshot()
        d["demo"] = demo.status()
        return web.json_response(d)

    async def cmd(req):
        return web.json_response(handle(await req.json()))

    async def index(req):
        return web.FileResponse(ROOT / "web" / "index.html")

    @web.middleware
    async def local_only(req, handler):
        """The page controls the swarm: accept requests only from this computer and from pages served by this server."""
        origin = req.headers.get("Origin")
        if req.url.host not in ("localhost", "127.0.0.1") or origin and origin.split("//")[-1] != req.host:
            return web.Response(status=403, text="cross-origin request refused")
        resp = await handler(req)
        if not resp.prepared:
            resp.headers["Cache-Control"] = "no-store"
        return resp

    app.middlewares.append(local_only)
    app.add_routes([web.get("/", index), web.get("/ws", ws), web.get("/api/state", state), web.post("/api/cmd", cmd),
                    web.static("/", ROOT / "web")])
    return app


def main() -> None:
    fine_timer()
    st = Station()
    threading.Thread(target=st.run, daemon=True).start()
    if hasattr(asyncio, "WindowsSelectorEventLoopPolicy"):
        asyncio.set_event_loop_policy(asyncio.WindowsSelectorEventLoopPolicy())
    web.run_app(build_app(st), host="127.0.0.1", port=st.cfg.web_port, print=None, access_log=None)


if __name__ == "__main__":
    main()
