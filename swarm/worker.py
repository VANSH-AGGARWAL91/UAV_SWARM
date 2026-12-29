"""Hosts the onboard software of several drones in one process.

The drones in a worker share nothing but CPU time: each has its own autopilot socket, keys, map and state, and they
talk to each other through the simulated radio like everyone else. On hardware this file is not needed; one Agent runs
per companion computer.
"""
from __future__ import annotations

import ctypes
import gc
import json
import select
import struct
import sys
import traceback

from .agent import Agent
from .config import PORT_WORKER, PORT_WORLD, RUN, TRUTH, Config, now, udp_socket
from .fc import Autopilot
from .mesh.security import Identity
from .sim import sensors as tt
from .sim.scene import Scene

KEYS = RUN / "keys"


def fine_timer() -> None:
    """Windows sleeps in 15 ms steps unless asked otherwise."""
    if sys.platform == "win32":
        ctypes.windll.winmm.timeBeginPeriod(1)


class Worker:
    PERIOD = 0.1
    GIVE_UP = 20                               # faults in a row (2 s) after which the software of a drone is switched off

    def __init__(self, index: int):
        self.cfg = cfg = Config()
        self.index = index
        self.ids = [i for i in range(1, cfg.n + 1) if cfg.worker_of(i) == index]
        self.truth = tt.Truth(TRUTH)
        self.scene = Scene(cfg.scene["obstacles"], cfg.scene["targets"])
        self.radio = udp_socket(PORT_WORKER + index)
        self.agents: dict[int, Agent] = {}
        self.fcs: dict[int, Autopilot] = {i: Autopilot(i, cfg) for i in self.ids}
        self.next: dict[int, float] = {}
        self.pad_since: dict[int, float] = {}
        self.faults: dict[int, int] = {}
        for k, i in enumerate(self.ids):
            self.create(i)
            self.next[i] = now() + self.PERIOD * k / len(self.ids)
        self.late = 0
        self.errors = 0

    def create(self, i: int) -> None:
        cfg = self.cfg

        def send(frame: bytes, dst: int, channel: int, i=i) -> None:
            self.radio.sendto(b"R" + bytes((i, dst, channel)) + frame, ("127.0.0.1", PORT_WORLD))

        self.faults[i] = 0
        self.agents[i] = Agent(cfg, i, Identity.load(KEYS, i), send, self.fcs[i], tt.Lidar(cfg.lidar, self.scene, self.truth, i),
                               tt.Camera(cfg.camera, self.scene, self.truth, i))

    # ---- simulated world -> drones -----------------------------------------------------------
    def on_radio(self, data: bytes, t: float) -> None:
        kind = data[0]
        if kind == 82:                         # R: a frame that some of my drones received
            n = data[1]
            frame = data[2 + 2 * n:]
            for k in range(n):
                i, rssi = struct.unpack_from("<Bb", data, 2 + 2 * k)
                if i in self.agents:
                    self.guarded(i, t, self.agents[i].mesh.on_frame, frame, rssi, t)
        elif kind == 80:                       # P: noise floor seen by each radio
            for k in range(1, len(data) - 1, 2):
                i, noise = struct.unpack_from("<Bb", data, k)
                if i in self.agents:
                    self.agents[i].mesh.on_phy(noise, t)
        elif kind == 83:                       # S: simulator command
            self.on_sim(json.loads(data[1:]))

    def on_sim(self, m: dict) -> None:
        op = m["op"]
        if op == "param":
            for i in m["ids"]:
                if i in self.fcs:
                    self.fcs[i].set_param(m["name"], m["value"])
        elif op == "battery" and m["id"] in self.fcs:
            self.fcs[m["id"]].command(42651, 1, m["pct"])
        elif op == "scene":
            self.scene.obstacles = m["obstacles"]
            self.scene._rebuild()
        elif op == "restart" and m["id"] in self.fcs:
            i = m["id"]
            self.fcs[i].reset()
            self.create(i)

    def publish(self, i: int, t: float) -> None:
        """Write this drone's true state for the simulator."""
        fc, a, r = self.fcs[i], self.agents[i], self.truth.a[i]
        if fc.truth and t - fc.truth[6] < 1.0:
            x, y, z, vx, vy, vz, at, r[tt.ROLL], r[tt.PITCH] = fc.truth
            dt = t - at
            r[:6] = x + vx * dt, y + vy * dt, z + vz * dt, vx, vy, vz
        else:
            r[:6] = fc.x, fc.y, fc.z, fc.vx, fc.vy, fc.vz
        r[tt.YAW], r[tt.ARMED], r[tt.BATT], r[tt.CHAN], r[tt.MEMBER] = fc.yaw, fc.armed, fc.batt, a.mesh.channel(), a.mesh.joined
        if fc.online:
            r[tt.STAMP] = t

    def ground_crew(self, i: int, t: float) -> None:
        """Swap the battery of a drone that has been sitting on the ground with a low one."""
        fc = self.fcs[i]
        if fc.online and not fc.armed and (fc.batt < 60 or self.agents[i].need_swap):
            if t - self.pad_since.setdefault(i, t) > self.cfg.sim["battery_swap_s"]:
                fc.command(42651, 1, 100)
                self.agents[i].log("battery swapped", "good")
                del self.pad_since[i]
        else:
            self.pad_since.pop(i, None)

    # ---- one drone's software fault must stay on that drone ----------------------------------
    def guarded(self, i: int, t: float, call, *args) -> bool:
        try:
            call(*args)
            return True
        except Exception:
            self.errors += 1
            if self.errors <= 100:
                print(f"--- D{i:02d} at {t:.1f} s")
                traceback.print_exc(file=sys.stdout)
            return False

    def step(self, i: int, t: float) -> None:
        """One step of one drone's software. If a fault does not go away, the software is switched off: the autopilot misses
        its heartbeat and flies home by itself, as it would after a crash of the companion computer."""
        if self.faults[i] >= self.GIVE_UP:
            return
        self.faults[i] = 0 if self.guarded(i, t, self.agents[i].tick, t) else self.faults[i] + 1
        if self.faults[i] == self.GIVE_UP:
            print(f"--- D{i:02d} at {t:.1f} s: software switched off, the autopilot is on its own")

    # ---- loop --------------------------------------------------------------------------------
    def run(self) -> None:
        by_sock = {fc.sock: fc for fc in self.fcs.values()}
        socks = [self.radio, *by_sock]
        t_stat, spent = now(), 0.0
        while True:
            t = now()
            wait = max(0.0, min(self.next.values()) - t)
            ready, _, _ = select.select(socks, [], [], min(wait, 0.05))
            t = now()
            for s in ready:
                if s is self.radio:
                    for _ in range(400):
                        try:
                            data = s.recv(65535)
                        except (BlockingIOError, ConnectionResetError):
                            break
                        self.on_radio(data, t)
                else:
                    by_sock[s].poll(t)
            for i, due in self.next.items():
                if t >= due:
                    self.next[i] = due + self.PERIOD if t - due < self.PERIOD else t + self.PERIOD
                    self.late += t - due > self.PERIOD
                    if not self.truth.a[i, tt.DEAD]:
                        self.step(i, t)
                        self.ground_crew(i, t)
                    self.publish(i, t)
            spent += now() - t
            if t - t_stat > 5.0:
                (RUN / f"worker_{self.index}.json").write_text(
                    json.dumps({"busy": round(spent / (t - t_stat), 3), "late": self.late, "errors": self.errors, "t": round(t, 1),
                                "true_positions": sum(bool(fc.truth) and t - fc.truth[6] < 1.0 for fc in self.fcs.values())}))
                t_stat, spent, self.late = t, 0.0, 0


def main() -> None:
    fine_timer()
    gc.freeze()
    Worker(int(sys.argv[1])).run()


if __name__ == "__main__":
    main()
