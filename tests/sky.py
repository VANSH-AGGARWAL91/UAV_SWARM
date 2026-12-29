"""A sky full of drones without autopilots: every drone runs its real onboard program with its lidar, flight itself is a
simple point mass and the radio only hands around the state of every drone.

Good enough to see who gets too close to whom, and many times faster than 50 real autopilots.
"""
import math
from types import SimpleNamespace

import numpy as np

from swarm import agent as ag
from swarm import fc as autopilot
from swarm.autonomy.formation import MIN_SPACING, assign, slots
from swarm.config import Config
from swarm.mesh.node import cs
from swarm.mesh.security import Identity
from swarm.sim import sensors
from swarm.sim.scene import Scene

DT = 0.1
ACCEL, JERK, REACTION, DELAY = 4.0, 6.0, 0.7, 2   # m/s2, m/s3, s, steps: chosen a little worse than the simulated ArduCopter
LOSS = 0.25                                      # share of radio messages that do not arrive


class PointMass:
    """Stands in for the autopilot of one drone."""

    def __init__(self, x, y, z, batt=90):
        self.x, self.y, self.z, self.batt, self.armed = float(x), float(y), float(z), batt, True
        self.vx = self.vy = self.vz = self.ax = self.ay = self.yaw = self.roll = self.pitch = 0.0
        self.fmode, self.prearm_ok, self.online, self.want = autopilot.GUIDED, True, True, (0.0, 0.0, 0.0)
        self.queue = [self.want] * (DELAY + 1)
        self.true = self.x, self.y, self.z, 0.0, 0.0, 0.0

    airborne = property(lambda s: s.armed and s.z > 0.5)

    def alive(self, now): return True
    def tick(self, now): pass
    def arm(self): pass
    def disarm(self): self.armed = False
    def takeoff(self, alt): pass
    def set_mode(self, m): self.fmode = m
    def velocity(self, vx, vy, vz, yaw): self.want = (vx, vy, vz)

    def move(self, dt):
        """One step. What the onboard program reads afterwards is where the drone was one step before."""
        read, (self.x, self.y, self.z, self.vx, self.vy, self.vz) = self.true, self.true
        self.fall(dt)
        self.true = self.x, self.y, self.z, self.vx, self.vy, self.vz
        if self.armed:
            self.x, self.y, self.z, self.vx, self.vy, self.vz = read

    def fall(self, dt):
        if self.fmode == autopilot.LAND:
            self.want = (0.0, 0.0, -0.7)
        self.queue = [*self.queue[1:], self.want]
        want = self.queue[0]
        ax, ay = (want[0] - self.vx) / REACTION, (want[1] - self.vy) / REACTION
        k = min(1.0, ACCEL / max(math.hypot(ax, ay), 1e-6))
        dx, dy = ax * k - self.ax, ay * k - self.ay
        j = min(1.0, JERK * dt / max(math.hypot(dx, dy), 1e-6))
        self.ax, self.ay = self.ax + dx * j, self.ay + dy * j
        self.vx, self.vy = self.vx + self.ax * dt, self.vy + self.ay * dt
        self.vz += max(-2.5, min(2.5, (self.want[2] - self.vz) / 0.4)) * dt
        self.x, self.y, self.z = self.x + self.vx * dt, self.y + self.vy * dt, max(self.z + self.vz * dt, 0.0)
        if self.z < 0.3 and self.fmode == autopilot.LAND:
            self.armed, self.vx, self.vy, self.vz = False, 0.0, 0.0, 0.0


class Sky:
    def __init__(self, keys, places, seed=0):
        """keys = folder with the identities, places = one (x, y, z) per drone, drone 1 first."""
        self.cfg, self.t, self.radio, self.seq = Config(n=len(places)), 1000.0, True, 0
        self.truth, self.rng = SimpleNamespace(a=np.zeros((64, sensors.COLS))), np.random.default_rng(seed)
        places = np.asarray(places, float) + self.rng.uniform(-0.3, 0.3, (len(places), 3))
        scene = Scene(self.cfg.scene["obstacles"], self.cfg.scene["targets"])
        self.d = [ag.Agent(self.cfg, i + 1, Identity.load(keys, i + 1), lambda *_: None, PointMass(*p),
                           sensors.Lidar(self.cfg.lidar, scene, self.truth, i + 1), None) for i, p in enumerate(places)]
        for a in self.d:
            a.t_prev, a.mode, a.t_up, a.mesh.last_heard = self.t, ag.HOLD, self.t - 60.0, self.t
            a.goal = {"kind": "wait"}                # keeps its place until the first order
        self.closest, self.pair, self.when, self.near, self.log = 99.0, None, 0.0, {}, {}
        self.on_air = []
        self.publish(range(len(self.d)))
        self.receive(0.0)

    def silence(self, jammed=True):
        """From now on no drone hears any other."""
        self.radio = False
        for a in self.d:
            a.mesh.jam_since = self.t if jammed else None

    def order(self, kind, **m):
        self.seq += 1
        for a in self.d:
            a.t_prev = self.t
            a.on_order({"op": "goal", "kind": kind, "alt": 40.0, "zones": [], "t": self.t, **m}, self.seq)

    def publish(self, who):
        for i in who:
            r = np.frombuffer(self.d[i].record(self.t), ag.REC)[0].copy()
            r["id"], r["t"] = i + 1, cs(self.t)
            self.on_air.append(r)

    def receive(self, loss):
        for r in self.on_air:
            lucky = self.rng.random(len(self.d)) >= loss
            for b, ok in zip(self.d, lucky):
                if ok or b.me == r["id"]:
                    b.mesh.tab[r["id"]] = r
        self.on_air = []

    def step(self):
        for a in self.d:
            self.truth.a[a.me, :3], self.truth.a[a.me, sensors.STAMP] = a.fc.true[:3], self.t
        self.receive(LOSS)                           # what was sent one step ago arrives now
        if self.radio:                               # everybody reports five times a second, not all at the same moment
            self.publish(range(round(self.t / DT) % 2, len(self.d), 2))
        for a in self.d:
            if self.radio:
                a.mesh.last_heard = self.t
                a.mesh.tab["t"][0] = cs(self.t)
            a.t_prev = self.t
            if a.fc.airborne:
                if self.t >= a.t_sense:
                    a.t_sense = self.t + 0.2
                    a.sense(self.t)
                self.think(a)
                a.fly(self.t, DT)
        for a in self.d:
            if a.fc.armed:
                a.fc.move(DT)
        self.t += DT
        self.referee()

    def think(self, a):
        """What drone a works out together with the others before it flies. Nothing, unless they are a Team."""

    def referee(self):
        """Smallest distance between any two drones in the air, and every pair closer than 2 m."""
        up = [a for a in self.d if a.fc.armed and a.fc.true[2] > 1.5]
        if len(up) > 1:
            p = np.array([a.fc.true[:3] for a in up])
            i, j = np.triu_indices(len(up), 1)
            d = np.linalg.norm(p[i] - p[j], axis=1)
            for k in np.nonzero(d < 2.0)[0]:
                pair = (up[i[k]].me, up[j[k]].me)
                if d[k] < self.near.get(pair, 9.0):
                    self.near[pair], self.log[pair] = float(d[k]), (self.t, float(p[i[k], 2]))
            k = int(d.argmin())
            if d[k] < self.closest:
                self.closest, self.pair, self.when = float(d[k]), (up[i[k]].me, up[j[k]].me), self.t

    def fly(self, seconds, until=None):
        for _ in range(round(seconds / DT)):
            self.step()
            if until and until():
                break

    def home(self):
        """How many are down on their own pad."""
        return sum(not a.fc.armed and math.hypot(a.fc.x - a.pad[0], a.fc.y - a.pad[1]) < 1.5 for a in self.d)


class Team(Sky):
    """The same sky with drones that also elect a leader, follow it, and share out work among themselves."""

    def __init__(self, keys, places, seed=0):
        self.said = []                               # (who said it, what the others do with it)
        super().__init__(keys, places, seed)
        for a in self.d:
            a.mesh.sec.epoch, a.t_joined = 1, self.t - 60.0
            a.mesh.broadcast = lambda kind, data, me=a.me: self.said.append((me, lambda b: b.on_app(me, kind, data)))
            a.camera = SimpleNamespace(look=lambda: [])

    def publish(self, who):
        super().publish(who)
        for i in who:
            block = self.d[i].swarm_block(self.t)
            if block:
                self.said.append((i + 1, lambda b, block=block: b.on_swarm_block(block)))

    def receive(self, loss):
        super().receive(loss)
        said, self.said = self.said, []
        for me, tell in said:
            for b in self.d:
                if b.me != me and self.rng.random() >= loss:
                    tell(b)

    def think(self, a):
        a.elect(self.t)
        if a.sw.leader == a.me:
            a.lead(self.t, DT)
        if a.goal["kind"] == "survey":
            a.auction(self.t)

    def in_place(self):
        """Has the formation of the latest order been formed, with at least 9 of 10 drones within 1.5 m of their places?"""
        a = next((a for a in self.d if a.sw.leader == a.me), None)
        if a is None or a.sw.goal != self.seq or len(a.sw.members) < len(self.d):
            return False
        off = a.offsets() + (a.sw.x, a.sw.y, a.sw.z)
        return np.quantile([math.dist(self.d[i - 1].fc.true[:3], p) for i, p in zip(a.sw.members, off)], 0.9) < 1.5


def formation(shape, n, spacing, alt, at=(0.0, 0.0), before=()):
    """Places of n drones that flew from their pads into this formation, by way of the shapes listed in `before`."""
    cfg = Config(n=n)
    p = np.array([(*cfg.pad(i + 1), 0.0) for i in range(n)])
    for name in (*before, shape):                    # the more shapes, the less their order has to do with the pads
        s = slots(name, n, max(spacing, MIN_SPACING.get(name, 0.0))) + (at[0], at[1], alt)
        p = s[assign(p, s)]
    return p
