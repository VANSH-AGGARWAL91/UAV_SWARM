"""Leaving a formation and coming back to it, from every kind of place, while all the others keep still.

A drone in the middle of a formation cannot leave sideways: there is less room between the others than it needs. Before there was a
planner for this, up to 7 of 10 places were a trap for a drone with an empty battery.
"""
import math

import numpy as np
import pytest

from swarm import agent as ag
from swarm import fc as autopilot
from swarm.autonomy import crowd, formation
from swarm.mesh.node import cs
from test_agent import T, FakeFC, drone, keys, leader  # noqa: F401  (keys is a fixture)


class Flying(FakeFC):
    """Follows velocity commands like a real drone, a little late."""

    def set_mode(self, m):
        self.fmode = m

    def step(self, dt=0.1):
        want = (0.0, 0.0, -0.7) if self.fmode == autopilot.LAND else self.v[:3]
        for k, w in zip(("x", "y", "z"), want):
            v = getattr(self, "v" + k)
            v += (w - v) * 0.2
            setattr(self, "v" + k, v)
            setattr(self, k, getattr(self, k) + v * dt)


def fly_alone(keys, what, shape, n, slot, centre, alt, limit=100.0):
    """One drone leaves its place (or returns to it). Returns (seconds, closest distance to another drone)."""
    pos = formation.slots(shape, n, 7.0) + (*centre, alt)
    a = drone(keys, me=1)
    pads = np.array([(*a.cfg.pad(i), 12.0) for i in range(1, n + 1)])
    place = formation.assign(pads, pos)                               # place of each drone, the way the leader hands them out
    me = int(np.nonzero(place == slot)[0][0]) + 1
    a = drone(keys, me=me)
    start = pos[slot] if what == "leave" else (*a.pad, 7.0)
    a.fc = fc = Flying(*map(float, start), batt=20 if what == "leave" else 95)
    fc.v = (0.0, 0.0, 0.0, 0.0)
    a.mesh.sec.install(1, bytes(32))
    a.goal, a.goal_seq = {"kind": "formation", "alt": alt, "shape": shape, "spacing": 7.0}, 1
    sw = a.sw
    sw.term, sw.leader, sw.goal, sw.epoch, sw.shape, sw.spacing = 1, 50, 1, 1, formation.SHAPES.index(shape), 7.0
    sw.x, sw.y, sw.z, sw.t0, sw.dur = *centre, alt, T - 30, 5.0
    sw.members = bytes(int(np.nonzero(place == k)[0][0]) + 1 for k in range(n))
    a.mode = ag.FORMATION if what == "leave" else ag.HOLD
    for i in range(1, n + 1):
        if i != me:
            q = a.mesh.tab[i]
            q["id"], q["mode"], q["flags"] = i, ag.FORMATION, ag.F_AIRBORNE
            q["x"], q["y"], q["z"] = [round(10 * v) for v in pos[place[i - 1]]]
    others, closest, t = np.delete(pos, slot, 0), 99.0, T
    while t < T + limit:
        t += 0.1
        a.mesh.tab["t"][:n + 1] = cs(t)
        a.mesh.last_heard = a.t_prev = sw.stamp = t
        a.fly(t, 0.1)
        fc.step()
        closest = min(closest, float(np.linalg.norm(others - (fc.x, fc.y, fc.z), axis=1).min()))
        if fc.z < 1.2 if what == "leave" else math.dist((fc.x, fc.y, fc.z), pos[slot]) < 1.0:
            return t - T, closest
    return math.inf, closest


@pytest.mark.parametrize("shape", formation.SHAPES)
@pytest.mark.parametrize("what", ["leave", "join"])
def test_every_place_can_be_left_and_reached(keys, shape, what):
    for slot, centre in ((0, (0.0, 0.0)), (4, (120.0, -60.0)), (7, (0.0, 0.0)), (11, (120.0, -60.0)), (12, (0.0, 0.0)), (18, (120.0, -60.0))):
        seconds, closest = fly_alone(keys, what, shape, 20, slot, centre, 40.0)
        assert seconds < 70 and closest > 4.3, (what, shape, slot, centre, seconds, closest)


@pytest.mark.parametrize("slot", [0, 10, 24, 39, 49])
def test_even_from_inside_a_sphere_of_fifty(keys, slot):
    seconds, closest = fly_alone(keys, "leave", "sphere", 50, slot, (0.0, 0.0), 45.0)
    assert seconds < 70 and closest > 4.3


def test_random_crowds_are_passed_with_room_to_spare():
    rng = np.random.default_rng(5)
    done = 0
    for _ in range(60):
        c = rng.uniform((-30, -30, 15), (30, 30, 45), (60, 3))
        keep = [0]
        for i in range(1, len(c)):
            if np.linalg.norm(c[keep] - c[i], axis=1).min() > 8:
                keep.append(i)
        c = c[keep]
        a, b = (*rng.uniform(-40, 40, 2), 50.0), (*rng.uniform(-40, 40, 2), 8.0)
        way, p, t = crowd.WayThrough(), np.array(a), 0.0
        while np.linalg.norm(p - b) > 0.5 and t < 200:
            q = np.array(way.next_point(t, tuple(p), b, c, 30.0))
            step = q - p
            p = p + step * min(1.0, 0.5 / max(np.linalg.norm(step), 1e-9))
            d, dz = np.hypot(c[:, 0] - p[0], c[:, 1] - p[1]), np.abs(c[:, 2] - p[2])
            assert not ((d < 4.0) & (dz < 4.5)).any()
            t += 0.1
        done += t < 200
    assert done >= 57                                                  # a random crowd may really be closed on all sides


def test_leader_keeps_a_sphere_high_enough_to_pass_below_it(keys):
    a = leader(keys, shape="sphere", alt=14.0)
    a.lead(T + 1, 0.1)
    assert a.sw.z + a.offsets()[:, 2].min() >= 13.9
