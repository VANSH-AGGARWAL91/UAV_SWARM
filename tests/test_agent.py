"""Decisions one drone takes on its own: battery, landing, lost radio, lost ground station. No autopilot needed."""
import math
from types import SimpleNamespace

import numpy as np
import pytest

from swarm import agent as ag
from swarm import fc as autopilot
from swarm.config import Config
from swarm.mesh.node import cs
from swarm.mesh.security import Identity, provision

T = 1000.0


class FakeFC:
    """An autopilot that is where the test says it is and remembers what it was told."""

    def __init__(self, x=0.0, y=0.0, z=30.0, batt=90, armed=True):
        self.x, self.y, self.z, self.batt, self.armed = x, y, z, batt, armed
        self.vx = self.vy = self.vz = self.yaw = self.roll = self.pitch = 0.0
        self.fmode, self.prearm_ok, self.online, self.modes, self.refusal = autopilot.GUIDED, True, True, [], ""

    airborne = property(lambda s: s.armed and s.z > 1.0)

    def alive(self, now): return True
    def tick(self, now): pass
    def set_mode(self, m): self.modes.append(m)
    def arm(self): self.modes.append("arm")
    def disarm(self): self.modes.append("disarm")
    def takeoff(self, alt): self.modes.append("takeoff")
    def velocity(self, *v): self.v = v


@pytest.fixture(scope="module")
def keys(tmp_path_factory):
    d = tmp_path_factory.mktemp("keys")
    provision(d, 51)
    return d


def drone(keys, me=7, **fc):
    cfg = Config(n=50)
    a = ag.Agent(cfg, me, Identity.load(keys, me), lambda *_: None, FakeFC(**fc), None, None)
    a.t_prev = T
    a.mesh.last_heard = T
    a.mesh.tab["t"][0] = cs(T)                       # the ground station was heard just now
    return a


def goal(a, kind="takeoff", **m):
    a.on_order({"op": "goal", "kind": kind, "alt": 40.0, "zones": [], **m}, 1)


def test_empty_battery_goes_home_and_stays_down_until_swapped(keys):
    a = drone(keys, x=100.0, batt=15)
    goal(a)
    assert a.wants_flight(T)
    mode, x, y, *_ = a.decide(T, 0.1)
    assert mode == ag.RETURN and (x, y) == a.pad
    assert a.override["cmd"] == "low_battery" and not a.wants_flight(T)
    a.fc.z, a.fc.armed, a.fc.x, a.fc.y = 0.0, False, *a.pad
    a.on_ground(T + 1)
    assert a.need_swap and a.mode == ag.READY and a.fc.modes == []
    a.fc.batt = 100
    a.on_ground(T + 30)
    assert a.override is None and a.wants_flight(T + 30)


def test_a_battery_change_puts_a_full_battery_into_the_simulator():
    fc, sent = autopilot.Autopilot.__new__(autopilot.Autopilot), []
    fc.me = 1
    fc.mav = SimpleNamespace(param_set_send=lambda *a: sent.append((a[2], a[3])), command_long_send=lambda *a: sent.append(a[2:6]))
    fc.reset()
    for _ in range(3):
        fc.new_battery()
    volts = [12.6] + [v for name, v in sent[::2] if name == b"SIM_BATT_VOLTAGE"]
    assert len(volts) == 4 and all(a != b and b > 12.5 for a, b in zip(volts, volts[1:]))      # it only reacts to a change
    assert sent[1::2] == [(42651, 0, 1, 100)] * 3


def test_a_drone_that_cannot_start_says_why(keys):
    a = drone(keys, z=0.0, armed=False)
    a.fc.prearm_ok, a.fc.refusal = False, "Compass not healthy"
    for s in range(120):
        a.on_ground(T + s)
        assert a.mode == ag.INIT and bool(a.events) == (s > 90)      # not during a normal start
    assert [e[2] for e in a.events] == ["cannot start: Compass not healthy"]


def test_drones_do_not_all_leave_for_a_new_battery_at_once(keys):
    floors = sorted(drone(keys, me=i, x=0, y=0).battery_floor() for i in range(1, 51))
    assert floors[0] >= 22 and floors[-1] < 50
    for level in range(22, 48, 2):                  # never more than a handful within two percent
        assert sum(level <= f < level + 2 for f in floors) <= 7


def test_battery_floor_grows_with_the_way_home(keys):
    a = drone(keys)
    near = a.battery_floor()
    a.fc.x += 500
    assert a.battery_floor() == pytest.approx(near + 10, abs=1.0)


def test_land_here_lands_here(keys):
    a = drone(keys, x=60.0, y=-60.0, z=30.0)
    goal(a)
    a.on_order({"op": "drone", "cmd": "land", "ids": [7]}, 2)
    mode, x, y, z, *_ = a.decide(T, 0.1)
    assert mode == ag.LANDING and math.hypot(x - 60, y + 60) < 0.1 and z == 26.0


def test_land_here_avoids_roofs_and_parked_drones(keys):
    a = drone(keys, x=150.0, y=95.0, z=30.0)        # above building B1
    goal(a)
    a.on_order({"op": "drone", "cmd": "land", "ids": [7]}, 2)
    mode, x, y, *_ = a.decide(T, 0.1)
    assert mode == ag.RETURN and not a.map.is_blocked(x, y, 1.0) and math.hypot(x - 150, y - 95) < 45
    b = drone(keys, x=60.0, y=-60.0, z=30.0)
    r = b.mesh.tab[9]
    r["id"], r["t"], r["x"], r["y"], r["z"], r["flags"] = 9, cs(T), 600, -600, 0, 0
    goal(b)
    b.on_order({"op": "drone", "cmd": "land", "ids": [7]}, 2)
    mode, x, y, *_ = b.decide(T, 0.1)
    assert 2.9 < math.hypot(x - 60, y + 60) < 8


def test_swarm_comes_home_when_the_ground_station_is_silent(keys):
    a = drone(keys, x=100.0, y=50.0, z=40.0)
    goal(a, "formation", shape="grid", spacing=7, route=[], speed=5, loop=False)
    limit = a.cfg.safety["ground_timeout"]
    a.mesh.last_heard = T + limit - 2                # the other drones are still there
    assert a.decide(T + limit - 2, 0.1)[0] != ag.RETURN
    a.mesh.last_heard = T + limit + 1
    mode, x, y, *_ = a.decide(T + limit + 1, 0.1)
    assert mode == ag.RETURN and (x, y) == a.pad and not a.wants_flight(T + limit + 1)
    a.mesh.tab["t"][0] = cs(T + limit + 5)           # contact again: it still waits for a new order
    assert a.decide(T + limit + 5, 0.1)[0] == ag.RETURN and not a.wants_flight(T + limit + 5)
    goal(a)
    assert a.wants_flight(T + limit + 6)


def test_lone_drones_climb_first_and_the_lowest_goes_home_first(keys):
    leaves = {}
    for i in range(1, 7):
        a = drone(keys, me=i, x=200.0, y=0.0, z=40.0)
        goal(a)
        a.mesh.last_heard = T
        a.mesh.tab["t"][0] = cs(T + 80)
        mode, x, y, z, *_ = a.decide(T + 6, 0.1)
        assert mode == ag.LOST_LINK and abs(x - 200) < 1 and z == 40.0             # wait a moment on the spot
        a.mode = ag.LOST_LINK
        mode, x, y, z, *_ = a.decide(T + 14, 0.1)
        assert abs(x - 200) < 1 and z >= ag.LOST_LINK_ALT                          # then straight up
        a.fc.z = z
        for t in range(15, 90):
            mode, x, y, z, *_ = a.decide(T + t, 0.1)
            if (x, y) == a.pad:                                                    # then home
                break
        leaves[z] = t
    heights = sorted(leaves)
    assert len(heights) == 6 and ag.LOST_LINK_ALT <= heights[0] and heights[-1] < 120 and min(np.diff(heights)) >= 5
    assert min(np.diff([leaves[z] for z in heights])) >= 8


def test_a_jammed_drone_does_not_look_for_the_others(keys):
    a = drone(keys, x=200.0, y=0.0, z=40.0)
    goal(a)
    a.regroup = (300.0, 300.0)
    a.mode, a.fc.z = ag.LOST_LINK, 90.0
    a.hold, a.above_traffic = (200.0, 0.0, 90.0), True
    a.mesh.tab["t"][0] = cs(T + 20)
    a.mesh.jam_since = None
    assert a.decide(T + 20, 0.1)[1:3] == (300.0, 300.0)
    a.mesh.jam_since = T
    assert a.decide(T + 20, 0.1)[1:3] == (200.0, 0.0)
    assert a.decide(T + 80, 0.1)[1:3] == a.pad


def test_nobody_looks_for_a_swarm_that_was_close_by(keys):
    for x, there in ((210.0, False), (320.0, True)):
        a = drone(keys, x=200.0, y=0.0, z=40.0)
        b = drone(keys, me=8, x=x, y=0.0, z=40.0)
        a.decide(T, 0.1)
        a.mesh.tab[8] = np.frombuffer(b.record(T), ag.REC)[0]
        a.mesh.tab["id"][8], a.mesh.tab["t"][8] = 8, cs(T)
        assert (a.last_look(T)[1] is not None) == there


def test_landing_on_the_own_pad_is_finished_without_radio(keys):
    a = drone(keys, z=10.0)
    a.fc.x, a.fc.y = a.pad
    goal(a, "return")
    a.mode = ag.LANDING
    a.mesh.last_heard = T - 20
    mode, x, y, z, *_ = a.decide(T, 0.1)
    assert mode == ag.LANDING and (x, y) == a.pad and z < 10


def test_a_drone_that_came_home_without_radio_stays_down_until_it_hears_the_swarm(keys):
    a = drone(keys, z=0.0, armed=False)
    a.fc.x, a.fc.y = a.pad
    a.mesh.sec.install(1, bytes(32))                 # member of the network
    goal(a, "formation", shape="grid", spacing=7, route=[], speed=5, loop=False)
    a.goal_t = T - 60
    for t in range(0, 40):                           # still alone: the order to fly in formation does not count
        a.mesh.last_heard = T - 20
        a.on_ground(T + t)
    assert a.mode == ag.READY and a.fc.modes == []
    a.mesh.last_heard = T + 40
    a.on_ground(T + 41)
    assert a.fc.modes == []                          # one message is not enough
    a.mesh.last_heard = T + 45
    a.on_ground(T + 45.5)
    assert a.mode == ag.ARMING and "arm" in a.fc.modes


def test_without_radio_the_way_home_is_level_and_slow(keys):
    a = drone(keys, x=100.0, y=50.0, z=40.0, batt=15)                # an empty battery does not wait for the radio
    goal(a)
    a.mesh.last_heard = T - 2
    mode, x, y, z, speed, *_ = a.decide(T, 0.1)                      # the lidar looks neither up nor down
    assert mode == ag.RETURN and (x, y) == a.pad and z == 40.0 and speed == a.f["home_speed"]
    a.fc.x, a.fc.y = a.pad[0] + 1.0, a.pad[1]
    mode, x, y, z, *_ = a.decide(T, 0.1)
    assert mode == ag.LANDING and z < 40.0


# ---- making room for others ------------------------------------------------------------------------
def meets(a, i, x, y, vx, mode=ag.TRANSIT):
    """Drone a has just heard that drone i flies at the same height, x metres ahead of it and y to its left."""
    r = a.mesh.tab[i]
    r["id"], r["t"], r["flags"], r["mode"] = i, cs(T), ag.F_AIRBORNE, mode
    r["x"], r["y"], r["z"], r["vx"] = round((a.fc.x + x) * 10), round((a.fc.y + y) * 10), round(a.fc.z * 10), round(vx * 100)


def sideways(a, vx):
    """How fast it turns away if it wants to fly straight on at vx."""
    return abs(a.avoid(vx, 0.0, 0.0, a.fc.z, T)[1])


def test_head_on_the_higher_number_turns_away(keys):
    turns = {}
    for me, other in ((7, 30), (30, 7)):
        for vx in (8.0, 2.0):
            a = drone(keys, me=me, x=-150.0, y=250.0)
            a.fc.vx = vx
            meets(a, other, 3.0 * 2 * vx, 0.3, -vx)                  # they would meet in 3 s
            turns[me, vx] = sideways(a, vx)
    assert turns[30, 8.0] > 3 * turns[7, 8.0]
    assert turns[30, 2.0] < 2 * turns[7, 2.0]                        # slowly there is time enough to sort it out together


def test_no_jump_aside_while_the_other_one_is_still_far_above(keys):
    push = {}
    for above in (3.0, 6.0):
        a = drone(keys, x=-150.0, y=250.0)
        meets(a, 9, 0.5, 0.0, 0.0, ag.LANDING)
        a.mesh.tab[9]["z"], a.mesh.tab[9]["vz"] = round((a.fc.z + above) * 10), -180
        push[above] = math.hypot(*a.avoid(0.0, 0.0, 0.0, a.fc.z, T)[:2])
    assert push[3.0] > 3.5 and 0.5 < push[6.0] < 2.5


def test_a_landing_drone_only_moves_aside_if_the_other_one_cannot_brake_any_more(keys):
    push = {}
    for speed in (3.0, 8.0):
        a = drone(keys, x=-150.0, y=250.0)
        a.mode = ag.LANDING
        meets(a, 9, -12.0, 1.0, speed, ag.RETURN)
        push[speed] = math.hypot(*a.avoid(0.0, 0.0, -1.0, 0.0, T)[:2])
    assert push[3.0] < 0.3 and push[8.0] > 0.6


def test_a_drone_that_wants_to_brake_keeps_its_speed_if_somebody_follows_closely(keys):
    a = drone(keys, x=-150.0, y=250.0)
    a.fc.vx = 8.0
    assert a.avoid(3.0, 0.0, 0.0, a.fc.z, T)[0] == 3.0               # nobody there: brake
    meets(a, 9, -4.8, 0.2, 8.0)
    assert a.avoid(3.0, 0.0, 0.0, a.fc.z, T)[0] > 6.5


def test_a_fast_oncoming_drone_counts_more_than_ten_companions(keys):
    a = drone(keys, me=30, x=-150.0, y=250.0)
    a.fc.vx = 8.0
    for i in range(1, 12):                                           # they fly along on both sides, 9 m away and more
        meets(a, i, 5.0 * (i // 2) - 12, 9.0 if i % 2 else -9.0, 8.0)
    assert sideways(a, 8.0) < 0.3
    meets(a, 12, 45.0, 0.3, -8.0)
    assert sideways(a, 8.0) > 0.6


def test_a_drone_announces_what_it_is_about_to_do(keys):
    a = drone(keys, x=-150.0, y=250.0)
    a.mode, a.fc.vx = ag.HOLD, 2.0
    goal(a)
    a.on_order({"op": "drone", "cmd": "goto", "ids": [7], "x": 0.0, "y": 250.0, "alt": 30.0}, 2)
    says = lambda: np.frombuffer(a.record(T), ag.REC)[0]["vx"] / 100
    assert says() == 2.0
    a.fly(T, 0.1)
    assert a.fc.v[0] > 7 and says() == pytest.approx((2.0 + a.fc.v[0]) / 2, abs=0.01)
    a.fc.fmode, a.landing = autopilot.LAND, True                     # now the autopilot decides, not the last order
    a.fly(T, 0.1)
    assert says() == 2.0


# ---- leading a formation ---------------------------------------------------------------------------
def leader(keys, shape="grid", n=20, at=(0.0, 0.0), alt=14.0, route=()):
    """A drone that leads n drones which are exactly where they should be."""
    a = drone(keys, me=1, x=at[0], y=at[1], z=alt)
    goal(a, "formation", shape=shape, spacing=7.0, route=[list(p) for p in route], speed=5.0, loop=False, heading=90)
    a.goal["alt"] = alt
    a.sw.term, a.sw.leader = 1, 1
    off = ag.formation.rotate(ag.formation.slots(shape, n, 7.0), 90)
    a.follow = lambda t: place(a, off, t)
    place(a, off, T, at + (alt,))
    a.lead(T, 0.1)
    return a


def place(a, off, t, ref=None):
    r = ref or (a.sw.x, a.sw.y, a.sw.z)
    members = a.sw.members or bytes(range(1, len(off) + 1))
    for k, i in enumerate(members):
        q = a.mesh.tab[i]
        q["id"], q["t"], q["mode"], q["flags"] = i, cs(t), ag.FORMATION, ag.F_AIRBORNE
        q["x"], q["y"], q["z"] = [round(10 * (r[c] + off[k][c])) for c in range(3)]


def drive(a, seconds):
    """Let the reference point move with drones that follow perfectly. Returns where it went."""
    path, t = [], T
    a.sw.t0, a.sw.dur = T - 60, 1.0
    for _ in range(int(seconds * 10)):
        t += 0.1
        a.follow(t)
        a.sw.dur = 0.0
        a.lead(t, 0.1)
        path.append((a.sw.x, a.sw.y, a.sw.z))
    return np.array(path)


@pytest.mark.parametrize("shape, ordered, flown", [("grid", 5.0, 6.0), ("grid", 9.0, 9.0), ("sphere", 6.0, 7.0)])
def test_there_is_always_room_to_change_places(keys, shape, ordered, flown):
    a = leader(keys, shape=shape)
    a.goal, a.goal_seq = {**a.goal, "spacing": ordered}, a.goal_seq + 1
    a.lead(T + 0.1, 0.1)
    assert a.sw.spacing == flown


def test_the_timetable_of_a_formation_change_can_be_flown(keys):
    for shape in ag.formation.SHAPES:
        a = leader(keys, shape="circle")
        a.goal, a.goal_seq = {**a.goal, "shape": shape, "alt": 14.0}, a.goal_seq + 1
        t = a.mesh.tab[1:21]
        was = np.stack([t["x"], t["y"]], axis=1) / 10.0
        a.lead(T + 0.1, 0.1)
        to = a.offsets()[:, :2] + (a.sw.x, a.sw.y)
        far = max(math.dist(was[i - 1], to[k]) for k, i in enumerate(a.sw.members))
        assert 6 * far / a.sw.dur ** 2 < 1.6 and 1.5 * far / a.sw.dur < 7.0      # strongest braking, highest speed


def test_a_drone_far_behind_the_timetable_flies_past_the_others_not_through_them(keys):
    a = leader(keys, alt=55.0)                                       # 20 drones, all of them in their places except this one
    a.mode, a.sw.t0, a.sw.dur, a.t_shift, a.epoch_seen = ag.FORMATION, T, 10.0, T, (a.sw.term, a.sw.epoch)
    ox, oy, _ = a.offsets()[a.sw.members.index(a.me)]
    a.start_off = (ox - 40.0, oy, 55.0)
    x, y, z = {}, {}, {}
    for behind in (1.0, 20.0):
        a.fc.x = a.sw.x + ox - 40.0 * (1 - 0.8 ** 2 * 1.4) - behind   # where the timetable wants it after 8 of 10 seconds, minus that
        a.fc.y = a.sw.y + oy
        _, x[behind], y[behind], z[behind], *_ = a.in_formation(T + 8.0)
    assert z[1.0] == 55.0 and x[1.0] == pytest.approx(a.sw.x + ox - 40.0 * (1 - 0.8 ** 2 * 1.4))
    assert abs(z[20.0] - 55.0) > 5.2                                  # clearly below or above the others


def test_a_formation_whose_drones_are_all_away_for_a_battery_waits_for_them(keys):
    a = leader(keys, n=3)
    for i in (1, 2, 3):
        a.mesh.tab[i]["mode"] = ag.RETURN
    q = a.mesh.tab[9]                                                # somebody new is there before they are back
    q["id"], q["t"], q["mode"], q["flags"], q["z"] = 9, cs(T), ag.HOLD, ag.F_AIRBORNE, 140
    a.lead(T + 0.1, 0.1)
    assert (a.sw.vx, a.sw.vy) == (0.0, 0.0) and 9 not in a.sw.members
    a.lead(T + 1.9, 0.1)
    assert 9 in a.sw.members


def test_formation_keeps_the_ordered_height_over_open_ground(keys):
    a = leader(keys, at=(0.0, -40.0), route=[(-100.0, -40.0)])
    p = drive(a, 30)
    assert (p[:, 2] == 14.0).all() and p[-1, 0] < -90


def test_formation_climbs_over_buildings_it_does_not_fit_between(keys):
    a = leader(keys, at=(60.0, 128.0), route=[(235.0, 128.0)])
    p = drive(a, 60)
    assert p[-1, 0] > 233                                            # it arrives instead of waiting for ever
    over = p[(p[:, 0] > 140) & (p[:, 0] < 160)]
    assert (over[:, 2] >= 24.0).all() and p[:, 2].max() < 60          # B1 is 18 m high, B5 22 m
    assert any("does not fit" in e[2] for e in a.events)


def test_formation_does_not_dive_at_every_corner(keys):
    a = leader(keys, at=(60.0, 128.0), route=[(235.0, 128.0), (235.0, 195.0), (370.0, 195.0), (370.0, 20.0), (0.0, -60.0)])
    p = drive(a, 260)
    assert math.hypot(p[-1, 0], p[-1, 1] + 60) < 2 and p[-1, 2] == 14.0
    said = [e[2] for e in a.events]
    assert sum("does not fit" in t for t in said) == sum("clear of the buildings" in t for t in said) <= 2


def test_one_mast_does_not_send_everybody_up(keys):
    a = leader(keys, at=(0.0, 200.0), alt=40.0, route=[(130.0, 200.0)])   # M1 at (60, 200) is 80 m high and 3 m wide
    p = drive(a, 45)
    assert (p[:, 2] == 40.0).all() and p[-1, 0] > 128


def test_formation_goes_around_a_no_fly_zone(keys):
    a = leader(keys, at=(0.0, -40.0), alt=40.0, route=[(200.0, -40.0)])
    a.on_order({"op": "zone", "zid": 1, "rect": [80, -60, 120, -20]}, 5)
    p = drive(a, 90)
    assert math.hypot(p[-1, 0] - 200, p[-1, 1] + 40) < 2
    for k, _ in enumerate(a.sw.members):                             # no place of the formation ever enters the zone
        q = p[:, :2] + a.offsets()[k][:2]
        assert not ((q[:, 0] > 80) & (q[:, 0] < 120) & (q[:, 1] > -60) & (q[:, 1] < -20)).any()


def test_a_late_report_of_what_the_whole_swarm_saw_is_not_logged_twice():
    from collections import deque

    from swarm.gcs import Station
    s = Station.__new__(Station)                                     # only its log, no radio
    s.events, s.ev_id, s.said = deque(), 0, {}
    text = "interference on channel 3, moving the swarm"
    for who, at in ((4, 100.0), (7, 101.2), (15, 100.4), (4, 160.0), (7, 160.3), (15, 99.8)):
        s.log(text, "warn", who, at)                                 # D15 was cut off and reports much later
    assert [e["t"] for e in s.events] == [100.0, 160.0] and all(e["who"] == 0 for e in s.events)


def test_a_software_fault_stays_on_its_drone_and_a_lasting_one_hands_over_to_the_autopilot(capsys):
    from types import SimpleNamespace

    from swarm.worker import Worker
    ticks = {1: 0, 2: 0, 3: 0}

    def tick(i, t):
        ticks[i] += 1
        if i == 1 or i == 2 and t % 3 == 0:                          # D01 fails every time, D02 now and then
            raise ValueError("a programming error")
    w = Worker.__new__(Worker)                                       # no sockets, no autopilots
    w.errors, w.faults = 0, {1: 0, 2: 0, 3: 0}
    w.agents = {i: SimpleNamespace(tick=lambda t, i=i: tick(i, t)) for i in ticks}
    for t in range(90):
        for i in ticks:
            w.step(i, float(t))
    assert ticks == {1: Worker.GIVE_UP, 2: 90, 3: 90}                # no more heartbeat from D01: ArduPilot takes it home
    assert w.errors == Worker.GIVE_UP + 30 and "D01" in capsys.readouterr().out
