"""Fifty drones in the same sky: nobody may come too close to anybody when all of them move at once."""
import math

import numpy as np
import pytest

import sky
from swarm import agent as ag
from swarm.mesh.security import provision


@pytest.fixture(scope="module")
def keys(tmp_path_factory):
    d = tmp_path_factory.mktemp("keys")
    provision(d, 51)
    return d


@pytest.mark.parametrize("shape, alt, spacing, seed", [("star", 45, 8, 6), ("circle", 40, 7, 2)])
def test_the_whole_swarm_comes_home_out_of_a_formation(keys, shape, alt, spacing, seed):
    s = sky.Sky(keys, sky.formation(shape, 50, spacing, alt), seed)
    s.fly(1)
    s.order("return")
    s.fly(150, until=lambda: not any(a.fc.armed for a in s.d))
    assert s.home() == 50 and not s.near


def test_rows_go_home_one_after_the_other_and_whoever_waits_keeps_the_place(keys):
    s = sky.Sky(keys, sky.formation("grid", 50, 7, 40, (100, -100)))
    s.fly(0.5)
    s.order("return")
    s.fly(2)
    assert {a.me for a in s.d if a.mode == ag.RETURN} == set(range(1, 11))
    assert all(a.mode == ag.HOLD for a in s.d[10:])


def test_nobody_waits_for_drones_that_are_not_there(keys):
    s = sky.Sky(keys, sky.formation("grid", 50, 7, 40, (100, -100)))
    for a in s.d[:40]:
        a.fc.armed = False
    s.fly(4)                                         # until everybody has noticed
    s.order("return")
    s.fly(1)
    assert all(a.mode == ag.RETURN for a in s.d[40:])


def test_a_drone_with_a_low_battery_does_not_wait(keys):
    s = sky.Sky(keys, sky.formation("grid", 50, 7, 40, (100, -100)))
    s.fly(0.5)
    s.d[44].fc.batt = 15
    s.order("return")
    s.fly(1)
    assert s.d[44].mode == ag.RETURN and s.d[45].mode == ag.HOLD


@pytest.mark.parametrize("shape, alt, spacing, jammed", [("sphere", 45, 7, True), ("grid", 40, 7, False)])
def test_everybody_loses_the_radio_at_the_same_time(keys, shape, alt, spacing, jammed):
    s = sky.Sky(keys, sky.formation(shape, 50, spacing, alt))
    s.fly(0.5)
    s.silence(jammed)
    s.fly(220, until=lambda: not any(a.fc.armed for a in s.d))
    assert s.home() == 50 and not s.near


def test_without_radio_whoever_was_above_somebody_stays_above(keys):
    s = sky.Sky(keys, [(100.0, 100.0, 60.0), (101.0, 100.0, 30.0), (100.0, 101.0, 45.0), (130.0, 100.0, 45.0)])
    s.fly(0.5)
    s.silence()
    s.fly(30)
    top, bottom, middle, other = (a.fc.z for a in s.d)
    assert bottom + 4 < middle and middle + 4 < top and not s.near


def meeting(keys, k, speeds=(5, 8), radio=True):
    """Two drones 5 s before they meet, almost head-on: up to 8 degrees off, up to 3 m beside each other, one up to 1 s early."""
    r = np.random.default_rng(k)
    a, off, late = r.uniform(0, 2 * math.pi), r.uniform(-3, 3), r.uniform(-1, 1)
    b, (va, vb) = a + math.pi + math.radians(r.uniform(-8, 8)), r.uniform(*speeds, 2)
    ca, sa, cb, sb = math.cos(a), math.sin(a), math.cos(b), math.sin(b)
    s = sky.Sky(keys, [(-150 - 5 * va * ca, 250 - 5 * va * sa, 45),
                       (-150 - off * sa - (5 * vb + late) * cb, 250 + off * ca - (5 * vb + late) * sb, 45)], k)
    for d, v, c, n in zip(s.d, (va, vb), (ca, cb), (sa, sb)):
        d.f = {**d.f, "cruise": v}
        d.fc.vx, d.fc.vy = v * c, v * n
        d.fc.true, d.fc.queue = (d.fc.x, d.fc.y, d.fc.z, v * c, v * n, 0.0), [(v * c, v * n, 0.0)] * len(d.fc.queue)
        d.on_order({"op": "drone", "ids": [d.me], "cmd": "goto", "x": d.fc.x + 120 * c, "y": d.fc.y + 120 * n, "alt": 45.0}, 1)
        if not radio:
            d.mesh.tab["t"][1:] = 0
    s.publish(range(2))
    s.receive(0.0 if radio else 1.0)
    if not radio:
        s.publish = lambda who: None                 # they have never heard of each other and never will
    return s


@pytest.mark.parametrize("k", [85, 2006, 2071, 4171, 5603])          # all five were collisions when both made half of the room
def test_two_drones_head_on_do_not_dodge_to_the_same_side(keys, k):
    s = meeting(keys, k)
    s.fly(8)
    assert s.closest > 3.0


def test_head_on_the_lower_number_makes_room_if_the_other_one_does_not(keys):
    for k in range(10):
        s = meeting(keys, k)
        s.d[1].avoid = lambda vx, vy, vz, z_goal, now: (vx, vy, vz)
        s.fly(8)
        assert s.closest > 2.0


def crossing(keys, k):
    """Two drones that hover 12 to 30 m away from the point where their ways cross, and set off at the same moment."""
    r = np.random.default_rng(k)
    a, turn = r.uniform(0, 2 * math.pi), math.radians(r.uniform(50, 130)) * r.choice([-1, 1])
    da, late = r.uniform(12, 30), r.uniform(-2, 2)
    ways = [(math.cos(a), math.sin(a), da), (math.cos(a + turn), math.sin(a + turn), da + late)]
    s = sky.Sky(keys, [(-150 - far * c, 250 - far * n, 45) for c, n, far in ways], k)
    s.fly(1)
    for d, (c, n, _) in zip(s.d, ways):
        d.t_prev = s.t
        d.on_order({"op": "drone", "ids": [d.me], "cmd": "goto", "x": d.fc.x + 100 * c, "y": d.fc.y + 100 * n, "alt": 45.0}, 1)
    return s


# without the announced speed 205, 203 and 79 were collisions, with every change of mind announced 236 and 286 were still close
@pytest.mark.parametrize("k", [205, 203, 79, 236, 286])
def test_two_drones_that_set_off_together_agree_who_passes_in_front(keys, k):
    s = crossing(keys, k)
    s.fly(9)
    assert s.closest > 3.0


def followed(keys, k):
    """Drone 1 flies home. 5, 9, 13 and 17 come up behind it at the same height, some to the side, to pads further on."""
    r = np.random.default_rng(k)
    a, places = math.radians(r.uniform(-35, 35)), [(0.0, 0.0)]
    c, n = math.cos(a), math.sin(a)
    while len(places) < 5:
        p = (-r.uniform(4, 18), r.uniform(-9, 9))
        if min(math.dist(p, q) for q in places) > 6:
            places.append(p)
    px, py = sky.Config(n=17).pad(1)
    where = [(500.0 + 20 * i, 500.0, 0.0) for i in range(17)]       # the others are only there because of their numbers
    where[::4] = [(px + (f - 40) * c - side * n, py + (f - 40) * n + side * c, 30.0) for f, side in places]
    s = sky.Sky(keys, where, k)
    for d in s.d:
        d.fc.armed = d in s.d[::4]
    s.fly(1)
    for d in s.d[::4]:
        d.t_prev = s.t
        d.on_order({"op": "drone", "ids": [d.me], "cmd": "return"}, 1)
    past = []
    s.fly(40, until=lambda: past.append((s.d[0].fc.true[0] - px) * c + (s.d[0].fc.true[1] - py) * n if s.d[0].fc.armed else 0.0))
    return s, max(past)


# when both made half of the room, the ones behind pushed it 43, 42 and 36 m past its pad, or came as close as 2.0 and 2.3 m
@pytest.mark.parametrize("k", [67, 6, 84, 24, 70])
def test_a_drone_can_stop_over_its_pad_while_others_come_up_behind(keys, k):
    s, past = followed(keys, k)
    assert past < 6.0 and s.closest > 3.3


def test_two_drones_without_radio_only_see_each_other_by_lidar(keys):
    for k in range(10):
        s = meeting(keys, k, speeds=(4, 5), radio=False)
        s.fly(9)
        assert s.closest > 2.5


# ---- everybody changes direction at the same moment ------------------------------------------------
FORMATION = dict(heading=None, speed=5.0, loop=False)


@pytest.mark.parametrize("k, spacing, alt, shape, then, height, route", [
    (129, 10, 40, "grid", 7, 55, []), (80, 10, 40, "wedge", 8, 55, []), (73, 10, 45, "grid", 7, 45, [[150, 150]])])
def test_out_of_a_wide_circle_into_a_dense_formation(keys, k, spacing, alt, shape, then, height, route):
    s = sky.Team(keys, sky.formation("circle", 20, spacing, alt), k)
    s.order("formation", shape="circle", spacing=spacing, alt=alt, route=route, **FORMATION)
    s.fly(14 if route else 5)
    s.order("formation", shape=shape, spacing=then, alt=height, route=[], **FORMATION)
    s.fly(25, until=s.in_place)
    assert s.in_place() and s.closest > 3.0


@pytest.mark.parametrize("shape, k", [("wedge", 31), ("circle", 5)])
def test_everybody_sets_off_for_a_survey_at_the_same_time(keys, shape, k):
    s = sky.Team(keys, sky.formation(shape, 20, 7, 45), k)
    s.fly(1)
    s.order("survey", mid=k, area=[52, -80, 223, 88], alt=30.0, after="hold", team=[[a.me, round(a.fc.x), round(a.fc.y)] for a in s.d])
    s.fly(20)
    assert sum(a.mode in (ag.TRANSIT, ag.TASK) for a in s.d) > 15 and s.closest > 2.5
