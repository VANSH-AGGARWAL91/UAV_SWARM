"""Algorithm tests: each one checks a property the swarm relies on, not an implementation detail."""
import itertools, math, os, random
import numpy as np
import pytest
from swarm.autonomy import formation, orca
from swarm.autonomy.cbba import Cbba, SURVEY, INSPECT, RELAY
from swarm.autonomy.planner import AirspaceMap, popup_task, popup_key, survey_tasks
from swarm.sim import sensors, world
from swarm.sim.scene import Scene
from swarm.config import Config

CFG = Config()

# ---- formations ---------------------------------------------------------------------------------
@pytest.mark.parametrize("shape", formation.SHAPES)
@pytest.mark.parametrize("n", [1, 2, 7, 23, 50])
def test_slots_keep_spacing(shape, n):
    p = formation.slots(shape, n, 6.0)
    assert p.shape == (n, 3) and np.allclose(p.mean(axis=0), 0, atol=1e-9)
    if n > 1:
        d = np.linalg.norm(p[:, None] - p[None], axis=2) + np.eye(n) * 1e9
        assert d.min() > 5.99, (shape, n, d.min())

def test_hungarian_is_optimal():
    rng = np.random.default_rng(1)
    for _ in range(40):
        c = rng.random((6, 6))
        best = min(sum(c[i, p[i]] for i in range(6)) for p in itertools.permutations(range(6)))
        a = formation.hungarian(c)
        assert sorted(a) == list(range(6)) and abs(c[np.arange(6), a].sum() - best) < 1e-9

def test_hungarian_rectangular_and_large():
    rng = np.random.default_rng(2)
    a = formation.hungarian(rng.random((40, 50)))
    assert len(set(a.tolist())) == 40

def test_assignment_paths_do_not_cross_closely():
    """CAPT property: synchronised straight lines under the optimal assignment keep apart."""
    rng = np.random.default_rng(3)
    start = formation.slots("grid", 50, 6.0)
    goal = formation.slots("circle", 50, 8.0) + np.array([40, 30, 0])
    start = start[rng.permutation(50)]
    g = goal[formation.assign(start, goal)]
    worst = min((np.linalg.norm((p := start + (g - start) * t)[:, None] - p[None], axis=2) + np.eye(50) * 1e9).min() for t in np.linspace(0, 1, 60))
    assert worst > 3.2, worst

# ---- collision avoidance ------------------------------------------------------------------------
def fly(starts, goals, seconds=60, lag=0.45, cruise=6.0, radius=1.6, hits=None):
    """Point drones with first-order velocity lag and limited acceleration: roughly what the autopilot delivers."""
    n, dt = len(starts), 0.1
    p, v = np.array(starts, float), np.zeros((n, 2))
    closest, wall = 1e9, 1e9
    rng = random.Random(0)
    for k in range(int(seconds / dt)):
        cmd = np.zeros((n, 2))
        for i in range(n):
            d = goals[i] - p[i]; r = np.linalg.norm(d)
            pref = d / max(r, 1e-6) * min(cruise, 0.9 * r)
            pref = pref + np.array([rng.uniform(-.1, .1), rng.uniform(-.1, .1)])
            order = np.argsort(np.linalg.norm(p - p[i], axis=1))[1:11]
            soft = [orca.drone_line(p[i][0], p[i][1], v[i][0], v[i][1], p[j][0], p[j][1], v[j][0], v[j][1], 2 * radius, 3.5) for j in order]
            hard = []
            if hits is not None:
                c, rad = hits
                w = c - p[i]; dist = np.linalg.norm(w)
                hard = [orca.obstacle_line(w[0] / dist, w[1] / dist, dist - rad, 4.0, 1.6, 3.5)]
                wall = min(wall, dist - rad)
            cmd[i] = orca.solve(hard, soft, (pref[0], pref[1]), 9.0)
        a = np.clip((cmd - v) / lag, -4.5, 4.5)
        v += a * dt; p += v * dt
        d = np.linalg.norm(p[:, None] - p[None], axis=2) + np.eye(n) * 1e9
        closest = min(closest, d.min())
    return closest, np.linalg.norm(p - goals, axis=1).max(), wall

def test_head_on_pair():
    close, err, _ = fly(np.array([[0, 0], [60, 0.1]]), np.array([[60, 0], [0, 0.1]]), 25)
    assert close > 2.4 and err < 1.5, (close, err)

def test_crossing_through_the_centre():
    a = np.linspace(0, 2 * math.pi, 16, endpoint=False)
    ring = np.stack([np.cos(a), np.sin(a)], axis=1) * 40
    close, err, _ = fly(ring, -ring, 45)
    assert close > 1.9 and err < 2.0, (close, err)

def test_obstacle_standoff():
    close, err, wall = fly(np.array([[0.0, 0.3]]), np.array([[60.0, 0.0]]), 30, hits=(np.array([30.0, 0.0]), 4.0))
    assert wall > 2.5 and err < 1.5, (wall, err)

def test_boxed_in_stops():
    hard = [orca.obstacle_line(math.cos(a), math.sin(a), 3.0, 4.0, 1.6, 3.5) for a in np.linspace(0, 2 * math.pi, 8, endpoint=False)]
    vx, vy = orca.solve(hard, [], (6.0, 0.0), 9.0)
    assert math.hypot(vx, vy) < 1.0

# ---- planning -----------------------------------------------------------------------------------
def test_survey_covers_the_area():
    tasks = survey_tasks({"area": [100, 50, 430, 280], "alt": 35}, (-35, 0), 6.0, 150.0, 2)
    cells = [t for t in tasks if t.kind == SURVEY]
    assert 40 <= len(cells) <= 141 and len({t.key for t in tasks}) == len(tasks)
    pts = np.array([q for t in cells for a, b in zip(t.path, t.path[1:]) for q in np.linspace(a, b, 8)])
    gx, gy = np.meshgrid(np.arange(102, 430, 6), np.arange(52, 280, 6))
    d = np.sqrt(((np.stack([gx.ravel(), gy.ravel()], 1)[:, None] - pts[None]) ** 2).sum(2)).min(1)
    assert d.max() < 11.0, d.max()

def test_plan_goes_around_everything():
    m = AirspaceMap(CFG.site["bounds"], [o for o in CFG.scene["obstacles"] if o["known"]], 5.5)
    truth = Scene([o for o in CFG.scene["obstacles"] if o["known"]])
    rng = random.Random(4)
    detours = 0
    for _ in range(60):
        a = m.nearest_free(rng.uniform(80, 440), rng.uniform(40, 280), 30); b = m.nearest_free(rng.uniform(80, 440), rng.uniform(40, 280), 30)
        path = [a] + m.plan(*a, *b, 30)
        detours += len(path) > 2
        for p, q in zip(path, path[1:]):
            for t in np.linspace(0, 1, 60):
                assert truth.inside(p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t, 30, 1.5) is None
    assert detours > 10

def test_zone_and_detected_cells_block():
    m = AirspaceMap(CFG.site["bounds"], [], 5.5)
    assert m.line_free(0, 0, 200, 0, 30)
    m.set_zone(1, (90, -40, 120, 40)); assert not m.line_free(0, 0, 200, 0, 30)
    path = m.plan(0, 0, 200, 0, 30); assert len(path) >= 2 and max(abs(y) for _, y in path) > 40
    m.set_zone(1, None); assert m.line_free(0, 0, 200, 0, 30)
    assert m.add_detected(m.cell_of(100, 0), 30.0) and not m.line_free(0, 0, 200, 0, 30)
    assert m.line_free(0, 0, 200, 0, 60)


def test_right_of_way():
    first = orca.right_of_way
    assert first(-10, 0, 5, 0, 6, 0) == 1 and first(10, 0, 6, 0, 5, 0) == -1        # the one in front goes first
    assert first(-10, 0, 0.5, 0, 5, 0) == 0 == first(10, 0, 5, 0, 0.5, 0)            # one that stands may just be setting off
    assert first(0, 8, 5, 0, 5, 0) == 0                                             # side by side
    assert first(10, 10, 5, 0, 0, -5) == 0 and first(20, 0, 5, 0, -5, 0) == 0       # crossing, head-on
    r = np.random.default_rng(1)
    for _ in range(2000):                                                           # both always come to the same answer
        dx, dy, vx, vy, ox, oy = r.uniform(-8, 8, 6)
        assert first(dx, dy, vx, vy, ox, oy) == -first(-dx, -dy, ox, oy, vx, vy)


def test_obstacle_maps_agree_whatever_order_updates_arrive_in():
    a, b, c = (AirspaceMap(CFG.site["bounds"], [], 5.5) for _ in range(3))
    cell = a.cell_of(100, 0)
    a.add_detected(cell, 30.0); first = (cell, a.cells[cell], a.version[cell])
    b.merge(*first); assert not b.line_free(0, 0, 200, 0, 30)
    assert b.clear(cell) and b.line_free(0, 0, 200, 0, 30)          # b flew past and saw nothing there
    cleared = (cell, b.cells[cell], b.version[cell])
    c.merge(*cleared); assert not c.merge(*first)                   # late news does not bring it back
    a.merge(*cleared); assert not a.merge(*first)
    assert all(m.line_free(0, 0, 200, 0, 30) for m in (a, b, c))
    assert c.add_detected(cell, 30.0) and a.merge(cell, c.cells[cell], c.version[cell]) and not a.line_free(0, 0, 200, 0, 30)

# ---- lidar and radio geometry -------------------------------------------------------------------
def test_raycast_box_and_cylinder():
    s = Scene([{"id": "b", "kind": "box", "x": 20, "y": 0, "w": 10, "d": 10, "rot": 0, "h": 30}, {"id": "c", "kind": "cyl", "x": 0, "y": 15, "r": 2, "h": 30}])
    a = np.array([0.0, math.pi / 2, math.pi])
    r = s.raycast(0, 0, 10, np.cos(a), np.sin(a), 40)
    assert np.allclose(r[:2], [15, 13], atol=1e-6) and np.isinf(r[2])
    assert np.isinf(s.raycast(0, 0, 35, np.cos(a), np.sin(a), 40)).all()

def test_the_referee_compares_positions_of_the_same_moment():
    w = world.World.__new__(world.World)
    w.n, w.cfg, w.scene, w.prev, w.falling, w.near_pairs, w.events = 3, CFG, Scene([], []), None, {}, {}, []
    w.stats = {"min_sep": None, "min_sep_ever": None, "near": 0, "collisions": 0}
    w.truth = sensors.Truth(f"swarm_test_{os.getpid()}", create=True)
    try:
        for t in (10.0, 10.1, 10.2):                                 # one behind the other at 8 m/s, 2.4 m apart
            for i, ahead, late in ((1, 0.0, 0.0), (2, 2.4, 0.08)):   # the row of the one in front was written 80 ms ago
                w.truth.a[i, :9] = 8.0 * (t - late) + ahead, 0.0, 30.0, 8.0, 0.0, 0.0, 0.0, t - late, 1.0
            w.referee(t)
        assert w.stats["min_sep_ever"] == pytest.approx(2.4) and w.stats["near"] == 0
    finally:
        w.truth.close()

def test_line_of_sight():
    s = Scene([{"id": "b", "kind": "box", "x": 50, "y": 0, "w": 20, "d": 20, "rot": 30, "h": 30}])
    P = np.array([[0, 0, 10.0], [0, 0, 10.0], [0, 40, 10.0]]); Q = np.array([[100, 0, 10.0], [100, 0, 90.0], [100, 40, 10.0]])
    assert s.blocked(P, Q).tolist() == [1, 0, 0]

# ---- task allocation ----------------------------------------------------------------------------
def make_team(n, tasks, seed=0):
    rng = random.Random(seed)
    team = {i: Cbba(i) for i in range(1, n + 1)}
    pos = {i: (rng.uniform(0, 100), rng.uniform(0, 60)) for i in team}
    for a in team.values(): a.load(7, tasks())
    return team, pos

def rounds(team, pos, links, k, t0=100):
    mk = lambda key, kind, x, y: popup_task(key, kind, x, y, 35.0)
    for r in range(k):
        for i, a in team.items(): a.build(*pos[i])
        msgs = {i: a.pack(t0 + r * 50, 64) for i, a in team.items()}
        for i, a in team.items():
            for j in links(i, r):
                if j in team and j != i: a.merge(j, msgs[j], mk)
    return t0 + k * 50

def check_conflict_free(team, live=None):
    owners = {}
    for i, a in team.items():
        for j in a.path:
            key = a.tasks[j].key
            assert key not in owners, f"task {key} held by {owners[key]} and {i}"
            owners[key] = i
    return owners

def survey(): return survey_tasks({"area": [100, 50, 430, 280], "alt": 35}, (-35, 0), 6.0, 150.0, 2)

def seed_all(team, pos, noise=0.0, seed=0):
    rng = random.Random(seed)
    for a in team.values():
        a.seed([(i, x + rng.gauss(0, noise), y + rng.gauss(0, noise)) for i, (x, y) in pos.items()])

near = lambda span, loss=0.0, rng=random.Random(5): lambda i, r: [j for j in range(i - span, i + span + 1) if rng.random() >= loss]

def test_plain_cbba_converges_on_a_sparse_network():
    team, pos = make_team(20, survey, 3)
    rounds(team, pos, near(3), 45)
    check_conflict_free(team)
    assert len({tuple(a.z.tolist()) for a in team.values()}) == 1

def test_shared_snapshot_gives_a_conflict_free_start():
    """All drones seed from the snapshot in the signed order: no conflicts from the first round on."""
    team, pos = make_team(50, survey, 1)
    seed_all(team, pos)
    for _ in range(2):
        owners = check_conflict_free(team)
        rounds(team, pos, near(12, 0.3), 2)
    relays = [k for k in owners if 1000 <= k < 2000]
    assert len(relays) == sum(t.kind == RELAY for t in team[1].tasks)
    assert len(owners) == len(team[1].tasks)

def test_disagreeing_drones_still_settle():
    """Positions known only to 3 m and 30 % message loss: CBBA has to resolve the differences."""
    team, pos = make_team(50, survey, 1)
    seed_all(team, pos, noise=3.0)
    rounds(team, pos, near(12, 0.3), 30)
    assert len(check_conflict_free(team)) == len(team[1].tasks)

def test_lost_drone_and_popup_task_are_picked_up():
    team, pos = make_team(20, survey, 3)
    seed_all(team, pos)
    t = rounds(team, pos, near(3), 20)
    for a in team.values(): a.lock()
    dead = next(i for i, a in team.items() if a.path and a.tasks[a.path[0]].kind == RELAY)
    post = team[dead].tasks[team[dead].path[0]].key
    del team[dead]
    for a in team.values(): a.lost(dead, t)
    x, y = 200.0, 100.0
    team[1].add(popup_task(popup_key(x, y, INSPECT), INSPECT, x, y, 35.0))
    rounds(team, pos, near(4), 30, t + 50)
    owners = check_conflict_free(team)
    assert post in owners, "the relay post must be taken over"
    assert popup_key(x, y, INSPECT) in owners
    assert all(dead not in a.holders() for a in team.values())

def test_whole_mission_with_losses_finishes_every_task_once():
    """Drones fly their paths, four fail on the way, messages get lost: every cell must still be completed."""
    rng = random.Random(8)
    team, pos = make_team(30, survey, 8)
    seed_all(team, pos, noise=2.0)
    busy, t, done_by, dt = {}, 100, {}, 50
    link = near(8, 0.3, random.Random(9))
    for r in range(1200):
        if r in (30, 60, 90, 120):
            dead = rng.choice([i for i in team if i > 1]); del team[dead]; busy.pop(dead, None)
            for a in team.values(): a.lost(dead, t)
        for i, a in team.items():
            a.build(*pos[i])
            c = a.current()
            if c is None: continue
            d = math.dist(pos[i], (c.x, c.y)); step = 3.5
            if d > step:
                pos[i] = (pos[i][0] + (c.x - pos[i][0]) / d * step, pos[i][1] + (c.y - pos[i][1]) / d * step)
            elif a.locked is None:
                a.lock(); busy[i] = r + int(c.dur * 2) if c.kind != RELAY else 10 ** 9
            elif r >= busy[i]:
                done_by.setdefault(c.key, []).append(i); a.finish()
        msgs = {i: a.pack(t, 64) for i, a in team.items()}
        for i, a in team.items():
            for j in link(i, r):
                if j in team and j != i: a.merge(j, msgs[j], None)
        t += dt
        cells = [k for k, q in enumerate(team[1].tasks) if q.kind == SURVEY]
        if all(a.done[cells].all() for a in team.values()): break
    assert all(a.done[cells].all() for a in team.values()), "cells left over"
    twice = [k for k, v in done_by.items() if len(v) > 1]
    print("mission finished after", r / 2, "s; cells flown twice:", len(twice))
    assert len(twice) <= 2 and r / 2 < 260


def test_open_ground_is_free_at_every_height():
    m = AirspaceMap((-100, -100, 100, 100), [{"id": "B", "kind": "box", "x": 0, "y": 0, "w": 20, "d": 20, "h": 30, "known": True}], 3.0)
    for z in (0.0, 1.0, 3.0, 5.0, 12.0, 40.0):
        assert not m.is_blocked(50, 50, z)
        assert m.nearest_free(50, 50, z) == (50, 50)
    assert m.is_blocked(0, 0, 1.0) and m.is_blocked(0, 0, 30.0) and not m.is_blocked(0, 0, 40.0)
    x, y = m.nearest_free(0, 0, 1.0)
    assert 10 < max(abs(x), abs(y)) < 25
