"""Mesh tests on virtual time: real MeshNode objects joined by a simple range-limited lossy medium."""
import math, random, struct
from collections import Counter, deque
import numpy as np
from swarm.mesh.node import REC, MeshNode, cs, HELLO, ORDER
from swarm.mesh.security import Identity, SecureChannel, provision, make_cert, HDR, _pub

CFG = {"beacon_hz": 5.0, "neighbour_timeout": 1.2}

class App:
    def __init__(self, i): self.i, self.orders, self.mail, self.block, self.blocks, self.logs = i, [], [], b"", [], []
    def record(self, now):
        r = np.zeros(1, REC); r["batt"] = 90; r["task"] = 255; r["slot"] = 255; return r.tobytes()
    def swarm_block(self, now): return self.block
    def on_swarm_block(self, d): self.blocks.append(d)
    def map_block(self): return b""
    def on_map_block(self, d): pass
    def on_order(self, body, seq): self.orders.append((seq, body))
    def on_unicast(self, origin, kind, data, path): self.mail.append((origin, kind, data, path))
    def on_app(self, src, kind, data): pass
    def log(self, text, level): self.logs.append((level, text))

class Net:
    def __init__(self, folder, pos, rng=100.0, loss=0.05, seed=1, channels=5):
        self.pos = {i: np.array(p, float) for i, p in enumerate(pos)}
        self.n, self.rng, self.loss, self.rand, self.t = len(pos), rng, loss, random.Random(seed), 10.0
        provision(folder, self.n + 1)
        self.folder, self.down, self.cut, self.q, self.air, self.jam = folder, set(), set(), deque(), [], None
        self.nodes = {}
        for i in range(self.n): self.boot(i)
        self.nodes[0].bootstrap()
    def boot(self, i):
        app = App(i)
        self.nodes[i] = MeshNode(Identity.load(self.folder, i), self.n, CFG, 5, lambda f, d, ch, i=i: self.q.append((i, d, ch, f)), app, seed=3)
    def linked(self, a, b):
        return a != b and a not in self.down and b not in self.down and (a, b) not in self.cut and (b, a) not in self.cut and np.linalg.norm(self.pos[a] - self.pos[b]) < self.rng
    def run(self, seconds, hook=None):
        for _ in range(int(seconds / 0.05)):
            self.t += 0.05
            order = list(self.nodes); self.rand.shuffle(order)
            for i in order:
                if i not in self.down:
                    nd = self.nodes[i]
                    nd.on_phy(-60.0 if self.jam is not None and nd.channel() == self.jam else -95.0, self.t)
                    nd.tick(self.t)
            while self.q:
                src, dst, ch, f = self.q.popleft(); self.air.append(f); self.air = self.air[-400:]
                if self.jam is not None and ch == self.jam and self.rand.random() < 0.97: continue
                for j, nd in self.nodes.items():
                    if (dst in (255, j)) and self.linked(src, j) and nd.channel() == ch:
                        ok = 1 - self.loss ** (4 if dst != 255 else 1)
                        if self.rand.random() < ok: nd.on_frame(f, -70.0, self.t)
            if hook: hook()
    def routes_ok(self, members=None):
        """Follow next hops for every pair: must arrive, never loop. Returns (delivered, pairs)."""
        members = members or [i for i in self.nodes if i not in self.down]; good = total = 0
        for a in members:
            for b in members:
                if a == b: continue
                total += 1; cur, seen = a, set()
                while cur != b and cur not in seen and cur >= 0:
                    seen.add(cur); nh = int(self.nodes[cur].router.nh[b])
                    if nh < 0 or not self.linked(cur, nh): break
                    cur = nh
                good += cur == b
        return good, total

def chain(n, gap=80.0): return [(i * gap, 0.0) for i in range(n)]
def cloud(n, w=420.0, seed=2):
    r = random.Random(seed); pts = [(0.0, 0.0)]
    while len(pts) < n:
        p = (r.uniform(0, w), r.uniform(0, w * .6))
        if any(math.dist(p, q) < 75 for q in pts) and min(math.dist(p, q) for q in pts) > 12: pts.append(p)
    return pts

def test_key_spreads_hop_by_hop_and_routes_form(tmp_path):
    net = Net(tmp_path, chain(7)); net.run(16)
    assert all(nd.joined for nd in net.nodes.values())
    good, total = net.routes_ok(); assert good == total
    net.nodes[6].send_to(0, 9, b"hi", net.t); net.run(0.3)
    origin, kind, data, path = net.nodes[0].app.mail[-1]
    assert (origin, kind, data) == (6, 9, b"hi") and path == [6, 5, 4, 3, 2, 1, 0]
    assert net.nodes[0].ages(net.t)[6] < 3.0

def test_no_routing_loops_while_the_topology_changes(tmp_path):
    net = Net(tmp_path, cloud(26)); net.run(14); r = random.Random(4); loops = 0
    def hook():
        nonlocal loops
        for a in net.nodes:
            for b in (0, 13, 25):
                cur, seen = a, []
                while cur != b and cur >= 0:
                    if cur in seen: loops += 1; break
                    seen.append(cur); cur = int(net.nodes[cur].router.nh[b])
    for _ in range(6):
        net.cut = {(r.randrange(26), r.randrange(26)) for _ in range(60)}
        for i in range(1, 26): net.pos[i] += np.array([r.uniform(-12, 12), r.uniform(-12, 12)])
        net.run(1.5, hook)
    assert loops == 0

def test_routes_heal_after_nodes_die(tmp_path):
    net = Net(tmp_path, cloud(30)); net.run(14)
    used = Counter(int(net.nodes[i].router.nh[0]) for i in range(1, 30)); used.pop(0, None)
    net.down = {k for k, _ in used.most_common(2)}
    alive = [i for i in range(30) if i not in net.down]
    reach, todo = {0}, [0]
    while todo:
        a = todo.pop()
        for b in alive:
            if b not in reach and net.linked(a, b): reach.add(b); todo.append(b)
    t0 = net.t; healed = None
    while net.t - t0 < 8:
        net.run(0.2); good, total = net.routes_ok(sorted(reach))
        if good == total: healed = net.t - t0; break
    print("healed in", healed)
    assert healed is not None and healed < 5.0

def test_missed_orders_are_fetched_from_neighbours(tmp_path):
    net = Net(tmp_path, chain(6)); net.run(14); gcs = net.nodes[0]
    gcs.issue({"op": "a"}, net.t); net.run(1.5)
    assert all([b["op"] for _, b in nd.app.orders] == ["a"] for nd in net.nodes.values())
    net.down = {4, 5}; net.run(3)
    for op in "bcd": gcs.issue({"op": op}, net.t); net.run(0.3)
    net.run(1); net.down = {0}; net.run(4)          # ground station gone, the two drones are back
    assert [b["op"] for _, b in net.nodes[5].app.orders] == ["a", "b", "c", "d"]

def test_rebooted_drone_rejoins_without_the_ground_station(tmp_path):
    net = Net(tmp_path, chain(5)); net.run(12); net.nodes[0].issue({"op": "x"}, net.t); net.run(1.5)
    net.down = {0}; net.boot(4); net.run(10)
    assert net.nodes[4].joined and [b["op"] for _, b in net.nodes[4].app.orders] == ["x"]
    good, total = net.routes_ok([1, 2, 3, 4]); assert good == total

def test_attacks_are_rejected(tmp_path):
    net = Net(tmp_path, chain(4)); net.run(7); victim = net.nodes[2]; ch0 = Counter(victim.sec.rejected)
    old = [f for f in net.air if f[0] == 2 and f[1] != 2][:20]; net.run(2.5)       # captured anywhere in the network, sent later
    ch0 = Counter(victim.sec.rejected)
    for f in old: victim.on_frame(f, -60, net.t)                                 # replay
    fake = bytearray(net.air[-1]); fake[-1] ^= 1; fake[3] ^= 0x55; victim.on_frame(bytes(fake), -60, net.t)   # tampered
    victim.on_frame(HDR.pack(ORDER, 0, 1, int(net.t * 1e6)) + b"\0" * 80, -60, net.t)       # forged without the key
    n = len(victim.app.orders)
    raw = struct.pack("<HHI", 1, 1, cs(net.t)) + b"junk"
    victim.on_frame(net.nodes[3].sec.seal(ORDER, net.nodes[3].sec.sign_order(raw)), -60, net.t)   # insider signs an order himself
    from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey
    bad = dict(net.nodes[3].ident.__dict__); ident = object.__new__(Identity); ident.__dict__.update(bad)
    ident.id, ident.cert = 9, make_cert(Ed25519PrivateKey.generate(), 9, 0, _pub(ident.ed), ident.cert[34:66])
    stranger = SecureChannel(ident); stranger.now = net.t; victim.on_frame(HDR.pack(HELLO, 9, 0, 1) + stranger.hello(cs(net.t), 0), -60, net.t)
    d = victim.sec.rejected - ch0
    assert d["replayed"] == len(old) > 5 and d["forged"] >= 2 and d["unsigned_order"] == 1 and d["bad_certificate"] == 1
    assert len(victim.app.orders) == n and 9 not in victim.wraps

def test_revoked_drone_is_locked_out(tmp_path):
    net = Net(tmp_path, chain(5, 45.0)); net.run(7); net.nodes[0].rekey([3], net.t); net.run(9)
    e = net.nodes[0].sec.epoch
    assert e == 2 and all(net.nodes[i].sec.epoch == 2 and 1 not in net.nodes[i].sec.keys for i in (0, 1, 2, 4))
    assert 2 not in net.nodes[3].sec.keys
    good, total = net.routes_ok([0, 1, 2, 4]); assert good == total
    assert net.nodes[1].sec.rejected["revoked"] > 0

def test_key_is_not_leaked_by_a_member_that_missed_the_revocation(tmp_path):
    """Whatever the message loss, the revoked drone never ends up with the new key."""
    for seed in range(6):
        net = Net(tmp_path / str(seed), cloud(9, 150), loss=0.35, seed=seed); net.run(8); net.nodes[0].rekey([4], net.t); net.run(9)
        assert max(net.nodes[4].sec.keys, default=0) < 2, seed
        net.nodes[0].issue({"op": "next"}, net.t, supersedes=True); net.boot(7); net.run(8)      # a drone that never saw the rekey order
        assert 4 in net.nodes[7].sec.revoked and net.nodes[7].sec.epoch == 2, seed
        net.run(2); assert max(net.nodes[4].sec.keys, default=0) < 2, seed

def test_split_group_is_called_back_to_the_current_channel(tmp_path):
    """Two drones out of range miss a channel change. They hear each other, so they are not isolated, only wrong."""
    net = Net(tmp_path, chain(6)); net.run(14); net.cut = {(3, 4)}; net.run(2)
    net.nodes[0].hop_plan = (net.nodes[0].hop + 1, net.t + 0.9); net.run(3)
    assert net.nodes[3].channel() == net.nodes[0].channel() != net.nodes[4].channel()
    net.cut = set(); t0 = net.t
    while net.nodes[5].channel() != net.nodes[0].channel() and net.t - t0 < 60: net.run(0.5)
    print("called back after", net.t - t0); assert net.t - t0 < 60
    net.run(3); good, total = net.routes_ok(); assert good == total

def test_swarm_leaves_a_jammed_channel(tmp_path):
    net = Net(tmp_path, cloud(16, 240)); net.run(12); before = net.nodes[0].channel()
    net.jam = before; t0 = net.t; back = None
    while net.t - t0 < 14:
        net.run(0.25)
        if len({nd.channel() for nd in net.nodes.values()}) == 1 and net.nodes[0].channel() != before:
            good, total = net.routes_ok()
            if good == total: back = net.t - t0; break
    print("recovered in", back)
    assert back is not None and back < 10
