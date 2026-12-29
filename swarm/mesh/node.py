"""A mesh node: what runs on every drone's radio computer and on the ground station.

Layers, bottom up:
  links     five beacons a second; reception ratio in both directions gives link quality
  routing   Babel-style distance vector (routing.py) for multi-hop unicast
  gossip    every node keeps one state record per member and passes on the newest it has seen, so the swarm picture
            survives any single failure and any partition that later heals
  orders    signed, numbered orders are replicated the same way: a node that missed some gets them from any neighbour
  keys      join requests, peer-assisted key hand-out, rekeying after a revocation (security.py)
  channel   if the noise floor says the channel is jammed, the swarm hops to the next one of a secret sequence;
            members keep calling on the other channels now and then, so nobody stays behind

The node knows nothing about flying. The host passes `send(frame, mac_dst, channel)` and an `app` with these callbacks:
  record(now) -> bytes           own state record                on_order(body, seq)
  swarm_block(now) -> bytes      leader's shared state or b""    on_swarm_block(data)
  map_block() -> bytes           newly learned obstacles         on_map_block(data)
  on_unicast(origin, kind, data, path)    on_app(src, kind, data)    log(text, level)
"""
from __future__ import annotations

import json
import os
import random
import struct
import zlib

import numpy as np

from .routing import INF, BabelRouter
from .security import HDR, Identity, SecureChannel, key_check

HELLO, KEYWRAP, BEACON, UNICAST, ORDER, APP, CALL = range(7)
BROADCAST = 255
SLOTS = 64

REC = np.dtype([("id", "u1"), ("t", "<u4"), ("x", "<i2"), ("y", "<i2"), ("z", "<i2"), ("vx", "<i2"), ("vy", "<i2"),
                ("vz", "<i2"), ("hdg", "u1"), ("batt", "u1"), ("mode", "u1"), ("flags", "u1"), ("task", "u1"),
                ("slot", "u1"), ("head", "<u2"), ("chan", "u1"), ("links", "u1", (16,))])
P_OUT = np.array([0.0, 0.35, 0.7, 0.95])          # what a neighbour's 2-bit report means
_ALPHA = 0.15


def cs(t: float) -> int:
    return int(t * 100)


class MeshNode:
    MAX_RECS = 26

    def __init__(self, ident: Identity, nodes: int, cfg: dict, channels: int, send, app, seed: int = 0):
        self.ident, self.me, self.n, self.send, self.app = ident, ident.id, nodes, send, app
        self.sec = SecureChannel(ident)
        self.router = BabelRouter(self.me, nodes)
        self.rng = random.Random(seed * 1000 + self.me)
        self.period = 1.0 / cfg["beacon_hz"]
        self.timeout = cfg["neighbour_timeout"]
        self.channels = channels
        self.tab = np.zeros(SLOTS, REC)
        self.tab["id"] = np.arange(SLOTS)
        self.sent_t = np.zeros(SLOTS, np.int64)
        self.p_in = np.zeros(SLOTS)
        self.q_out = np.zeros(SLOTS, np.int64)
        self.last_rx = np.full(SLOTS, -1e9)
        self.rssi = np.full(SLOTS, -120.0)
        self.ctr = np.zeros(SLOTS, np.int64)
        self.up = np.zeros(SLOTS, bool)
        self.count = 0
        self.next_beacon = 0.0
        self.last_heard = -1e9                    # any authentic frame
        # orders
        self.log: dict[int, bytes] = {}
        self.head, self.base = 0, 1
        self.pending: dict[int, list] = {}        # seq -> [when to send, copies heard]
        self.heard: dict[int, float] = {}
        # keys
        self.next_hello = self.rng.uniform(0.0, 0.5)
        self.want_epoch = 1
        self.commit: dict[int, str] = {}
        self.switch: tuple[int, float] | None = None
        self.wraps: dict[int, tuple[float, bytes]] = {}
        self.served: dict[int, float] = {}
        self.hello_budget, self.hello_t = 40.0, 0.0
        # channel agility
        self.hop = 0
        self.hop_plan: tuple[int, float] | None = None
        self.noise = -95.0
        self.jam_since: float | None = None
        self.hop_hold = 0.0
        self.scan: int | None = None              # channel being searched while not yet a member
        self.next_scan = 0.0
        self.next_call = self.rng.uniform(1.0, 4.0)
        # unicast
        self.mid = self.rng.randrange(65536)
        self.seen: dict[tuple[int, int], float] = {}
        self.stats = {"tx": 0, "rx": 0, "forwarded": 0, "no_route": 0, "hops": 0}

    # ---- helpers -----------------------------------------------------------------------------
    @property
    def joined(self) -> bool:
        return self.sec.epoch > 0

    def channel(self) -> int:
        return self.sec.channel(self.hop, self.channels) if self.scan is None else self.scan

    def _tx(self, frame: bytes, dst: int = BROADCAST, channel: int | None = None) -> None:
        self.stats["tx"] += 1
        self.send(frame, dst, self.channel() if channel is None else channel)

    def _plain(self, ftype: int, body: bytes) -> bytes:
        return HDR.pack(ftype, self.me, 0, self.sec.counter()) + body

    def ages(self, now: float) -> np.ndarray:
        """Seconds since each member's state was current (inf if never heard of)."""
        t = self.tab["t"].astype(np.int64)
        return np.where(t > 0, (cs(now) - t) / 100.0, np.inf)

    def link_quality(self, now: float) -> np.ndarray:
        silent = np.clip(np.floor((now - self.last_rx) / self.period) - 1, 0, 60)
        return np.where(self.up, self.p_in * (1 - _ALPHA) ** silent, 0.0)

    def isolated_for(self, now: float) -> float:
        return now - self.last_heard

    def disturbed(self, now: float) -> bool:
        """Jammed, about to change channel or just did: missing news says nothing about the others."""
        return self.jam_since is not None or self.hop_plan is not None or now < self.hop_hold - 6.0

    # ---- periodic work -----------------------------------------------------------------------
    def tick(self, now: float) -> None:
        self.sec.now = now
        self._keys(now)
        self._channel(now)
        if not self.joined:
            return
        for j in np.nonzero(self.up & (now - self.last_rx > self.timeout))[0]:
            self.up[j] = False
            self.p_in[j] = 0.0
            if j < self.n:
                self.router.drop(int(j))
                self.router.recompute()
        if now >= self.next_beacon:
            self.next_beacon = now + self.period * self.rng.uniform(0.9, 1.05)
            self._beacon(now)
        for seq, item in list(self.pending.items()):
            if now >= item[0]:
                del self.pending[seq]
                if item[1] < 3 and seq in self.log:
                    self._tx(self.sec.seal(ORDER, self.log[seq]))
        if len(self.seen) > 400:
            self.seen = {k: t for k, t in self.seen.items() if now - t < 10.0}

    def _beacon(self, now: float) -> None:
        self.count = (self.count + 1) & 0xFF
        q = self.link_quality(now)
        bits = np.digitize(q, (0.2, 0.55, 0.85)).astype(np.uint8).reshape(16, 4)
        links = bits[:, 0] | bits[:, 1] << 2 | bits[:, 2] << 4 | bits[:, 3] << 6
        own = np.frombuffer(self.app.record(now), REC, 1).copy()
        own["id"], own["t"], own["head"], own["chan"], own["links"] = self.me, max(cs(now), 1), self.head, self.hop & 0xFF, links
        self.tab[self.me] = own[0]
        self.sent_t[self.me] = int(own["t"][0])
        flags, parts = 0, []
        block = self.app.swarm_block(now)
        if block:
            flags |= 1
            parts.append(bytes([len(block)]) + block)
        if self.hop_plan:
            flags |= 8
            parts.append(struct.pack("<BI", self.hop_plan[0] & 0xFF, cs(self.hop_plan[1])))
        block = self.app.map_block()
        if block:
            flags |= 16
            parts.append(bytes([len(block)]) + block)
        if self.count % 2 == 0:
            self._costs(q)
            self.router.recompute()
            seqs, mets = self.router.advertise(now)
            flags |= 2
            parts.append(seqs.astype("<u2").tobytes() + mets.astype("<u2").tobytes())
            recs = self._news(now)
            if len(recs):
                flags |= 4
                parts.append(bytes([len(recs)]) + recs.tobytes())
        self._tx(self.sec.seal(BEACON, bytes([self.count, flags]) + own.tobytes() + b"".join(parts)))

    def _costs(self, q: np.ndarray) -> None:
        p = q[:self.n] * P_OUT[self.q_out[:self.n]]
        with np.errstate(divide="ignore"):
            c = np.where(p > 0.04, 256.0 / np.maximum(p, 0.04), INF)
        c[self.me] = INF
        self.router.cost = np.minimum(c, INF).astype(np.int32)

    def _news(self, now: float) -> np.ndarray:
        """Records that changed since this node last passed them on, oldest hand-over first."""
        t = self.tab["t"].astype(np.int64)
        fresh = (t > self.sent_t) & (cs(now) - t < 1000)
        ids = np.nonzero(fresh)[0]
        if len(ids) > self.MAX_RECS:
            ids = ids[np.argsort(self.sent_t[ids])[:self.MAX_RECS]]
        self.sent_t[ids] = t[ids]
        return self.tab[ids]

    # ---- receive -----------------------------------------------------------------------------
    def on_frame(self, frame: bytes, rssi: float, now: float) -> None:
        self.stats["rx"] += 1
        self.sec.now = now
        if len(frame) < HDR.size:
            self.sec.rejected["malformed"] += 1
            return
        ftype, src, epoch, _ = HDR.unpack_from(frame)
        if ftype == HELLO:
            if self.joined and src not in self.wraps and now - self.served.get(src, -9) > 0.35:
                self._on_hello(frame[HDR.size:], now)
            return
        if ftype == KEYWRAP:
            self._on_wrap(frame[HDR.size:], now)
            return
        if epoch > self.sec.epoch and epoch not in self.sec.keys and epoch <= self.sec.epoch + 4:
            self.want_epoch = max(self.want_epoch, epoch)
        opened = self.sec.open(frame)
        if opened is None:
            return
        ftype, src, data = opened
        self.last_heard = now
        if ftype == BEACON:
            self._on_beacon(src, data, rssi, now)
        elif ftype == ORDER:
            self._on_order(data, now)
        elif ftype == UNICAST:
            self._on_unicast(data, now)
        elif ftype == APP:
            self.app.on_app(src, data[0], data[1:])
        elif ftype == CALL:
            self._adopt(data[0], now, notice=0.5)

    def _on_beacon(self, src: int, data: bytes, rssi: float, now: float) -> None:
        count, flags = data[0], data[1]
        rec = np.frombuffer(data, REC, 1, 2)
        if self.up[src]:
            gap = min((count - int(self.ctr[src])) & 0xFF, 20) or 1
            p = self.p_in[src] * (1 - _ALPHA) ** (gap - 1)
            self.p_in[src] = p + _ALPHA * (1 - p)
        else:
            self.up[src] = True
            self.p_in[src] = 0.6
        self.ctr[src], self.last_rx[src], self.rssi[src] = count, now, rssi
        self.q_out[src] = (int(rec["links"][0][self.me >> 2]) >> ((self.me & 3) * 2)) & 3
        if rec["t"][0] > self.tab["t"][src]:
            self.tab[src] = rec[0]
        self._adopt(int(rec["chan"][0]), now)
        their_head = int(rec["head"][0])
        if their_head < self.head:
            for seq in range(max(their_head + 1, self.base), min(self.head, max(their_head + 1, self.base) + 2) + 1):
                if seq not in self.pending and now - self.heard.get(seq, -9) > 0.4:
                    self.pending[seq] = [now + self.rng.uniform(0.02, 0.25), 0]
        o = 2 + REC.itemsize
        if flags & 1:
            k = data[o]
            self.app.on_swarm_block(data[o + 1:o + 1 + k])
            o += 1 + k
        if flags & 8:
            hop, at = struct.unpack_from("<BI", data, o)
            o += 5
            if ((hop - self.hop) & 0xFF) in range(1, 32) and (self.hop_plan is None or hop > self.hop_plan[0] & 0xFF):
                self.hop_plan = (self.hop + ((hop - self.hop) & 0xFF), at / 100.0)
        if flags & 16:
            k = data[o]
            self.app.on_map_block(data[o + 1:o + 1 + k])
            o += 1 + k
        if flags & 2:
            n = self.n
            self.router.update(src, np.frombuffer(data, "<u2", n, o).astype(np.int32),
                               np.frombuffer(data, "<u2", n, o + 2 * n).astype(np.int32))
            o += 4 * n
        if flags & 4:
            recs = np.frombuffer(data, REC, data[o], o + 1)
            ids = recs["id"]
            news = recs[(recs["t"] > self.tab["t"][ids]) & (ids != self.me)]
            if len(news):
                self.tab[news["id"]] = news

    # ---- unicast -----------------------------------------------------------------------------
    def send_to(self, dst: int, kind: int, data: bytes, now: float) -> bool:
        """Route a message to any member. False if there is currently no route."""
        self.mid = (self.mid + 1) & 0xFFFF
        return self._forward(dst, self.me, 14, self.mid, kind, bytes([self.me]), data, now)

    def _forward(self, dst, origin, ttl, mid, kind, path, data, now) -> bool:
        nh = int(self.router.nh[dst]) if dst < self.n else -1
        if nh < 0 or not self.joined:
            self.stats["no_route"] += 1
            return False
        head = struct.pack("<BBBHBB", dst, origin, ttl, mid, kind, len(path))
        self._tx(self.sec.seal(UNICAST, head + path + data), nh)
        return True

    def _on_unicast(self, data: bytes, now: float) -> None:
        dst, origin, ttl, mid, kind, plen = struct.unpack_from("<BBBHBB", data)
        path, body = data[7:7 + plen], data[7 + plen:]
        if (origin, mid) in self.seen:
            return
        self.seen[(origin, mid)] = now
        if dst == self.me:
            self.app.on_unicast(origin, kind, body, list(path) + [self.me])
        elif ttl > 0:
            self.stats["forwarded"] += 1
            self._forward(dst, origin, ttl - 1, mid, kind, path + bytes([self.me]), body, now)

    def broadcast(self, kind: int, data: bytes) -> None:
        """One-hop application broadcast."""
        if self.joined:
            self._tx(self.sec.seal(APP, bytes([kind]) + data))

    # ---- orders ------------------------------------------------------------------------------
    def issue(self, body: dict, now: float, supersedes: bool = False) -> int:
        """Ground station only: sign the next order and put it into the log."""
        seq = max(self.log, default=self.head) + 1
        if supersedes:
            self.base = seq                       # late joiners may skip everything before this order
        if self.sec.revoked:                      # ... except who is excluded, so that travels along
            newest = max(self.commit)
            body = {**body, "excluded": sorted(self.sec.revoked), "key": [newest, self.commit[newest]]}
        raw = struct.pack("<HHI", seq, self.base, cs(now)) + zlib.compress(json.dumps(body, separators=(",", ":")).encode())
        self._on_order(self.sec.sign_order(raw), now)
        self.pending[seq] = [now, 0]
        return seq

    def _on_order(self, signed: bytes, now: float) -> None:
        if len(signed) < 72:
            self.sec.rejected["malformed"] += 1
            return
        seq, base, _ = struct.unpack_from("<HHI", signed)
        self.heard[seq] = now
        if seq in self.pending:
            self.pending[seq][1] += 1
        if seq <= self.head or seq in self.log:
            return
        raw = self.sec.verify_order(signed)
        if raw is None:
            return
        self.log[seq] = signed
        self.pending.setdefault(seq, [now + self.rng.uniform(0.005, 0.08), 0])
        self.base = max(self.base, base)
        if self.head + 1 < self.base:
            self.head = self.base - 1
        while self.head + 1 in self.log:
            self.head += 1
            raw = self.log[self.head][:-64]
            body = json.loads(zlib.decompress(raw[8:]))
            if "excluded" in body:
                self.sec.revoked |= set(body["excluded"])
                self.commit[body["key"][0]] = body["key"][1]
            if body.get("op") == "rekey":
                self._on_rekey(body, now)
            self.app.on_order(body, self.head)
        for old in [s for s in self.log if s < self.base]:
            del self.log[old]

    # ---- keys --------------------------------------------------------------------------------
    def bootstrap(self) -> None:
        """Ground station only: create the first group key."""
        self.sec.install(1, os.urandom(32))

    def rekey(self, revoke: list[int], now: float) -> int:
        """Ground station only: new group key that the revoked nodes will not get."""
        epoch = max(self.sec.keys) + 1
        key = os.urandom(32)
        self.sec.install(epoch, key, activate=False)
        return self.issue({"op": "rekey", "epoch": epoch, "check": key_check(key), "revoke": revoke, "at": now + 2.5}, now)

    def _on_rekey(self, body: dict, now: float) -> None:
        self.commit[body["epoch"]] = body["check"]
        self.sec.revoked |= set(body["revoke"])
        for j in body["revoke"]:
            if self.up[j]:
                self.up[j] = False
                self.router.drop(j)
        self.want_epoch = max(self.want_epoch, body["epoch"])
        self.switch = (body["epoch"], body["at"])

    def _keys(self, now: float) -> None:
        if self.switch and now >= self.switch[1]:
            epoch, at = self.switch
            if epoch in self.sec.keys:
                self.sec.epoch = max(self.sec.epoch, epoch)
                if now >= at + 3.0:
                    self.sec.forget_before(epoch)
                    self.switch = None
        if max(self.sec.keys, default=0) < self.want_epoch and now >= self.next_hello and self.me not in self.sec.revoked:
            self.next_hello = now + self.rng.uniform(0.3, 0.5)
            self._tx(self._plain(HELLO, self.sec.hello(cs(now), max(self.sec.keys, default=0))))
        for dst, (when, x_pub) in list(self.wraps.items()):
            if now >= when:
                del self.wraps[dst]
                if now - self.served.get(dst, -9) > 0.35 and dst not in self.sec.revoked and self._shareable():
                    self.served[dst] = now
                    self._tx(self._plain(KEYWRAP, self.sec.wrap_key(dst, x_pub, self._shareable(), cs(now))))

    def _shareable(self) -> int:
        """Newest epoch this node may hand out: it must have seen the signed order that says who is excluded."""
        return max((e for e in self.sec.keys if e == 1 or e in self.commit), default=0)

    def _on_hello(self, body: bytes, now: float) -> None:
        self.hello_budget = min(40.0, self.hello_budget + (now - self.hello_t) * 40.0)
        self.hello_t = now
        if self.hello_budget < 1.0:               # signature checks are expensive: do not let a flood of them hurt
            self.sec.rejected["flood"] += 1
            return
        self.hello_budget -= 1.0
        info = self.sec.read_hello(body, cs(now))
        if info is None:
            return
        node, have, x_pub = info
        if node != self.me and self._shareable() > have and node not in self.wraps:
            self.wraps[node] = (now + self.rng.uniform(0.0, 0.12), x_pub)

    def _on_wrap(self, body: bytes, now: float) -> None:
        if body and body[0] != self.me:
            self.served[body[0]] = now
            return
        got = self.sec.unwrap_key(body, cs(now))
        if got is None or got[0] in self.sec.keys:
            return
        epoch, key = got
        if epoch in self.commit and key_check(key) != self.commit[epoch]:
            self.sec.rejected["forged"] += 1
            return
        first = not self.joined
        later = self.switch is not None and self.switch[0] == epoch and now < self.switch[1]
        self.sec.install(epoch, key, activate=first or not later)
        if first:
            self.scan = None
            self.last_heard = now
            self.app.log("joined the mesh", "net")

    # ---- channel agility ---------------------------------------------------------------------
    def on_phy(self, noise_dbm: float, now: float) -> None:
        """Noise floor reported by the radio driver."""
        self.noise = noise_dbm
        if noise_dbm > -84.0:
            if self.jam_since is None:
                self.jam_since = now
        else:
            self.jam_since = None

    def _channel(self, now: float) -> None:
        if self.hop_plan and now >= self.hop_plan[1]:
            self.hop = self.hop_plan[0]
            self.hop_plan = None
            self.jam_since = None
            self.hop_hold = now + 8.0
            self.stats["hops"] += 1
            self.app.log(f"switched to channel {self.channel() + 1}", "net")
        jammed = self.jam_since is not None and now - self.jam_since > 0.8
        if jammed and self.hop_plan is None and now >= self.hop_hold:
            self.hop_plan = (self.hop + 1, now + 0.9)          # announced in every beacon until then
            self.app.log(f"interference on channel {self.channel() + 1}, moving the swarm", "warn")
        elif not self.joined and self.me != 0:
            if now >= self.next_scan:             # fresh boot: the swarm may be on any channel
                first = self.scan is None
                self.next_scan = now + (3.0 if first else 0.9)
                self.scan = self.sec.channel(0, self.channels) if first else (self.scan + 1) % self.channels
        elif now >= self.next_call:
            self.next_call = now + self.rng.uniform(3.0, 5.0)
            here = self.channel()
            other = self.sec.channel(self.hop - 1, self.channels) if self.hop and self.rng.random() < 0.6 else here
            if other == here:
                other = self.rng.choice([c for c in range(self.channels) if c != here])
            self._tx(self.sec.seal(CALL, bytes([self.hop & 0xFF])), channel=other)

    def _adopt(self, hop: int, now: float, notice: float = 0.0) -> None:
        """Another member is further along the hop sequence: catch up with it. With `notice`, tell companions first."""
        ahead = (hop - self.hop) & 0xFF
        if 0 < ahead < 128 and notice:
            self.hop_plan = (self.hop + ahead, now + notice)
        elif 0 < ahead < 128:
            self.hop += ahead
            self.hop_plan, self.jam_since, self.hop_hold = None, None, now + 8.0
