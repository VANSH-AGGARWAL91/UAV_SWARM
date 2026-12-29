"""Decentralised task allocation with the Consensus-Based Bundle Algorithm (CBBA).

H.-L. Choi, L. Brunet, J. P. How, "Consensus-Based Decentralized Auctions for Robust Task Allocation",
IEEE T-RO 25(4), 2009. Every drone bids for tasks on its own and exchanges only (winning bid, winner, timestamps)
with its radio neighbours; the rule table in `_consensus` is Table I of the paper, vectorised.

Dynamic missions follow N. Buckman, H.-L. Choi, J. P. How, "Partial Replanning for Decentralized Dynamic Task
Allocation" (2018): when tasks appear or a drone is lost, only work that has not been started is auctioned again.

Fast start: drones that wait on the same pad all want the same nearest cells, and plain CBBA needs dozens of message
rounds to sort that out. Each drone therefore first predicts the whole allocation from the positions it already knows
through gossip (`seed`), the idea of hybrid information and plan consensus (Johnson, Choi, How, 2013), and CBBA only has to
settle the few places where those predictions disagree.
"""
from __future__ import annotations

import struct
from dataclasses import dataclass, field

import numpy as np

NONE = 255
SURVEY, RELAY, INSPECT, VISIT = 0, 1, 2, 3
KIND_NAMES = {SURVEY: "survey", RELAY: "relay", INSPECT: "inspect", VISIT: "visit"}
LOCKED = 1.0e6      # bid of a task that is being executed
FOREVER = 1.0e5     # duration of relay tasks


@dataclass(slots=True)
class Task:
    key: int
    kind: int
    x: float
    y: float
    dur: float
    reward: float
    alt: float = 0.0
    path: list = field(default_factory=list)


class Cbba:
    STEAL = 1.3         # a task changes hands only for a bid this much better: stops chains of pointless swaps

    def __init__(self, me: int, bundle_size: int = 3, discount: float = 0.985, speed: float = 7.0):
        self.me, self.lt, self.lam, self.speed = me, bundle_size, discount, speed
        self.mission = 0
        self.s = np.zeros(256, np.int64)        # newest information about each agent, centiseconds
        self.load(0, [])

    # ---- task set ----------------------------------------------------------------------------
    def load(self, mission: int, tasks: list[Task]) -> None:
        self.mission = mission
        self.tasks: list[Task] = []
        self.index: dict[int, int] = {}
        self.static = len(tasks)
        self.y = np.zeros(0, np.float32)
        self.z = np.zeros(0, np.uint8)
        self.done = np.zeros(0, bool)
        self.xy = np.zeros((0, 2))
        self.dur = np.zeros(0)
        self.reward = np.zeros(0)
        self.bundle: list[int] = []             # order in which tasks were won
        self.path: list[int] = []               # order in which they will be flown
        self.locked: int | None = None
        self.s[:] = 0
        self._extend(tasks)

    def _extend(self, tasks: list[Task]) -> None:
        if not tasks:
            return
        for t in tasks:
            self.index[t.key] = len(self.tasks)
            self.tasks.append(t)
        k = len(tasks)
        self.y = np.concatenate([self.y, np.zeros(k, np.float32)])
        self.z = np.concatenate([self.z, np.full(k, NONE, np.uint8)])
        self.done = np.concatenate([self.done, np.zeros(k, bool)])
        self.xy = np.concatenate([self.xy, np.array([(t.x, t.y) for t in tasks], float)])
        self.dur = np.concatenate([self.dur, np.array([t.dur for t in tasks], float)])
        self.reward = np.concatenate([self.reward, np.array([t.reward for t in tasks], float)])

    def add(self, task: Task) -> bool:
        """Add a pop-up task. Returns False if it is already known."""
        if task.key in self.index:
            return False
        self._extend([task])
        return True

    # ---- predicted allocation ----------------------------------------------------------------
    def seed(self, team: list[tuple[int, float, float]]) -> None:
        """Sequential greedy allocation for the whole team, computed locally from (id, x, y) of every member."""
        open_ = np.nonzero(~self.done)[0]
        if not len(open_) or not team:
            return
        ids = [a for a, _, _ in team]
        pos = np.array([(x, y) for _, x, y in team], float)
        t = np.zeros(len(ids))
        load = np.zeros(len(ids), int)
        xy, rew, dur = self.xy[open_], self.reward[open_], self.dur[open_]
        gain = rew * self.lam ** (np.hypot(pos[:, 0:1] - xy[:, 0], pos[:, 1:2] - xy[:, 1]) / self.speed)
        self.y[open_], self.z[open_] = 0.0, NONE
        self.bundle, self.path, self.locked = [], [], None
        for _ in range(min(len(open_), len(ids) * self.lt)):
            a, j = np.unravel_index(int(np.argmax(gain)), gain.shape)
            if gain[a, j] <= 1e-3:
                break
            q = int(open_[j])
            self.y[q], self.z[q] = gain[a, j], ids[a]
            if ids[a] == self.me:
                self.bundle.append(q)
                self.path.append(q)
            t[a] += np.hypot(*(xy[j] - pos[a])) / self.speed + dur[j]
            pos[a] = xy[j]
            load[a] += 1
            gain[:, j] = 0.0
            if load[a] >= self.lt or dur[j] >= FOREVER:
                gain[a] = 0.0
            else:
                taken = gain[a] <= 0.0
                gain[a] = rew * self.lam ** (t[a] + np.hypot(pos[a, 0] - xy[:, 0], pos[a, 1] - xy[:, 1]) / self.speed)
                gain[a, taken] = 0.0

    # ---- bundle construction (phase 1) -------------------------------------------------------
    def build(self, x: float, y: float) -> bool:
        """Greedily add the tasks with the best marginal score. Returns True if the bundle changed."""
        changed = False
        T = len(self.tasks)
        if T == 0:
            return False
        self._refresh(x, y)
        floor = min((float(self.y[j]) for j in self.bundle if j != self.locked), default=np.inf)
        while len(self.bundle) <= self.lt:
            if any(self.dur[j] >= FOREVER for j in self.path):
                break                           # a relay stays on its post
            gain, where = self._marginal(x, y)
            if len(self.bundle) == self.lt:     # one extra place for urgent work: relays and pop-up tasks
                gain = np.where(self.reward > 150.0, gain, 0.0)
                floor = np.inf
            gain = np.minimum(gain, floor)      # non-increasing bids along the bundle guarantee convergence
            better = gain > np.where((self.z != NONE) & (self.z != self.me), self.y * self.STEAL, self.y) + 1e-3
            gain = np.where(better & ~self.done & (gain > 1e-3), gain, 0.0)
            gain[self.bundle] = 0.0
            j = int(np.argmax(gain))
            if gain[j] <= 0.0:
                break
            self.y[j], self.z[j] = gain[j], self.me
            self.bundle.append(j)
            self.path.insert(int(where[j]), j)
            floor = float(gain[j])
            changed = True
            if self.dur[j] >= FOREVER:          # nothing after a relay post would ever be flown
                for q in self.path[int(where[j]) + 1:]:
                    self.y[q], self.z[q] = 0.0, NONE
                    self._drop(q)
        return changed

    def _refresh(self, x: float, y: float) -> None:
        """Raise the bids on my own tasks as I get closer to them, so nobody takes them for no gain."""
        t, px, py = 0.0, x, y
        for j in self.path:
            t += float(np.hypot(self.xy[j, 0] - px, self.xy[j, 1] - py)) / self.speed
            if j != self.locked and self.z[j] == self.me:
                self.y[j] = max(float(self.y[j]), self.reward[j] * self.lam ** t)
            t += self.dur[j]
            px, py = self.xy[j]

    def _marginal(self, x: float, y: float) -> tuple[np.ndarray, np.ndarray]:
        """Best increase of the time-discounted path reward for each task, and where to insert it."""
        T, lam, v = len(self.tasks), self.lam, self.speed
        pts = [(x, y)] + [tuple(self.xy[j]) for j in self.path]
        depart = [0.0]                           # time at which the drone leaves each point of the current path
        arrive = []
        for a, b, j in zip(pts, pts[1:], self.path):
            t = depart[-1] + np.hypot(b[0] - a[0], b[1] - a[1]) / v
            arrive.append(t)
            depart.append(t + self.dur[j])
        worth = [self.reward[j] * lam ** t for j, t in zip(self.path, arrive)]
        best, where = np.full(T, -np.inf), np.zeros(T, int)
        first = 1 if self.locked is not None and self.path and self.path[0] == self.locked else 0
        for n in range(first, len(self.path) + 1):
            a = pts[n]
            leg = np.hypot(self.xy[:, 0] - a[0], self.xy[:, 1] - a[1]) / v
            t = depart[n] + leg
            g = self.reward * lam ** t
            after = sum(worth[n:])
            if after > 0.0:
                b = pts[n + 1]
                delay = leg + self.dur + np.hypot(self.xy[:, 0] - b[0], self.xy[:, 1] - b[1]) / v \
                    - np.hypot(b[0] - a[0], b[1] - a[1]) / v
                g = g + after * (lam ** np.maximum(delay, 0.0) - 1.0)
            up = g > best
            best[up], where[up] = g[up], n
        return best, where

    # ---- execution hooks ---------------------------------------------------------------------
    def current(self) -> Task | None:
        return self.tasks[self.path[0]] if self.path else None

    def lock(self) -> None:
        """Mark the first task of the path as being executed: nobody can outbid it any more."""
        if self.path and self.locked != self.path[0]:
            j = self.path[0]
            self.locked = j
            self.y[j], self.z[j] = LOCKED - self.me, self.me
            self.bundle.remove(j)
            self.bundle.insert(0, j)

    def finish(self) -> None:
        """The locked task is complete."""
        if self.locked is not None:
            self.done[self.locked] = True
            self._drop(self.locked)
            self.locked = None

    def _drop(self, j: int) -> None:
        if j in self.bundle:
            self.bundle.remove(j)
        if j in self.path:
            self.path.remove(j)

    def replan(self) -> None:
        """Partial replanning: release everything that has not been started."""
        for j in [j for j in self.bundle if j != self.locked]:
            if self.z[j] == self.me:
                self.y[j], self.z[j] = 0.0, NONE
            self._drop(j)

    def release_all(self) -> None:
        """This drone leaves the mission (battery, failure): hand every task back."""
        self.locked = None
        self.replan()
        mine = (self.z == self.me) & ~self.done
        self.y[mine], self.z[mine] = 0.0, NONE
        self.bundle.clear()
        self.path.clear()

    def lost(self, agent: int, stamp: int) -> int:
        """Agent is gone: free its tasks. The fresh timestamp makes this decision win over older gossip."""
        mask = (self.z == agent) & ~self.done
        n = int(mask.sum())
        if n:
            self.y[mask], self.z[mask] = 0.0, NONE
        self.s[agent] = max(int(self.s[agent]), stamp)
        return n

    def holders(self) -> np.ndarray:
        """Agents that currently hold unfinished tasks."""
        return np.unique(self.z[(self.z != NONE) & ~self.done])

    # ---- consensus (phase 2) -----------------------------------------------------------------
    def pack(self, stamp: int, agents: int) -> bytes:
        s = self.s[:agents].copy()
        s[self.me] = stamp
        S, D = self.static, len(self.tasks) - self.static
        out = [struct.pack("<HIBHB", self.mission, stamp, agents, S, D), s.astype("<u4").tobytes(),
               self.y[:S].astype("<f4").tobytes(), self.z[:S].tobytes(), np.packbits(self.done[:S]).tobytes()]
        for j in range(S, S + D):
            t = self.tasks[j]
            out.append(struct.pack("<IBhhfBB", t.key, t.kind, int(t.x * 10), int(t.y * 10), float(self.y[j]),
                                   int(self.z[j]), int(self.done[j])))
        return b"".join(out)

    def merge(self, k: int, payload: bytes, make_task) -> bool:
        """Apply neighbour k's message. `make_task(key, kind, x, y)` builds pop-up tasks seen for the first time."""
        mission, stamp, agents, S, D = struct.unpack_from("<HIBHB", payload)
        if mission != self.mission or S != self.static:
            return False
        o = 10
        sk = np.zeros(256, np.int64)
        sk[:agents] = np.frombuffer(payload, "<u4", agents, o)
        o += 4 * agents
        yk = np.frombuffer(payload, "<f4", S, o)
        o += 4 * S
        zk = np.frombuffer(payload, np.uint8, S, o)
        o += S
        nb = (S + 7) // 8
        dk = np.unpackbits(np.frombuffer(payload, np.uint8, nb, o), count=S).astype(bool) if S else np.zeros(0, bool)
        o += nb
        idx = np.arange(S)
        if D:
            extra = [struct.unpack_from("<IBhhfBB", payload, o + 15 * i) for i in range(D)]
            for key, kind, tx, ty, *_ in extra:
                if key not in self.index:
                    self.add(make_task(key, kind, tx / 10, ty / 10))
            idx = np.concatenate([idx, np.array([self.index[e[0]] for e in extra])])
            yk = np.concatenate([yk, np.array([e[4] for e in extra], np.float32)])
            zk = np.concatenate([zk, np.array([e[5] for e in extra], np.uint8)])
            dk = np.concatenate([dk, np.array([e[6] for e in extra], bool)])
        changed = self._consensus(k, idx, yk, zk, dk, sk)
        np.maximum(self.s, sk, out=self.s)
        self.s[k] = max(int(self.s[k]), stamp)
        return changed

    def _consensus(self, k, idx, yk, zk, dk, sk) -> bool:
        me, yi, zi = self.me, self.y[idx], self.z[idx]
        if np.array_equal(zk, zi) and np.array_equal(yk, yi) and not (dk & ~self.done[idx]).any():
            return False
        si = self.s
        better = (yk > yi + 1e-3) | ((np.abs(yk - yi) <= 1e-3) & (zk < zi))
        newer_zk = sk[zk] > si[zk]              # k knows more recent news about its winner than I do
        newer_zi = sk[zi] > si[zi]              # k knows more recent news about my winner than I do
        older_zk = si[zk] > sk[zk]
        k_self, k_me, k_none = zk == k, zk == me, zk == NONE
        k_other = ~(k_self | k_me | k_none)
        i_me, i_k, i_none = zi == me, zi == k, zi == NONE
        i_other = ~(i_me | i_k | i_none)
        same = zk == zi

        update = k_self & ((i_me & better) | i_k | i_none | (i_other & (newer_zi | better)))
        reset = k_me & (i_k | (i_other & newer_zi))
        update |= k_other & ((i_me & newer_zk & better) | (i_k & newer_zk) | (i_none & newer_zk) | (same & newer_zk)
                             | (i_other & ~same & newer_zk & (newer_zi | better)))
        reset |= k_other & ((i_k & ~newer_zk) | (i_other & ~same & newer_zi & older_zk))
        update |= k_none & (i_k | (i_other & newer_zi))

        self.y[idx] = np.where(update, yk, np.where(reset, 0.0, yi))
        self.z[idx] = np.where(update, zk, np.where(reset, NONE, zi))
        self.done[idx] |= dk
        for j in [j for j in self.bundle if self.done[j]]:
            if j == self.locked:
                self.locked = None
            self._drop(j)
        for n, j in enumerate(self.bundle):
            if self.z[j] != me:                 # outbid: this task and everything won after it goes back
                for q in self.bundle[n + 1:]:
                    if self.z[q] == me and q != self.locked:
                        self.y[q], self.z[q] = 0.0, NONE
                for q in self.bundle[n:]:
                    if q == self.locked and self.z[q] != me:
                        self.locked = None
                    if q != self.locked:
                        self._drop(q)
                break
        return bool(update.any() or reset.any() or dk.any())
