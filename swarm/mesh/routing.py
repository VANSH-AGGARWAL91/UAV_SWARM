"""Loop-free distance-vector routing after the Babel protocol (RFC 8966), vectorised over all destinations.

Each node advertises (sequence number, metric) per destination. A neighbour's route is only usable if it is
*feasible*: its sequence number is newer than, or its metric strictly smaller than, the best this node ever
advertised. That is what keeps the network free of routing loops while links come and go. Link cost is the expected
number of transmissions in both directions (ETX x 256), so lossy links are avoided before they break.
"""
from __future__ import annotations

import numpy as np

INF = 0xFFFF
HYSTERESIS = 0.88          # switch next hop only for a clear improvement


class BabelRouter:
    BUMP = 2.0             # a node renews its sequence number this often; bounds recovery when no feasible route is left

    def __init__(self, me: int, n: int):
        self.me, self.n = me, n
        self.seq = 1
        self.adv_seq = np.zeros((n, n), np.int32)
        self.adv_met = np.full((n, n), INF, np.int32)
        self.cost = np.full(n, INF, np.int32)
        self.fd_seq = np.zeros(n, np.int32)
        self.fd_met = np.full(n, INF, np.int32)
        self.nh = np.full(n, -1, np.int32)
        self.met = np.full(n, INF, np.int32)
        self.sel_seq = np.zeros(n, np.int32)
        self.changes = 0

    @staticmethod
    def _newer(a, b):
        d = (a - b) & 0xFFFF
        return (d != 0) & (d < 0x8000)

    def update(self, j: int, seqs: np.ndarray, mets: np.ndarray) -> None:
        """Route advertisement heard from neighbour j."""
        self.adv_seq[j] = seqs
        self.adv_met[j] = mets

    def drop(self, j: int) -> None:
        self.cost[j] = INF
        self.adv_met[j] = INF

    def recompute(self) -> int:
        """Select the best feasible next hop for every destination. Returns how many next hops changed."""
        total = np.minimum(self.adv_met + self.cost[:, None], INF)
        total[self.adv_met >= INF] = INF
        feasible = self._newer(self.adv_seq, self.fd_seq) | ((self.adv_seq == self.fd_seq) & (self.adv_met < self.fd_met))
        fresh = self.fd_met >= INF                      # nothing advertised yet: any route is feasible
        total = np.where(feasible | fresh, total, INF)
        best = np.argmin(total, axis=0)
        cols = np.arange(self.n)
        best_met = total[best, cols]
        held = np.where(self.nh >= 0, total[np.maximum(self.nh, 0), cols], INF)
        keep = (held < INF) & (best_met >= held * HYSTERESIS)
        nh = np.where(keep, self.nh, np.where(best_met < INF, best, -1))
        nh[self.me] = self.me
        moved = int(((nh != self.nh) & (self.nh >= 0)).sum())
        self.changes += moved
        self.nh = nh
        self.met = np.where(keep, held, best_met)
        self.met[self.me] = 0
        self.sel_seq = np.where(nh >= 0, self.adv_seq[np.maximum(nh, 0), cols], self.sel_seq)
        return moved

    def advertise(self, now: float) -> tuple[np.ndarray, np.ndarray]:
        """(sequence numbers, metrics) to broadcast. Also records them as the new feasibility distance."""
        self.seq = (int(now / self.BUMP) + 1) & 0xFFFF     # from GPS time, so it keeps increasing across a reboot
        seqs, mets = self.sel_seq.copy(), self.met.copy()
        seqs[self.me], mets[self.me] = self.seq, 0
        live = mets < INF
        newer = live & (self._newer(seqs, self.fd_seq) | (self.fd_met >= INF))
        tighter = live & (seqs == self.fd_seq) & (mets < self.fd_met)
        self.fd_seq = np.where(newer, seqs, self.fd_seq)
        self.fd_met = np.where(newer | tighter, mets, self.fd_met)
        return seqs, mets
