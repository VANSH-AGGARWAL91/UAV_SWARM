"""Collision avoidance: ORCA half-planes for other drones plus hard half-planes for obstacles.

Drone-drone: J. van den Berg, S. J. Guy, M. Lin, D. Manocha, "Reciprocal n-body Collision Avoidance" (2011).
The half-plane construction and the three linear programs follow the authors' open-source RVO2 library
(https://gamma.cs.unc.edu/RVO2/, University of North Carolina at Chapel Hill, Apache License 2.0).

Obstacles: every lidar return limits the approach speed towards it to what the drone can still brake from.
That is a half-plane in velocity space too, so both kinds of constraint go through the same solver. Obstacle
planes are hard: if everything cannot be satisfied, ORCA planes are relaxed first.

A line is (px, py, dx, dy); allowed velocities lie on the left of direction d through point p.
"""
from __future__ import annotations

import math

EPS = 1e-5
Line = tuple[float, float, float, float]


def drone_line(px, py, vx, vy, ox, oy, ovx, ovy, radius, tau, dt=0.2, share=0.5, right=0.0) -> Line:
    """ORCA half-plane induced by a drone at (ox, oy) moving at (ovx, ovy).

    share = 0.5 when the other drone runs the same rule, 1.0 when it cannot be trusted to react.
    right > 0: turn right, unless I already pass on the left by more than this part of the radius.
    """
    rx, ry = ox - px, oy - py
    wx0, wy0 = vx - ovx, vy - ovy
    dist2, r2 = rx * rx + ry * ry, radius * radius
    if dist2 > r2:
        inv = 1.0 / tau
        wx, wy = wx0 - inv * rx, wy0 - inv * ry
        wl2 = wx * wx + wy * wy
        dot = wx * rx + wy * ry
        if dot < 0.0 and dot * dot > r2 * wl2:          # closest point is on the cut-off circle
            wl = math.sqrt(wl2) or EPS
            nx, ny = wx / wl, wy / wl
            dx, dy = ny, -nx
            k = radius * inv - wl
            ux, uy = k * nx, k * ny
        else:                                           # closest point is on one of the legs
            leg = math.sqrt(dist2 - r2)
            if rx * wy - ry * wx > right * radius * math.hypot(wx0, wy0):
                dx, dy = (rx * leg - ry * radius) / dist2, (rx * radius + ry * leg) / dist2
            else:
                dx, dy = -(rx * leg + ry * radius) / dist2, -(-rx * radius + ry * leg) / dist2
            k = wx0 * dx + wy0 * dy
            ux, uy = k * dx - wx0, k * dy - wy0
    else:                                               # already too close: separate within dt
        inv = 1.0 / dt
        wx, wy = wx0 - inv * rx, wy0 - inv * ry
        wl = math.hypot(wx, wy)
        if wl < EPS:
            wx, wy, wl = 1.0, 0.0, 1.0
        nx, ny = wx / wl, wy / wl
        dx, dy = ny, -nx
        k = radius * inv - wl
        ux, uy = k * nx, k * ny
    return vx + share * ux, vy + share * uy, dx, dy


def right_of_way(dx, dy, vx, vy, ovx, ovy) -> int:
    """Who goes first, me or the drone that is (dx, dy) away from me? 1 = me, -1 = the other one, 0 = nobody: both make room.

    As in traffic: on nearly the same course the one in front goes first. Without this rule a drone cannot stop at its
    goal while others come up from behind, because half of the room has to come from it. Both drones have to use the
    speeds that were announced, or they come to different answers.
    """
    me, other = math.hypot(vx, vy), math.hypot(ovx, ovy)
    if me < 1.0 or other < 1.0 or vx * ovx + vy * ovy < 0.5 * me * other:       # one of us stands, or our courses differ by
        return 0                                                                # more than 60 degrees
    far = 0.34 * math.hypot(dx, dy)                     # clearly in front or behind, not beside me
    return int(dx * vx + dy * vy < -far * me) - int(dx * ovx + dy * ovy > far * other)


def obstacle_line(nx, ny, distance, standoff, tau, accel) -> Line:
    """Limit speed along the unit vector (nx, ny) that points at an obstacle `distance` metres away."""
    gap = distance - standoff
    if gap <= 0.0:
        cap = max(-2.0, 1.2 * gap)                      # inside the stand-off: back away
    else:
        cap = min(gap / tau, 0.8 * math.sqrt(2.0 * accel * gap))
    return nx * cap, ny * cap, -ny, nx


def _lp1(lines, n, radius, ox, oy, direction):
    px, py, dx, dy = lines[n]
    dot = px * dx + py * dy
    disc = dot * dot + radius * radius - (px * px + py * py)
    if disc < 0.0:
        return None
    root = math.sqrt(disc)
    lo, hi = -dot - root, -dot + root
    for i in range(n):
        qx, qy, ex, ey = lines[i]
        den = dx * ey - dy * ex
        num = ex * (py - qy) - ey * (px - qx)
        if abs(den) <= EPS:
            if num < 0.0:
                return None
            continue
        t = num / den
        if den >= 0.0:
            if t < hi:
                hi = t
        elif t > lo:
            lo = t
        if lo > hi:
            return None
    if direction:
        t = hi if ox * dx + oy * dy > 0.0 else lo
    else:
        t = min(max(dx * (ox - px) + dy * (oy - py), lo), hi)
    return px + t * dx, py + t * dy


def _lp2(lines, radius, ox, oy, direction):
    if direction:
        rx, ry = ox * radius, oy * radius
    else:
        speed = math.hypot(ox, oy)
        k = radius / speed if speed > radius else 1.0
        rx, ry = ox * k, oy * k
    for i, (px, py, dx, dy) in enumerate(lines):
        if dx * (py - ry) - dy * (px - rx) > 0.0:
            r = _lp1(lines, i, radius, ox, oy, direction)
            if r is None:
                return i, rx, ry
            rx, ry = r
    return len(lines), rx, ry


def _lp3(lines, hard, begin, radius, rx, ry):
    """Minimise the worst violation of the soft lines while keeping the hard ones."""
    worst = 0.0
    for i in range(begin, len(lines)):
        px, py, dx, dy = lines[i]
        if dx * (py - ry) - dy * (px - rx) <= worst:
            continue
        proj = list(lines[:hard])
        for j in range(hard, i):
            qx, qy, ex, ey = lines[j]
            den = dx * ey - dy * ex
            if abs(den) <= EPS:
                if dx * ex + dy * ey > 0.0:
                    continue
                lx, ly = 0.5 * (px + qx), 0.5 * (py + qy)
            else:
                t = (ex * (py - qy) - ey * (px - qx)) / den
                lx, ly = px + t * dx, py + t * dy
            nx, ny = ex - dx, ey - dy
            nl = math.hypot(nx, ny) or EPS
            proj.append((lx, ly, nx / nl, ny / nl))
        k, tx, ty = _lp2(proj, radius, -dy, dx, True)
        if k >= len(proj):
            rx, ry = tx, ty
        worst = dx * (py - ry) - dy * (px - rx)
    return rx, ry


def solve(hard: list[Line], soft: list[Line], pref: tuple[float, float], max_speed: float) -> tuple[float, float]:
    """Velocity closest to `pref` that satisfies every half-plane, or the least-bad one if none does."""
    lines = hard + soft
    k, vx, vy = _lp2(lines, max_speed, pref[0], pref[1], False)
    if k < len(lines):
        if k < len(hard):                               # boxed in by obstacles alone: stop and let the planner replan
            k2, vx, vy = _lp2(hard, max_speed, 0.0, 0.0, False)
            if k2 < len(hard):
                vx = vy = 0.0
            k = len(hard)
        vx, vy = _lp3(lines, len(hard), k, max_speed, vx, vy)
    return vx, vy
