"""A guided tour of the swarm: the same commands an operator could click, in a sensible order, with captions."""
from __future__ import annotations

import asyncio
import math

from .config import now


class Demo:
    AREA = [110, 50, 430, 270]

    def __init__(self, station):
        self.st = station
        self.task: asyncio.Task | None = None
        self.caption, self.step = "", 0

    STEPS = 12

    def status(self) -> dict:
        on = self.task is not None and not self.task.done()
        return {"on": on, "caption": self.caption if on else "", "step": self.step, "steps": self.STEPS}

    def start(self) -> None:
        self.stop()
        self.task = asyncio.get_running_loop().create_task(self.run())

    def stop(self) -> None:
        if self.task and not self.task.done():
            self.task.cancel()
        self.caption, self.step = "", 0

    # ---- helpers -----------------------------------------------------------------------------
    def say(self, text: str) -> None:
        self.step += 1
        self.caption = text

    def do(self, **m) -> None:
        self.st.todo.put(m)

    def sim(self, **m) -> None:
        self.st.todo.put({"op": "sim", "cmd": m})

    def drones(self) -> list[dict]:
        return self.st.snapshot()["drones"]

    async def until(self, cond, limit: float, settle: float = 0.0) -> bool:
        t0 = now()
        while now() - t0 < limit:
            if cond():
                await asyncio.sleep(settle)
                return True
            await asyncio.sleep(0.5)
        return False

    def flying(self, share: float = 0.95) -> bool:
        d = [x for x in self.drones() if not x["lost"]]
        return sum(x["air"] and x["mode"] not in ("takeoff", "arming") for x in d) >= share * len(d)

    async def formed(self, limit: float) -> None:
        def ok():
            s = self.st.snapshot()
            f = s["formation"]
            return bool(f) and now() > self.st.sw.t0 + self.st.sw.dur + 1.0
        await asyncio.sleep(3)
        await self.until(ok, limit, 2.0)

    def workers(self, k: int) -> list[int]:
        return [d["id"] for d in self.drones() if d["mode"] == "task" and not d["lost"]][:k]

    def open_spot(self) -> tuple[float, float] | None:
        """A place in the unfinished part of the survey area where nobody is right now."""
        s = self.st.snapshot()
        up = [(d["x"], d["y"]) for d in s["drones"] if d["known"] and not d["lost"]]
        spots = [(min(math.dist((t[2], t[3]), p) for p in up), t[2], t[3]) for t in (s["mission"] or {"tasks": []})["tasks"] if t[1] == "survey" and not t[5]]
        free = [p for p in spots if p[0] > 30]
        return min(free)[1:] if free else None                      # the nearest one that is still safe: drones will pass there soon

    # ---- script ------------------------------------------------------------------------------
    async def run(self) -> None:
        self.step = 0
        self.sim(op="reset_stats")
        self.say("All drones run their own checks, then take off in waves")
        await self.until(lambda: sum(d["mode"] in ("ready", "hold", "formation", "standby") for d in self.drones()) >= 0.95 * self.st.cfg.n, 90)
        self.do(op="takeoff", alt=25)
        await self.until(self.flying, 60, 3)

        self.say("Vee formation: the leader assigns slots so that paths do not cross")
        self.do(op="formation", shape="vee", spacing=7, alt=40, route=[[0, 60], [40, 150]])
        await self.formed(45)
        await asyncio.sleep(10)

        self.say("Reconfiguring to a circle, then a sphere")
        self.do(op="formation", shape="circle", spacing=7, alt=45, route=[])
        await self.formed(45)
        self.do(op="formation", shape="sphere", spacing=8, alt=58, route=[])
        await self.formed(45)
        await asyncio.sleep(4)

        self.say("The leader fails. A successor takes over and the gap is closed")
        self.do(op="formation", shape="wedge", spacing=7, alt=45, route=[[40, 100]])
        await self.formed(45)
        lead = self.st.sw.leader
        if lead:
            self.sim(op="kill", ids=[lead])
        await asyncio.sleep(16)

        self.say("Area survey: the drones split the work among themselves and post relays")
        self.do(op="survey", area=self.AREA, alt=35, after="hold")
        await self.until(lambda: len(self.workers(99)) > 15, 60, 6)

        self.say("Three drones fail in flight. Their cells go back to auction")
        self.sim(op="kill", ids=self.workers(3))
        await asyncio.sleep(14)

        self.say("An obstacle that is on no map. The first lidar that sees it warns everybody")
        spot = self.open_spot()
        if spot:
            self.sim(op="obstacle", x=spot[0], y=spot[1])
        await asyncio.sleep(16)

        self.say("A relay loses its radio. Routes heal and another drone takes the post")
        relay = [d["id"] for d in self.drones() if d["mode"] == "relay" and not d["lost"]][:1]
        if relay:
            self.sim(op="radio", ids=relay, on=False)
        await asyncio.sleep(16)

        self.say("A jammer hits the channel. The swarm hops to a clean one")
        self.sim(op="jam", x=200, y=130)
        await asyncio.sleep(16)

        self.say("An intruder replays and forges messages. Every one is rejected")
        self.sim(op="rogue", x=150, y=60, on=True)
        await asyncio.sleep(14)
        self.sim(op="rogue", x=0, y=0, on=False)
        self.sim(op="jam_clear")
        self.sim(op="obstacle_clear")

        self.say("Finishing the survey")
        await self.until(lambda: self.st.mission_t1 is not None, 240, 4)

        self.say("Everyone returns to their own pad")
        if relay:
            self.sim(op="radio", ids=relay, on=True)
        self.do(op="return")
        await self.until(lambda: not any(d["air"] and not d["lost"] for d in self.drones()), 150, 3)
        self.caption = ""
