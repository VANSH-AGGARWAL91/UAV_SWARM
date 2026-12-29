"""Shows the running swarm in Gazebo Sim.

    pixi run python view.py [--instance N] [--server-only]

The flight physics stay in ArduPilot: every drone is a real autopilot with its own simulated airframe. Gazebo is the 3D
world around them. This script writes the world from config/scene.json, starts Gazebo's server and window, and then moves
the 3D models to the true positions and attitudes that the simulation publishes in shared memory.
It only reads from the simulation, so opening or closing Gazebo never influences the flight.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import pathlib
import struct
import subprocess
import sys
import time
import tomllib
import urllib.request
from multiprocessing import shared_memory
from xml.sax.saxutils import escape

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from swarm.launch import own_job  # noqa: E402
CONFIG = HERE.parent / "config"
WORLD = "swarm"
SCALE = 4.0              # models are drawn larger than life, otherwise a drone 200 m away is one pixel
RATE = 30.0              # pose updates per second
ROW = struct.Struct("<16d")
X, Y, Z, VX, VY, VZ, YAW, STAMP, ARMED, RADIO, BATT, DEAD, CHAN, MEMBER, ROLL, PITCH = range(16)


# ---- the world -------------------------------------------------------------------------------------
def material(rgb, alpha=1.0, emissive=0.0) -> str:
    c = " ".join(f"{v:.3f}" for v in rgb)
    glow = f"<emissive>{' '.join(f'{v * emissive:.3f}' for v in rgb)} 1</emissive>" if emissive else ""
    return f"<material><ambient>{c} {alpha}</ambient><diffuse>{c} {alpha}</diffuse><specular>0.1 0.1 0.1 1</specular>{glow}</material>"


def visual(name, geometry, pose, rgb, alpha=1.0, emissive=0.0, shadow=True) -> str:
    see = f"<transparency>{1 - alpha:.2f}</transparency>" if alpha < 1 else ""
    return (f'<visual name="{name}"><pose>{pose}</pose><geometry>{geometry}</geometry>{see}'
            f'<cast_shadows>{"true" if shadow else "false"}</cast_shadows>{material(rgb, 1.0, emissive)}</visual>')


def box(x, y, z) -> str:
    return f"<box><size>{x:.3f} {y:.3f} {z:.3f}</size></box>"


def cylinder(r, h) -> str:
    return f"<cylinder><radius>{r:.3f}</radius><length>{h:.3f}</length></cylinder>"


def static(name, pose, visuals) -> str:
    return f'<model name="{escape(name)}"><static>true</static><pose>{pose}</pose><link name="link">{"".join(visuals)}</link></model>'


WALLS = [(0.86, 0.80, 0.66), (0.78, 0.55, 0.42), (0.83, 0.83, 0.80), (0.71, 0.74, 0.77), (0.88, 0.74, 0.55)]
ROOF, GLASS = (0.35, 0.36, 0.38), (0.24, 0.36, 0.46)


def building(o, k) -> str:
    w, d, h = o["w"], o["d"], o["h"]
    parts = [visual("walls", box(w, d, h), f"0 0 {h / 2} 0 0 0", WALLS[k % len(WALLS)]),
             visual("roof", box(w + 0.8, d + 0.8, 0.6), f"0 0 {h + 0.1} 0 0 0", ROOF)]
    for f in range(max(int(h // 4), 1)):                       # one band of windows per floor
        parts.append(visual(f"floor{f}", box(w + 0.4, d + 0.4, 1.5), f"0 0 {4 * f + 2.4} 0 0 0", GLASS, shadow=False))
    return static(o["id"], f"{o['x']} {o['y']} 0 0 0 {math.radians(o.get('rot', 0))}", parts)


def round_thing(o) -> str:
    r, h, kind = o["r"], o["h"], o["id"][0]
    if kind == "T":                                            # tree
        parts = [visual("trunk", cylinder(0.12 * r, 0.35 * h), f"0 0 {0.17 * h} 0 0 0", (0.35, 0.25, 0.16)),
                 visual("crown", f"<cone><radius>{r}</radius><length>{0.8 * h}</length></cone>", f"0 0 {0.6 * h} 0 0 0", (0.20, 0.42, 0.20))]
    elif kind in "XN":                                         # not on any map the drones have
        bands = max(int(h // 6), 1)
        parts = [visual(f"b{i}", cylinder(r, h / bands), f"0 0 {(i + 0.5) * h / bands} 0 0 0", (0.85, 0.16, 0.10) if i % 2 else (0.96, 0.96, 0.93))
                 for i in range(bands)]
    else:                                                      # tank, chimney, mast
        parts = [visual("body", cylinder(r, h), f"0 0 {h / 2} 0 0 0", (0.80, 0.81, 0.80)),
                 visual("rim", cylinder(r + 0.25, 1.0), f"0 0 {h - 0.2} 0 0 0", (0.60, 0.24, 0.18))]
    return static(o["id"], f"{o['x']} {o['y']} 0 0 0 0", parts)


def drone(i, x, y) -> str:
    s, dark, arm = SCALE, (0.10, 0.12, 0.15), (0.12, 0.13, 0.15)
    parts = [visual("body", box(0.24 * s, 0.15 * s, 0.07 * s), "0 0 0 0 0 0", (0.95, 0.95, 0.93)),
             visual("battery", box(0.15 * s, 0.08 * s, 0.05 * s), f"0 0 {0.055 * s} 0 0 0", (0.05, 0.35, 0.85), emissive=0.4),
             visual("nose", box(0.06 * s, 0.13 * s, 0.06 * s), f"{0.14 * s} 0 0 0 0 0", (1.0, 0.40, 0.02), emissive=0.8),
             visual("lidar", cylinder(0.035 * s, 0.04 * s), f"0 0 {0.095 * s} 0 0 0", (0.02, 0.02, 0.02))]
    for k in range(4):
        a = math.pi / 4 + k * math.pi / 2
        c, q = math.cos(a) * 0.25 * s, math.sin(a) * 0.25 * s
        if k < 2:
            parts.append(visual(f"arm{k}", box(0.5 * s, 0.025 * s, 0.022 * s), f"0 0 {0.004 * s * k} 0 0 {a}", arm))
        parts.append(visual(f"motor{k}", cylinder(0.02 * s, 0.05 * s), f"{c:.3f} {q:.3f} {0.025 * s} 0 0 0", dark))
        parts.append(visual(f"rotor{k}", cylinder(0.14 * s, 0.006 * s), f"{c:.3f} {q:.3f} {0.055 * s} 0 0 0", (1.0, 0.50, 0.08), alpha=0.75, shadow=False))
    return (f'<model name="D{i:02d}"><pose>{x} {y} {0.12 * s:.2f} 0 0 1.5708</pose><link name="base"><gravity>false</gravity>'
            f'<inertial><mass>2.0</mass><inertia><ixx>0.05</ixx><iyy>0.05</iyy><izz>0.08</izz></inertia></inertial>{"".join(parts)}</link></model>')


def build_world(cfg: dict, n: int) -> str:
    scene = json.loads((CONFIG / "scene.json").read_text(encoding="utf-8"))
    x0, y0, x1, y1 = cfg["site"]["bounds"]
    gx, gy, gz = cfg["site"]["gcs"]
    cols, gap = cfg["pads"]["cols"], cfg["pads"]["spacing"]
    rows = math.ceil(n / cols)
    models = [static("ground", f"{(x0 + x1) / 2} {(y0 + y1) / 2} 0 0 0 0", [
        visual("grass", f"<plane><normal>0 0 1</normal><size>{x1 - x0 + 1600} {y1 - y0 + 1600}</size></plane>", "0 0 0 0 0 0", (0.47, 0.58, 0.36), shadow=False)])]
    flat = [visual("apron", box(cols * gap + 6, rows * gap + 6, 0.06), "0 0 0.03 0 0 0", (0.55, 0.56, 0.56), shadow=False),
            visual("road1", box(9, 420, 0.05), "235 125 0.02 0 0 0", (0.36, 0.37, 0.38), shadow=False),
            visual("road2", box(400, 9, 0.05), "270 128 0.025 0 0 0", (0.36, 0.37, 0.38), shadow=False),
            visual("town", box(330, 230, 0.03), "270 160 0.012 0 0 0", (0.62, 0.62, 0.57), shadow=False)]
    models.append(static("surfaces", "0 0 0 0 0 0", flat))
    pads = []
    for i in range(1, n + 1):
        r, c = divmod(i - 1, cols)
        px, py = (c - (cols - 1) / 2) * gap, (r - (rows - 1) / 2) * gap
        pads.append(visual(f"pad{i}", cylinder(1.5, 0.02), f"{px} {py} 0.075 0 0 0", (0.94, 0.94, 0.90), shadow=False))
        models.append(drone(i, px, py))
    models.append(static("pads", "0 0 0 0 0 0", pads))
    models.append(static("ground_station", f"{gx} {gy} 0 0 0 0", [
        visual("van", box(6, 2.6, 2.6), "0 0 1.5 0 0 0", (0.93, 0.93, 0.95)), visual("stripe", box(6.05, 2.65, 0.4), "0 0 1.4 0 0 0", (0.11, 0.37, 0.66)),
        visual("mast", cylinder(0.08, gz), f"0 0 {gz / 2 + 1} 0 0 0", (0.3, 0.3, 0.3)), visual("antenna", cylinder(0.25, 1.2), f"0 0 {gz + 1.4} 0 0 0", (0.95, 0.95, 0.95))]))
    k = 0
    for o in scene["obstacles"]:
        models.append(building(o, k) if o["kind"] == "box" else round_thing(o))
        k += o["kind"] == "box"
    for t in scene["targets"]:
        models.append(static(f"target{t['id']}", f"{t['x']} {t['y']} 0 0 0 0.6", [visual("tarp", box(4, 4, 0.15), "0 0 0.12 0 0 0", (1.0, 0.42, 0.05), emissive=0.5)]))
    return f"""<?xml version="1.0"?>
<!-- Written by gazebo/view.py from config/scene.json. Changes made here are lost the next time it runs. -->
<sdf version="1.12">
  <world name="{WORLD}">
    <physics name="fifty_hz" type="ignored"><max_step_size>0.02</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <gravity>0 0 0</gravity>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <scene><ambient>0.55 0.57 0.60 1</ambient><background>0.67 0.80 0.92 1</background><grid>false</grid><shadows>true</shadows><sky/></scene>
    <light name="sun" type="directional"><pose>0 0 300 0 0 0</pose><cast_shadows>true</cast_shadows><intensity>1.0</intensity>
      <diffuse>1 0.98 0.92 1</diffuse><specular>0.2 0.2 0.2 1</specular><direction>0.45 0.50 -0.85</direction></light>
{chr(10).join('    ' + m for m in models)}
  </world>
</sdf>
"""


def build_gui(camera: str) -> str:
    def small(name: str, title: str, inner: str = "") -> str:
        keys = "".join(f'<property key="{k}" type="{t}">{v}</property>' for k, t, v in (
            ("resizable", "bool", "false"), ("width", "double", 5), ("height", "double", 5), ("state", "string", "floating"), ("showTitleBar", "bool", "false")))
        return f'<plugin filename="{name}" name="{title}"><gz-gui>{keys}</gz-gui>{inner}</plugin>'
    return f"""<?xml version="1.0"?>
<window>
  <width>1280</width><height>800</height>
  <style material_theme="Light" material_primary="BlueGrey" material_accent="LightBlue" toolbar_color_light="#f3f3f3" toolbar_text_color_light="#111111"
    toolbar_color_dark="#414141" toolbar_text_color_dark="#f3f3f3" plugin_toolbar_color_light="#bbdefb" plugin_toolbar_text_color_light="#111111"
    plugin_toolbar_color_dark="#607d8b" plugin_toolbar_text_color_dark="#eeeeee"/>
  <menus><drawer default="false"></drawer></menus>
  <dialog_on_exit>false</dialog_on_exit>
</window>
<plugin filename="MinimalScene" name="3D View">
  <gz-gui><title>3D View</title><property type="bool" key="showTitleBar">false</property><property type="string" key="state">docked</property></gz-gui>
  <engine>ogre2</engine><scene>scene</scene><ambient_light>0.5 0.5 0.5</ambient_light><background_color>0.67 0.80 0.92</background_color>
  <camera_pose>{camera}</camera_pose><camera_clip><near>2</near><far>2500</far></camera_clip>
</plugin>
{small("EntityContextMenuPlugin", "Entity context menu")}
{small("GzSceneManager", "Scene Manager")}
{small("InteractiveViewControl", "Interactive view control")}
{small("CameraTracking", "Camera Tracking")}
{small("SelectEntities", "Select Entities")}
{small("CameraFps", "Camera FPS")}
"""


# ---- the bridge ------------------------------------------------------------------------------------
class Bridge:
    """Copies true poses from the simulation's shared memory into Gazebo, and adds obstacles dropped by the operator."""

    def __init__(self, n: int, instance: int, web_port: int):
        from gz.msgs.boolean_pb2 import Boolean
        from gz.msgs.entity_factory_pb2 import EntityFactory
        from gz.msgs.entity_pb2 import Entity
        from gz.msgs.pose_v_pb2 import Pose_V
        from gz.transport import Node
        self.Pose_V, self.Boolean, self.EntityFactory, self.Entity = Pose_V, Boolean, EntityFactory, Entity
        self.node, self.n = Node(), n
        self.name, self.url = f"swarm_truth{instance or ''}", f"http://127.0.0.1:{web_port}/api/state"
        self.tilt = {i: (0.0, 0.0) for i in range(1, n + 1)}
        self.extra: dict[str, dict] = {}
        self.sent = self.failed = 0

    def open(self):
        try:
            return shared_memory.SharedMemory(name=self.name, track=False)
        except FileNotFoundError:
            return None

    def poses(self, buf):
        msg, newest = self.Pose_V(), 0.0
        for i in range(1, self.n + 1):
            r = ROW.unpack_from(buf, i * ROW.size)
            if not r[STAMP]:
                continue
            newest = max(newest, r[STAMP])
            a, b = self.tilt[i]                                      # attitude arrives five times a second: smooth it
            a, b = a + 0.25 * (r[ROLL] - a), b + 0.25 * (r[PITCH] - b)
            self.tilt[i] = a, b
            p = msg.pose.add()
            p.name = f"D{i:02d}"
            p.position.x, p.position.y, p.position.z = r[X], r[Y], max(r[Z], 0.0) + 0.12 * SCALE
            cr, sr, cp, sp = math.cos(a / 2), math.sin(a / 2), math.cos(-b / 2), math.sin(-b / 2)
            yaw = math.radians(90.0 - r[YAW])
            cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
            q = p.orientation
            q.w, q.x = cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy
            q.y, q.z = cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy
        return msg, newest

    def obstacles(self) -> None:
        """Obstacles that the operator places or removes on the control page."""
        try:
            with urllib.request.urlopen(self.url, timeout=1.0) as f:
                now = {o["id"]: o for o in (json.load(f).get("world") or {}).get("extra", [])}
        except (OSError, ValueError):
            return
        for k in now.keys() - self.extra.keys():
            m = self.EntityFactory()
            m.sdf = f'<?xml version="1.0"?><sdf version="1.12">{round_thing(now[k])}</sdf>'
            self.node.request(f"/world/{WORLD}/create", m, self.EntityFactory, self.Boolean, 500)
        for k in self.extra.keys() - now.keys():
            m = self.Entity()
            m.name, m.type = k, self.Entity.MODEL
            self.node.request(f"/world/{WORLD}/remove", m, self.Entity, self.Boolean, 500)
        self.extra = now

    def run(self, alive) -> None:
        shm, due, t_web, t_change, last = None, time.perf_counter(), 0.0, time.perf_counter(), -1.0
        while alive():
            t = time.perf_counter()
            if shm is None:
                shm = self.open()
                if shm is None:
                    time.sleep(0.5)
                    continue
                t_change = t
            msg, newest = self.poses(shm.buf)
            if newest != last:
                last, t_change = newest, t
                ok, _ = self.node.request(f"/world/{WORLD}/set_pose_vector", msg, self.Pose_V, self.Boolean, 200)
                self.sent, self.failed = self.sent + ok, self.failed + (not ok)
            elif t - t_change > 5.0:                                 # simulation gone: let go of its memory so that it can restart
                shm.close()
                shm = None
                continue
            if t - t_web > 1.5:
                t_web = t
                self.obstacles()
            due = max(due + 1.0 / RATE, time.perf_counter() - 0.2)
            time.sleep(max(0.0, due - time.perf_counter()))


# ---- start -----------------------------------------------------------------------------------------
def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--instance", type=int, default=0)
    ap.add_argument("--drones", type=int)
    ap.add_argument("--server-only", action="store_true", help="no window, for tests")
    ap.add_argument("--camera", default="-75 -135 88 0 0.27 0.86", help="start pose of the camera: x y z roll pitch yaw")
    ap.add_argument("--seconds", type=float, help="stop after this time, for tests")
    a = ap.parse_args()
    cfg = tomllib.loads((CONFIG / "swarm.toml").read_text(encoding="utf-8"))
    n = a.drones or cfg["swarm"]["drones"]
    home = HERE / ".cache" / f"home{a.instance or ''}"
    home.mkdir(parents=True, exist_ok=True)
    sdf, gui = home / "swarm.sdf", home / "gui.config"
    sdf.write_text(build_world(cfg, n), encoding="utf-8")
    gui.write_text(build_gui(a.camera), encoding="utf-8")
    # own message partition on the local machine only, and Gazebo's logs and settings inside the project folder
    os.environ.update(GZ_PARTITION=f"swarm{a.instance}", GZ_IP="127.0.0.1", USERPROFILE=str(home), HOME=str(home))
    os.environ.setdefault("SHIM_MCCOMPAT", "0x800000001")          # laptops with two graphics chips: use the NVIDIA one for this window
    exe = pathlib.Path(sys.prefix) / "Library" / "libexec" / "gz" / "sim10"
    job = own_job()                                                # Gazebo ends together with this script, whatever happens
    kids = [subprocess.Popen([str(exe / "gz-sim-main.exe"), "-s", "-r", "-v", "1", str(sdf)])]
    if not a.server_only:
        kids.append(subprocess.Popen([str(exe / "gz-sim-gui-client.exe"), "--verbose", "1", "--gui-config", str(gui)]))
    bridge, t0 = Bridge(n, a.instance, cfg["swarm"]["web_port"] + a.instance), time.perf_counter()
    try:
        bridge.run(lambda: all(k.poll() is None for k in kids) and not (a.seconds and time.perf_counter() - t0 > a.seconds))
    except KeyboardInterrupt:
        pass
    finally:
        print(f"Gazebo view closed. {bridge.sent} pose updates sent, {bridge.failed} failed.")
        for k in kids:
            if k.poll() is None:
                k.kill()
        del job


if __name__ == "__main__":
    main()
