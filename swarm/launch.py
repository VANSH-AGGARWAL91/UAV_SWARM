"""Starts and supervises the whole simulation:  python -m swarm.launch [--drones N] [--gazebo] [--no-browser]

One ArduCopter SITL process per drone, a few processes hosting the onboard agents, the simulated world and the ground
station. On Windows everything is put into a job object, so closing this window ends all of it and nothing is left over.
"""
from __future__ import annotations

import argparse
import ctypes
import json
import os
import select
import shutil
import socket
import subprocess
import sys
import time
import webbrowser

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def own_job() -> object | None:
    """Tie all child processes to the lifetime of this one (Windows)."""
    if sys.platform != "win32":
        return None
    from ctypes import wintypes as w

    class Basic(ctypes.Structure):
        _fields_ = [("a", ctypes.c_int64), ("b", ctypes.c_int64), ("flags", w.DWORD), ("c", ctypes.c_size_t),
                    ("d", ctypes.c_size_t), ("e", w.DWORD), ("f", ctypes.c_size_t), ("g", w.DWORD), ("h", w.DWORD)]

    class Extended(ctypes.Structure):
        _fields_ = [("basic", Basic), ("io", ctypes.c_uint64 * 6), ("m", ctypes.c_size_t * 4)]

    k = ctypes.WinDLL("kernel32", use_last_error=True)
    k.CreateJobObjectW.restype = w.HANDLE
    k.GetCurrentProcess.restype = w.HANDLE
    k.SetInformationJobObject.argtypes = [w.HANDLE, ctypes.c_int, ctypes.c_void_p, w.DWORD]
    k.AssignProcessToJobObject.argtypes = [w.HANDLE, w.HANDLE]
    job = k.CreateJobObjectW(None, None)
    info = Extended()
    info.basic.flags = 0x2000                       # JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE
    k.SetInformationJobObject(job, 9, ctypes.byref(info), ctypes.sizeof(info))
    if not k.AssignProcessToJobObject(job, k.GetCurrentProcess()):
        print("note: could not create a job object; stop the simulation with Ctrl+C", file=sys.stderr)
    return job


def open_page(url: str, profile: str) -> None:
    """Open the control page in a window of its own.

    On a laptop with two graphics cards every browser draws on the slow one, whatever the page asks for. Only this start
    switch changes that, and it has to be there when the browser starts. So the page gets its own browser process with its
    own profile folder, and the browser you normally use is left as it is.
    """
    roots = [os.environ.get(k, "") for k in ("ProgramFiles", "ProgramFiles(x86)", "LOCALAPPDATA")]
    for app in ("Google/Chrome/Application/chrome.exe", "Microsoft/Edge/Application/msedge.exe"):
        for root in roots:
            exe = os.path.join(root, *app.split("/"))
            if root and os.path.exists(exe):
                subprocess.Popen([exe, f"--app={url}", f"--user-data-dir={profile}", "--force_high_performance_gpu", "--start-maximized",
                                  "--no-first-run", "--no-default-browser-check", "--hide-crash-restore-bubble"])
                return
    webbrowser.open(url)


class Launcher:
    def __init__(self, args):
        os.environ["SWARM_T0"] = repr(time.perf_counter())
        if args.drones:
            os.environ["SWARM_N"] = str(args.drones)
        if args.instance:
            os.environ["SWARM_INSTANCE"] = str(args.instance)
        from .config import INSTANCE, PORT_LAUNCH, RUN, Config
        from .mesh.security import provision
        self.cfg = Config()
        self.run_dir, self.first = str(RUN), 70 * INSTANCE      # SITL opens debug ports of its own, numbered by -I
        os.makedirs(self.run_dir, exist_ok=True)
        import pathlib
        provision(pathlib.Path(self.run_dir) / "keys", self.cfg.n + 1)
        self.bin = os.path.join(ROOT, "sitl", "ardupilot")
        if not os.path.exists(os.path.join(self.bin, "ArduCopter.elf")):
            sys.exit("ArduCopter SITL is missing. Run setup.ps1 first.")
        self.instance = INSTANCE
        self.view: subprocess.Popen | None = None
        self.sitl: dict[int, subprocess.Popen] = {}
        self.parts: dict[str, subprocess.Popen] = {}
        self.ctl = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.ctl.bind(("127.0.0.1", PORT_LAUNCH))
        self.flags = subprocess.CREATE_NO_WINDOW if sys.platform == "win32" else 0

    def python(self, name: str, *mod: str) -> None:
        log = open(os.path.join(self.run_dir, f"{name}.log"), "w", encoding="utf-8")
        env = {**os.environ, "OPENBLAS_NUM_THREADS": "1", "OMP_NUM_THREADS": "1", "PYTHONUNBUFFERED": "1"}
        self.parts[name] = subprocess.Popen([sys.executable, "-m", *mod], cwd=ROOT, stdout=log, stderr=subprocess.STDOUT,
                                            env=env, creationflags=self.flags)

    def vehicle(self, i: int) -> None:
        """Start (or replace) the autopilot of drone i on its pad."""
        old = self.sitl.pop(i, None)
        if old and old.poll() is None:
            old.kill()
            old.wait()
        d = os.path.join(self.run_dir, f"d{i:02d}")
        shutil.rmtree(d, ignore_errors=True)
        os.makedirs(d, exist_ok=True)
        shutil.copy(os.path.join(ROOT, "sitl", "params", "swarm.parm"), os.path.join(d, "swarm.parm"))
        # Every drone gets its own folder with links to the Cygwin libraries. Cygwin keeps one process table per library
        # path, and the Windows build of ArduCopter walks that table on every physics step: sharing one folder costs ten
        # times the CPU at 50 drones. The program itself is shared, because Windows Firewall judges each program file.
        libs = os.path.join(self.bin, "lib")
        for f in os.listdir(libs):
            try:
                os.link(os.path.join(libs, f), os.path.join(d, f))
            except OSError:
                shutil.copy(os.path.join(libs, f), os.path.join(d, f))
        lat, lon = self.cfg.to_latlon(*self.cfg.pad(i))
        from .config import PORT_FC
        # --rc-in-port 0: without it the simulator waits for a remote control on the whole network (see swarm.parm).
        self.sitl[i] = subprocess.Popen(
            [os.path.join(self.bin, "ArduCopter.elf"), "--model", "x", "--speedup", "1", "--defaults", "swarm.parm", f"-I{self.first + i - 1}", "--sysid", str(i),
             "--home", f"{lat:.8f},{lon:.8f},{self.cfg.site['alt']},0", "--serial0", f"udpclient:127.0.0.1:{PORT_FC + i}", "--rc-in-port", "0"],
            cwd=d, env={**os.environ, "PATH": d + os.pathsep + os.environ.get("PATH", "")},
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, creationflags=self.flags)

    def gazebo(self) -> None:
        """Open the Gazebo 3D view of the running swarm. Optional: setup.ps1 -Gazebo installs it."""
        if self.view and self.view.poll() is None:
            return
        d = os.path.join(ROOT, "gazebo")
        if not os.path.exists(os.path.join(d, ".pixi", "envs", "default", "python.exe")):
            print("Gazebo is not installed. Run  setup.ps1 -Gazebo  first.")
            return
        cache = os.path.join(d, ".cache")
        env = {**os.environ, "PIXI_CACHE_DIR": cache, "RATTLER_CACHE_DIR": cache, "PIXI_HOME": os.path.join(cache, "home"), "PYTHONUNBUFFERED": "1"}
        log = open(os.path.join(self.run_dir, "gazebo.log"), "w", encoding="utf-8")
        self.view = subprocess.Popen([os.path.join(d, "pixi.exe"), "run", "--frozen", "python", "view.py", "--instance", str(self.instance),
                                      "--drones", str(self.cfg.n)], cwd=d, env=env, stdout=log, stderr=subprocess.STDOUT, creationflags=self.flags)

    def start(self) -> None:
        self.python("world", "swarm.sim.world")
        time.sleep(1.5)
        for w in range(self.cfg.workers):
            self.python(f"worker{w}", "swarm.worker", str(w))
        self.python("gcs", "swarm.gcs")
        time.sleep(1.0)
        for i in range(1, self.cfg.n + 1):
            self.vehicle(i)
            time.sleep(0.05)

    def watch(self) -> None:
        self.ctl.setblocking(False)
        while True:
            ready, _, _ = select.select([self.ctl], [], [], 1.0)
            if ready:
                try:
                    m = json.loads(self.ctl.recv(4096))
                except (OSError, ValueError):
                    continue
                if m.get("op") == "restart":
                    self.vehicle(int(m["id"]))
                elif m.get("op") == "gazebo":
                    self.gazebo()
                elif m.get("op") == "quit":
                    return
            for name, p in self.parts.items():
                if p.poll() is not None:
                    print(f"{name} stopped (exit code {p.returncode}); see {os.path.join(self.run_dir, name)}.log")
                    return

    def stop(self) -> None:
        for p in [*self.parts.values(), *self.sitl.values()]:
            if p.poll() is None:
                p.kill()


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--drones", type=int, help="number of drones (default from config/swarm.toml)")
    ap.add_argument("--instance", type=int, default=0, help="1, 2, ... runs another swarm beside the first one")
    ap.add_argument("--no-browser", action="store_true", help="do not open the control page")
    ap.add_argument("--gazebo", action="store_true", help="also open the Gazebo 3D view")
    args = ap.parse_args()
    job = own_job()                                  # keep the handle: closing it ends all children
    sim = Launcher(args)
    url = f"http://localhost:{sim.cfg.web_port}"
    print(f"Starting {sim.cfg.n} ArduCopter autopilots and the swarm software ...")
    try:
        sim.start()
        print(f"Ground station: {url}\nThe drones need about 45 s for GPS and EKF. Close this window or press Ctrl+C to stop everything.")
        if not args.no_browser:
            open_page(url, os.path.join(sim.run_dir, "browser"))
        if args.gazebo:
            sim.gazebo()
        sim.watch()
    except KeyboardInterrupt:
        pass
    finally:
        sim.stop()
        del job


if __name__ == "__main__":
    main()
