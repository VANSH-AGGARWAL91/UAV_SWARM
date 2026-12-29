# UAV swarm: 50 autonomous drones in simulation

Fifty simulated drones fly as one swarm on one Windows laptop. Each one runs the real [ArduPilot](https://github.com/ArduPilot/ardupilot) flight software and its own onboard program. They share the work, hold formations, avoid each other and all obstacles, and repair their radio network by themselves. The ground station only says what should happen.

![50 drones surveying an area](docs/img/survey.png)

## Start

You need Windows 10 or 11, [Python 3.12 or newer](https://www.python.org/downloads/) and 8 GB of memory, better 16. It was tested on Windows 11 with 16 GB. No administrator rights are needed.

```powershell
git clone https://github.com/VANSH-AGGARWAL91/UAV_SWARM.git
cd UAV_SWARM
.\start.bat
```

The first start downloads about 200 MB. Then the control page opens at `http://localhost:8088`. After about a minute the drones are ready. Press **Run the demo** for a tour of five and a half minutes, or give your own orders. Closing the black window ends everything.

| Option | Effect |
|---|---|
| `.\start.bat --drones 20` | Fewer drones, for slower computers |
| `.\start.bat --gazebo` | Also opens the Gazebo 3D view. Install it once with `powershell -ExecutionPolicy Bypass -File setup.ps1 -Gazebo` (needs about 3 GB) |

## What it can do

* **Plan and share work.** Mark an area. The drones cut it into cells and bid for them in an auction. If a drone fails, its cells are auctioned again.
* **Fly in formation.** Eight shapes, along any route. Gaps close by themselves, and a new leader takes over if the leader fails.
* **Avoid collisions.** Lidar, a shared obstacle map, path planning and a last safety check on every command.
* **Talk over a secure mesh network.** Encrypted and signed messages, relays, routes that heal themselves, change of channel when it is jammed, lock-out of stolen drones.
* **Survive failures.** Switch off motors, radios or batteries, place unknown obstacles, turn on a jammer or an intruder, and watch what happens.

![The same swarm in Gazebo](docs/img/gazebo.png)

## Documents

| Document | Content |
|---|---|
| [docs/SWARM.md](docs/SWARM.md) | Everything in one place: operation, how it works, what was done and what went wrong, test results, complete technical reference, limits, sources |
| [docs/HARDWARE.md](docs/HARDWARE.md) | Every part needed to build it for real: per drone, ground station, prices, first steps |

This is a simulation. Read the [limits](docs/SWARM.md#7-limits) before planning anything with real drones.
