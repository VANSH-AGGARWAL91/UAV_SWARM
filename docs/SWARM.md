# The 50-drone swarm: explanation, history and complete reference

This one document explains what the project is, how to use it, how it works, what was done to build it (including what went wrong), how it was tested, and every technical detail needed to change it. The parts to buy for real drones are in [HARDWARE.md](HARDWARE.md).

It was written by Claude, the AI assistant that built this project for the owner of this repository on 28 and 29 December 2026. All numbers were measured on the owner's laptop unless the text says otherwise.

| Chapter | Read it if you want to |
|---|---|
| [1. What this is](#1-what-this-is) | get the idea in two minutes |
| [2. Start and operate it](#2-start-and-operate-it) | fly the swarm |
| [3. How it works](#3-how-it-works) | understand it, no formulas needed |
| [4. What was done, step by step](#4-what-was-done-step-by-step) | know the history: decisions, mistakes, fixes |
| [5. Tests and results](#5-tests-and-results) | see the evidence |
| [6. Technical reference](#6-technical-reference) | look something up or change something |
| [7. Limits](#7-limits) | know what this does not prove |
| [8. Sources and licences](#8-sources-and-licences) | find the papers and programs behind it |

---

## 1. What this is

Fifty simulated drones fly as one swarm on one Windows laptop. Every drone runs the **real ArduPilot flight software** (ArduCopter 4.7.4-beta1), the same program that runs on a real flight controller. Next to each autopilot runs a second program, written for this project, that decides what this one drone does. On a real drone it would run on a small companion computer.

**No central computer steers the drones.** The ground station only says *what* should happen: "survey this area", "fly as a circle". Who does which part, who stands where, how the messages find their way and how nobody gets hit is decided on board, by fifty programs that can talk to each other only by (simulated) radio.

| What was asked for | How it is done | Try it on the control page |
|---|---|---|
| PX4 or ArduPilot | ArduPilot, one real autopilot program per drone | – |
| A swarm of 50 drones | 50 by default, any number from 1 to 62 | *Take off* |
| Autonomous mission planning, dynamic task allocation | Every drone cuts the area into the same cells and bids for them in an auction. If a drone fails, its cells are auctioned again | *Mark an area* |
| Formation management and reconfiguration | Eight shapes, shortest ways to the places, gaps close by themselves, a new leader takes over if the leader fails | The shape buttons, *Lose the leader* |
| Obstacle detection and collision avoidance | A 360° lidar on each drone, a shared obstacle map, path planning and a last safety check on every command | *Unknown obstacle* |
| Secure, self-healing multi-node mesh network | Own mesh protocol with encryption, certificates and signed orders. Every drone forwards for the others | *All radio links*, *Intruder transmitter* |
| Automatic network reconfiguration and recovery | Routes heal, lost relays are replaced, the swarm leaves a jammed channel, a restarted drone joins again through any neighbour | *Fail the radio*, *Jam the channel* |
| Open-source tools, papers and projects | [Chapter 8](#8-sources-and-licences) | – |
| Simple control page with live status | A page in the browser | `http://localhost:8088` |
| Gazebo | Optional 3D view of the same flight | *Open Gazebo* |
| Hardware for the drones and the ground station | [HARDWARE.md](HARDWARE.md) | – |

![The control page during a survey](img/survey.png)

---

## 2. Start and operate it

### 2.1 Install (once)

You need Windows 10 or 11 (64 bit), [Python 3.12 or newer](https://www.python.org/downloads/) and 8 GB of memory, better 16. It was tested on Windows 11 with 16 GB. No administrator rights are needed, and everything stays inside the project folder.

```powershell
git clone https://github.com/VANSH-AGGARWAL91/UAV_SWARM.git
cd UAV_SWARM
.\start.bat
```

The first start downloads about 200 MB (Python packages and the ArduPilot simulator), which took under two minutes here. Every file from ArduPilot is compared with a checksum.

For the Gazebo 3D view, run this once. It needs about 3 GB of disk space:

```powershell
powershell -ExecutionPolicy Bypass -File setup.ps1 -Gazebo
```

### 2.2 Start and stop

| Command | What it does |
|---|---|
| `.\start.bat` | 50 drones and the control page |
| `.\start.bat --drones 20` | a smaller swarm, for slower computers |
| `.\start.bat --gazebo` | also opens the Gazebo window |
| `.\start.bat --no-browser` | does not open the page |
| `.\start.bat --instance 1` | a second swarm next to the first one, page at `http://localhost:8089` |

The drones need 45 to 80 seconds until GPS and position estimate are good, exactly like real ones. **To stop everything, close the black window** or press Ctrl+C in it. No program is left running.

### 2.3 The control page

![Vee formation of 50 drones](img/vee.png)

**Top:** one line that says what the swarm is doing, and six numbers: drones in the air, drones in radio contact, leader, radio channel, smallest distance between any two drones, messages refused by the security layer.

**Left, *Orders*:**

| Button | What happens |
|---|---|
| Take off | All drones start in waves and hover at 25 m |
| Hold | Everybody stops where they are |
| Return to pads | Everybody lands on their own pad |
| Land here | Everybody lands on the nearest free ground. Asks once more |
| The eight shapes | Fly this formation, with the spacing (5–20 m) and height (12–100 m) set below |
| Draw a route | Click points on the map, then *Fly this route*. The formation goes there |
| Mark an area | Drag a rectangle. The page shows a plan (cells, relays, time), and *Start survey* sends it |
| Add a point | While a survey runs: one extra place that some drone should visit |
| No-fly zone | Drag a rectangle that everybody must stay out of |

**Left, *Failure tests*:** these buttons break things in the simulated world, to see how the swarm copes: cut the motors of a drone, fail its radio, drain its battery, lose the leader, switch on a jammer or an intruder, place an obstacle that is on no map, turn up the wind. *Send replacements* puts new drones on the pads of the lost ones.

**Map:** drag with the left mouse button to move, with the right one to turn, use the wheel to zoom. Click a drone to select it, hold Shift for several. Esc cancels a drawing. *Reveal hidden objects* shows what the drones do not know: unmapped obstacles, targets and true positions.

![Failure tests on the left, a selected drone on the right](img/tests.png)

**Right:** the selected drone in detail with its own orders (*Send to a point*, *Hold here*, *Return to pad*, *Rejoin the swarm*, *Lock out of network*), and the log.

**Bottom:** all drones at a glance with state, height and battery.

### 2.4 The demo

*Run the demo* shows everything in about six minutes: take-off, vee, circle and sphere, loss of the leader, area survey, loss of three drones, an unmapped obstacle, loss of a relay, a jammer, an intruder, the end of the survey and the flight home. Any order you give yourself ends the demo at once.

### 2.5 If something does not work

| You see | Do this |
|---|---|
| "No connection to the ground station" | The simulation is not running or still starting. Start it with `.\start.bat` |
| Drones stay at "checking sensors" | Normal for up to 80 seconds after the start |
| Windows asks whether a program may use the network | You can press Cancel. The swarm talks only inside your computer |
| Everything is slow, drones report "no contact" for no reason | Fewer drones: `.\start.bat --drones 20` |
| "ArduCopter SITL is missing" | Run `setup.ps1` |
| Something else | Look into the files `sitl\run\*.log` |

---

## 3. How it works

### 3.1 The programs

```mermaid
flowchart LR
  page["Control page<br/>(browser)"] <--> gcs["Ground station<br/>mesh node 0"]
  gcs <-->|encrypted frames| air(("Simulated world<br/>radio, obstacles, faults"))
  air <--> a1["Onboard program<br/>of D01"]
  air <--> a2["Onboard program<br/>of D02"]
  air <--> a3["... of D50"]
  a1 <-->|MAVLink| f1["ArduPilot<br/>of D01"]
  a2 <-->|MAVLink| f2["ArduPilot<br/>of D02"]
  a3 <-->|MAVLink| f3["... of D50"]
  air -.->|true positions| gz["Gazebo 3D view<br/>(optional)"]
```

* **ArduPilot** keeps its drone in the air: motors, attitude, GPS, battery, emergency functions. There are 50 copies, one per drone.
* **The onboard program** (`swarm/agent.py`) is the brain of one drone. It knows only what a real drone would know: the data of its own autopilot, its own lidar and camera, and what arrives by radio.
* **The simulated world** (`swarm/sim/`) plays nature. It decides which radio message reaches whom, what the lidar sees and who has crashed. On real drones this part disappears.
* **The ground station** (`swarm/gcs.py`) is a member of the radio network like the drones. The only thing special about it: it holds the key that signs orders.

### 3.2 What a drone does, ten times a second

1. **Listen.** Read position, speed and battery from the autopilot, and everything that came by radio.
2. **Look.** Five times a second: the lidar picture. What is known, what is new, what moves?
3. **Decide.** The first rule that fits wins: *battery low → fly home. Nobody to be heard → rules for lost drones. An order just for me → do that. Otherwise → the order for the swarm.*
4. **Find a way** to where I want to be, around everything that is known to be in the way.
5. **Make it safe.** Change the wanted velocity as little as possible, but so that nothing comes too close.
6. **Fly.** Send the velocity to the autopilot.

If this program crashes or freezes, ArduPilot notices. It stops the drone after 1.5 seconds and flies home by itself after 5.

### 3.3 A survey: planning and sharing the work

**Planning.** The order contains only the rectangle and the height. Every drone derives the same task list from it: cells of about 30 × 30 m, each with a zigzag path, plus posts for radio relays if the area is far away. Nobody has to send waypoints around.

**The auction.** Every drone makes a bid for the tasks that suit it best: the value of the task, reduced by 1.5 % for every second it needs to get there. Neighbours tell each other the highest bids they know. Whoever is outbid gives the task up and looks for another one. After a few rounds everybody agrees, without a referee. The method is called CBBA (consensus-based bundle algorithm) and comes from MIT.

**A fast start.** At the beginning all drones stand together and would all want the same nearest cells. So each one first works out a proposal for everybody from the positions it already knows. The auction then only has to settle the differences.

**Changes in flight.**

* A drone fails: after 6 seconds of silence its tasks are free again and the others bid for them.
* A camera finds a target: the drone creates a new task "fly around it and look closely", and somebody takes it.
* You add a point: the same.
* Tasks that somebody has already started are not touched, so the swarm does not fall into confusion at every change.

### 3.4 Formations

The healthy drone with the lowest number is the **leader**. It does not steer the others. It only announces where the middle of the formation is, which shape it has and who has which place. Everything else each drone does itself.

* **Who goes where:** places are given out so that the sum of the squared distances is as small as possible. Then the straight ways to the places do not cross.
* **A drone drops out:** the shape is worked out again for one drone less.
* **A drone flies home for a new battery:** its place stays free for up to four minutes.
* **The leader fails:** everybody has a copy of its last announcement. After two seconds of silence the next one continues from there.
* **On a route** the middle moves only as fast as the slowest can follow. No-fly zones are flown around with room for the whole formation. If the formation does not fit between buildings, it climbs over them and comes down again behind.

### 3.5 Not hitting anything

Several layers work on top of each other, from far-sighted to last-second:

| Layer | What it does | Looks ahead |
|---|---|---|
| Path planning (A*) | Finds the way around buildings, no-fly zones and everything that any lidar in the swarm has found | whole site |
| Way through formations | A drone that has to leave the middle of a formation goes straight up or down, across, and down or up again. It never squeezes between its neighbours | whole formation |
| ORCA | Two drones on collision course each turn away a little, both by the same rule, so they never dodge to the same side | 3.5 seconds |
| Lidar limit | Never flies faster towards an obstacle than it can brake 4 m in front of it. Works without radio and without a map | 28 m |
| Moving silent things | Follows things that the lidar sees but no radio message explains, for example a drone with a dead radio, and avoids them alone | 32 m |
| ArduPilot | Stops when no commands arrive, keeps the outer fence, lands at 10 % battery | – |

**What one drone sees, all know.** If the lidar finds something solid that is on no map, the drone marks that 5 × 5 m square and tells the others. If later a drone can look straight through the square, it is cleared again, for everybody.

### 3.6 The radio network

**Beacons.** Five times a second every node sends a short message: "I am here, my position and state, how well I hear each of you, these ways I know, and what is new about the others."

**Routes.** From these beacons every node learns for each destination which neighbour to hand a message to. It prefers reliable connections, not short ones. If a neighbour is silent for 1.2 seconds, the route over it is dropped and another one is used. The rules come from the Babel routing protocol and guarantee that no message runs in circles.

**Everybody knows everything.** Every node has a table with the newest state of all others and passes on what is news. That is why the swarm needs no central memory. If the network breaks into two parts, each part works on, and when they meet again the tables merge by themselves.

**Orders** are numbered. Every beacon says up to which number a drone has them all. Whoever is behind gets the missing ones from the nearest neighbour, not from the ground station.

![All radio links and a relay](img/links.png)

### 3.7 Security

Before the flight every drone gets its own identity: a secret key and a certificate, signed by the "mission authority". With these it can join the network through any member.

| Attack | Why it fails |
|---|---|
| Listening in | Every message is encrypted (ChaCha20-Poly1305) |
| Sending invented messages | Without the network key the check value is wrong, and the message is thrown away |
| Recording a message and sending it again | Every message carries its time and is accepted once, for two seconds at most |
| Inventing orders | Orders must be signed with the ground station's secret key. No drone has it, so not even a stolen drone can give orders |
| Joining with an own device | No certificate, no key |
| Flooding with join requests | At most 40 are checked per second, the rest is dropped unread |
| Using a stolen drone | *Lock out of network*: everybody else changes to a new key that this drone does not get |
| Jamming the radio channel | The whole swarm hops to the next channel of a secret sequence, announced a moment ahead |

What this does *not* protect against is in [chapter 7](#7-limits).

### 3.8 What happens when something fails

| Failure | What the swarm does by itself | Measured |
|---|---|---|
| A drone crashes in formation | The gap is closed | 7 s when it was the leader: 5 s until the successor takes over, 2 s more for the new places |
| The leader crashes | The next one takes over with the same plan | 5 s after its motors were cut: about 3 s in which it falls and still sends, then 2 s of silence |
| A drone crashes during a survey | Its tasks go back to auction | After 2 s if it can still report the failure, after 6 s of silence if not |
| A radio relay fails | Messages take another way, another drone takes the post | All others stayed connected. 8 s later another drone was on the post |
| The channel is jammed | Everybody hops to another one | Whole network back after 2.6 s |
| The ground station is silent | The mission goes on. After 120 s everybody flies home | 20 of 20 on their own pads after 150 s |
| A drone hears nobody | It waits, climbs to its own height above the traffic, flies to where the others were, then home | All 20 at once: 20 of 20 on their own pads after 99 s |
| A drone restarts or is replaced | It joins again through any neighbour and gets all orders | Two replaced drones were back in the network after 2 and 13 s |
| Battery low | It flies home in time (not all at once), gets a new battery and takes its place again | Everybody back in place after 122 s at the latest |
| The onboard program of a drone keeps failing | After 2 s it is switched off. ArduPilot notices the silence, stops the drone and flies it home at a height of 60 m | On its own pad after 64 s. The others closed the gap (five drones) |

### 3.9 Gazebo

The flight physics are computed by ArduPilot's own simulator inside each autopilot program. Gazebo shows the same flight as a 3D world: a small bridge program copies the true positions into it 30 times a second. Opening or closing Gazebo therefore never changes the flight. It also keeps the load low enough for 50 drones on a laptop.

![The swarm in Gazebo](img/gazebo.png)

---

## 4. What was done, step by step

### 4.1 Decisions at the start

| Decision | Reason |
|---|---|
| **ArduPilot**, not PX4 | ArduPilot offers a ready simulator for Windows, so 50 autopilots run without a second operating system. PX4 would have needed a Linux system inside Windows. Only the file `swarm/fc.py` talks to the autopilot, so PX4 could be connected there later |
| **Decisions on board**, not on the ground | The swarm has to go on when any single part fails, including the ground station |
| **Physics by ArduPilot**, Gazebo only as a view | Keeps the load low enough for 50 drones on a laptop, and the swarm also runs without Gazebo |
| **Own radio simulation with real messages** | Every frame is really encrypted, signed, sent, lost and repeated, in real time. That way the network code itself is tested, not a model of it |
| **Fifty independent onboard programs**, packed into four processes | They share nothing except the simulated radio. Fifty separate Python processes would need much more memory |
| **Own control page**, not QGroundControl | Existing ground stations show single drones, but not the auction, the network, the leader or the formation |
| **Python** for the swarm, JavaScript without extra tools for the page | Easy to read and change, nothing to compile |

### 4.2 The steps

1. **Research.** Papers and open-source projects for each of the five capabilities (list in [chapter 8](#8-sources-and-licences)), and a check of the laptop: Ryzen 7 5800H, 16 GB memory, RTX 3060, Windows 11.
2. **One autopilot, then fifty.** Download with checksums, own parameter file, start and stop of all programs together.
3. **The simulated world.** Radio with distance, buildings, noise and full channels. Lidar and camera. A referee that measures the true distance between all drones ten times a second. Switches for failures.
4. **The network.** Encryption, certificates, joining, beacons, routes, orders, channel hopping, lock-out.
5. **The autonomy.** Avoidance, formations, planning, auction, leader election, rules for low battery and lost contact.
6. **The control page**, then the failure tests and the demo.
7. **Gazebo** as an additional view.
8. **Long tests** with many failures, and corrections. This took the most time, see below.
9. **The hardware list** for real drones, with prices looked up in December 2026.
10. **Set-up script, test on an empty copy, this document, upload to GitHub.**

### 4.3 What went wrong and how it was fixed

These are the problems that mattered. Most of them only showed up with many drones and long flights.

| Problem | Cause | Fix |
|---|---|---|
| 50 autopilots used 10.5 processor threads, far too much | All copies shared one set of Windows helper libraries (Cygwin), which probably made them wait for each other. The cause was not proven, only the cure | Each drone starts from its own folder with its own copy of the libraries: 1.0 to 1.5 threads for all 50 |
| Drones trembled at low battery. In a long free flight of this early version there were **11 collisions and 11 near misses** | To save computing time the autopilot runs 100 times a second instead of 400. With the standard control values it overreacted: a third of all motor commands hit the limit, and there was no thrust left to brake or climb | Control values halved, and the drones may lean 45° instead of 35° to brake harder. Motor commands at the limit went from 32 % to 0 %, the trembling from 58 to about 5 degrees per second |
| Drones got stuck **inside a formation** for up to 4 minutes on their way to a new battery. Two landed only by the autopilot's emergency landing | Every neighbour was a moving obstacle, and there was no gap wide enough | New planner for the way through a formation (`crowd.py`): straight up or down, across, and down or up again. Tested with more than 2,500 random cases |
| The leader changed back and forth when the channel was jammed | During the channel hop nobody heard the leader for a moment | No election while the channel is disturbed |
| Near miss of 1.6 m: a drone without radio climbed through the others. Later all drones without radio met at the same height | It climbed and moved at the same time, and everybody used the same escape height of 70 m | It waits, climbs straight up, and only then moves. Six different heights from 70 to 95 m |
| Drones that had come home without contact took off again while they were still jammed | The old order for the swarm still counted | They stay down until they have heard the swarm for 5 s |
| A low formation got stuck between buildings. The first correction then dived at every corner of the route | It did not fit between them. Then the height was planned only up to the next corner | The formation passes over the buildings. The height is planned 60 m ahead, past corners, and kept for at least 8 s |
| Drones that had landed with an empty battery took off again at once. Later they did not return to the formation | The low battery did not count as a reason to stay down, and was not forgotten after the change | Both corrected. Later tested with all 50 drones |
| *Land here* sent a drone 170 m away | Close to the ground, the obstacle map took the ground itself for an obstacle. The search for free ground ended in a far corner | Bare ground is never an obstacle, and the nearest free spot is taken |
| A hovering drone that had been locked out appeared on everybody's map as a 40 m high building, and stayed there | To a lidar a silent drone looks like a wall, and nothing was ever removed from the shared map | Something new must stay in the same place for five pictures. It is removed again after six looks through that place |
| One software error could stop all drones of a process. After the first correction, a drone with a lasting error would have hovered until its battery was nearly empty | An error in one drone's program ended the loop for all. Then the error was caught, but the autopilot still got its heartbeat | Errors stay with their drone. After 2 s of errors its program is switched off, ArduPilot misses the heartbeat and flies home |
| Windows asked for firewall permission again and again | Each autopilot opened network ports nobody needed and started from its own path | Those ports are switched off, and all start from the same program file |
| The RTX 3060 was idle | Windows gave the browser and Gazebo the graphics unit of the processor | Both now ask for the fast one |
| On an empty copy the set-up did not find Python, although it was installed | The question for the version number came back empty | Search rewritten and tested again on an empty copy |
| Reports of a drone that had been cut off appeared twice in the log, or in the wrong order | The time of arrival was used | The time of the event is used |

### 4.4 Computer security of this project

The control page answers only to programs on the same computer. Commands from other web pages are refused. The keys of the drones are made new at every start and never leave the folder `sitl\run`. They are not part of this repository.

---

## 5. Tests and results

### 5.1 How it was tested

* **109 automatic tests** of the calculations: encryption, routes, auction, avoidance, formations, planning, and the decisions of a single drone. They run in about 35 seconds without any autopilot.
* **Live flights** with real autopilot programs. A referee in the simulated world measures the true distance between all drones ten times a second. The drones do not know these values.
  A **near miss** is less than 2.0 m between the centres of two drones, a **collision** less than 0.7 m. The drones themselves aim for 4 m.
* **The control page** was operated by a program that clicked every button and checked the effect.
* **Installation** on an empty copy of the project, up to five drones in formation.

All results below are from 29 December 2026. After most of these flights one thing was added: a drone whose program keeps failing is handed over to its autopilot. It was tested in a flight of its own (last line of the table in 5.3), and the complete demo with 50 drones was flown again with the published version. The laptop: AMD Ryzen 7 5800H, 16 GB memory, NVIDIA RTX 3060 Laptop, Windows 11.

### 5.2 Fifty drones

| Test | Result |
|---|---|
| Start | All ready after 48 s |
| Take-off | All 50 in the air 13 s after the order |
| **Complete demo**, flown twice (335 and 364 s), the second time with the published version: four formations, leader lost, survey of 320 × 220 m, three more drones lost, unknown obstacle, relay lost, jammer, intruder | **0 near misses and 0 collisions** both times. Closest pair 2.82 and 2.99 m. Survey complete after 112 and 137 s. All 46 remaining drones landed on their own pads, the second time at most 7 cm off |
| New leader | 5 s after the motors of the old one were cut |
| Jammed channel | Whole swarm on another channel 1 to 2 s after the jammer was switched on |
| **Everybody changes the battery** out of a dense grid (7 m), ten drones every 20 s | 50 of 50 landed, the slowest after 41 s. 50 of 50 back in place, the slowest after 87 s. Lowest battery 16 %, closest pair 4.30 m, **0 near misses** |
| Load of the laptop with all 50 flying | 28 % of the processor, counting everything that was running. All autopilots together 0.8 threads and 340 MB, all other programs of the swarm 1.1 threads and 330 MB |
| Software errors, late control loops | 0 and 0 |

### 5.3 Twenty drones, special cases

| Test | Result |
|---|---|
| **Survey with changes on the way** (110 s): no-fly zone and an extra point added, leader and a second drone lost, both replaced, an unknown obstacle set up and removed again | Nobody entered the no-fly zone. The extra point was visited. New leader after 5 s. The obstacle was on the shared map after 1 s, and off it again after it was removed. 38 of 41 tasks done by then. Closest pair 4.06 m |
| Grid, ordered to fly 14 m high between the buildings | It did not fit, so it passed over them, up to 55 m high. Closest wall 3.6 m, closest pair 4.01 m |
| V formation, same order | The same, up to 75 m high. Closest wall 5.6 m, closest pair 3.57 m |
| Wind of 12 m/s from one second to the next, grid with 7 m | Pushed 3.0 m off their places on average, 4.5 m at most, then back to 0.4 m. Closest pair 5.05 m |
| Jammer on the channel in use | Whole swarm on another channel after 2.6 s |
| Intruder sending for 12 s | Refused: 1,447 forged messages, 800 repeated ones, 630 wrong certificates. No drone lost contact |
| Jammer on all channels, 14 dBm, beside the formation | The swarm stayed connected |
| Jammer on all channels at the ground station (contact lost for 150 s) | The formation waited in its place. After 120 s it flew home. 20 of 20 on their own pads |
| Jammer on all channels, 50 dBm: **no drone hears any other** | Every drone waited, climbed to its own height and flew home alone. 20 of 20 on their own pads after 99 s. Closest pair 4.6 m |
| Jammer on all channels, 26 dBm, in the middle of the formation for 55 s | Only the ground station was cut off. The drones, 7 m apart, still heard each other and kept the formation. Everybody in contact again within 6 s after the jammer was switched off |
| Lasting error in the onboard program of one drone (five drones) | Program switched off after 2 s. ArduPilot flew the drone home, down on its own pad after 64 s. The others closed the gap. Closest pair 4.8 m |

**Battery changes in other formations** (four drones every 20 s):

| Formation | Landed | Slowest landing | Back in place | Slowest return | Lowest battery | Closest pair |
|---|---|---|---|---|---|---|
| Grid over the pads, 40 m high | 20 of 20 | 30 s | 20 of 20 | 74 s | 17 % | 4.84 m |
| Wedge 134 m away, 40 m high | 20 of 20 | 54 s | 20 of 20 | 122 s | 14 % | 4.66 m |
| Sphere over the pads, 40 m high | 20 of 20 | 38 s | 20 of 20 | 94 s | 16 % | 4.64 m |
| Circle 134 m away, 24 m high | 20 of 20 | 62 s | 20 of 20 | 118 s | 14 % | 4.38 m |

No near misses and no collisions in any test of this chapter. In the version before the new way through formations, two of 20 drones were stuck for about 240 seconds in the same kind of test.

### 5.4 Other measurements

| What | Result |
|---|---|
| Control page: every button, narrow and wide windows, error messages of the browser | Everything worked, no errors |
| Installation on an empty copy | Under two minutes, then five drones flew a circle |
| Gazebo with 50 drones, measured twice, the second time with the published version | 33 and 45 position updates per second. The picture is within 9 and 21 cm of the true positions. Graphics card 26 and 29 % busy. Gazebo needs about 0.9 GB of memory |

**Not tested:** other computers, Windows 10, more than 50 drones, flights over many hours. The Gazebo installation was not repeated on an empty copy. Only its fixed list of packages and the checksum of the installer were checked.

---

## 6. Technical reference

Everything here describes the code in this repository. Values marked *(toml)* are set in `config/swarm.toml` and can be changed there.

### 6.1 Files

| File | Lines | What is in it |
|---|---|---|
| `start.bat`, `setup.ps1` | 113 | Start and installation |
| `config/swarm.toml` | 73 | All settings, with comments |
| `config/scene.json` | 45 | Buildings, masts, hidden obstacles and targets of the test site |
| `sitl/params/swarm.parm` | 84 | ArduPilot parameters of every drone |
| `sitl/ardupilot.sha256` | 11 | The ArduPilot files to download, with checksums |
| `swarm/launch.py` | 205 | Starts and ends all programs |
| `swarm/worker.py` | 187 | Process that hosts 12 or 13 onboard programs |
| **`swarm/agent.py`** | 965 | **The onboard program of one drone** |
| `swarm/fc.py` | 143 | Connection to the autopilot (MAVLink) |
| `swarm/autonomy/planner.py` | 263 | Obstacle map, path planning, division of an area into tasks |
| `swarm/autonomy/cbba.py` | 334 | Auction |
| `swarm/autonomy/formation.py` | 135 | Shapes and assignment of places |
| `swarm/autonomy/orca.py` | 157 | Collision avoidance |
| `swarm/autonomy/crowd.py` | 113 | Way through a formation |
| `swarm/mesh/node.py` | 477 | Network: beacons, orders, joining, channel changes |
| `swarm/mesh/routing.py` | 78 | Routes |
| `swarm/mesh/security.py` | 248 | Keys, certificates, encryption |
| `swarm/gcs.py` | 445 | Ground station and web server |
| `swarm/demo.py` | 147 | The demo |
| `swarm/sim/world.py`, `sensors.py`, `scene.py` | 485 | The simulated world. **Only this part disappears on real drones** |
| `gazebo/view.py` | 307 | Gazebo view |
| `web/` | 1061 | Control page (without the bundled library three.js and font B612) |
| `tests/` | 854 | 109 tests |

### 6.2 Programs and ports

One start makes 50 autopilots, 4 worker processes, the simulated world, the ground station and the launcher. They are tied together, so all of them end with the launcher.

All network traffic stays inside the computer (`127.0.0.1`). Only Gazebo is different, see [chapter 7](#7-limits). With `--instance N`, 1000 · N is added to every port, for the web page only N.

| Port | Between |
|---|---|
| UDP 14600 + drone number | Autopilot and its onboard program (MAVLink) |
| UDP 15000 | Simulated radio |
| UDP 15001 | Failure switches (JSON) |
| UDP 15002 | Launcher (restart a drone, open Gazebo, quit) |
| UDP 15099 | Radio of the ground station |
| UDP 15100 + k | Radios of worker process k |
| TCP 8088 *(toml)* | Control page |

Each autopilot is started like this:

```text
ArduCopter.elf --model x --speedup 1 --defaults swarm.parm -I{n-1} --sysid {n} --home {lat},{lon},584,0
               --serial0 udpclient:127.0.0.1:{14600+n} --rc-in-port 0
```

The simulated truth is in the shared memory `swarm_truth`: 64 rows × 16 numbers (x, y, z, vx, vy, vz, heading, time, armed, radio on, battery, dead, channel, member of the network, roll, pitch). Only the simulated sensors, the simulated radio, the referee and the views read it. An onboard program gets nothing but the pictures of its own sensors.

Files of a run are in `sitl/run/`: keys, one folder per drone, `*.log`, `worker_k.json` (load, late loops, errors).

### 6.3 Coordinates, time, names

* **Position:** metres east (x), north (y) and up (z) from the middle of the pads. Heading in degrees, 0 = north, clockwise.
* **Time:** seconds since the start, the same in all programs. On real drones GPS time takes its place.
* **Names:** drones are D01 to D50, the ground station is node 0.

### 6.4 Autopilot connection (`fc.py`)

The onboard program is MAVLink system 250, component 191.

| Direction | Messages |
|---|---|
| From ArduPilot | HEARTBEAT, GLOBAL_POSITION_INT (10 per second), ATTITUDE (2), SYS_STATUS (1), EXTENDED_SYS_STATE (2), GPS_RAW_INT (0.5), SIM_STATE (5, simulation only) |
| To ArduPilot | HEARTBEAT (1 per second), SET_MESSAGE_INTERVAL, mode change (GUIDED, LAND), arm and disarm, NAV_TAKEOFF, **SET_POSITION_TARGET_LOCAL_NED** with speed and heading (10 per second) |
| Simulator only | Battery reset (command 42651), PARAM_SET for failures and wind |

Safety functions inside ArduPilot, set in `swarm.parm`:

| Event | Reaction |
|---|---|
| No speed command for 1.5 s | Stop and hold (`GUID_TIMEOUT`) |
| No heartbeat from the onboard program for 5 s | Return at 60 m height (`FS_GCS_*`) |
| Above 120 m or farther than 1,500 m | Return (`FENCE_*`) |
| Battery at 10 % | Land on the spot (`BATT_CRT_MAH`, `BATT_FS_CRT_ACT`) |

### 6.5 Onboard program (`agent.py`)

**Rates:** main loop 10 per second, lidar 5, camera 2 while surveying, auction messages about 2, beacon 5, report to the ground 1.

**States:**

| State | Meaning |
|---|---|
| boot, init, ready | Autopilot starting, checking its sensors, ready |
| arming, takeoff | Motors start. The autopilot climbs to 12 m, the onboard program takes over at 7 m |
| hold, standby | Hovering. Standby = waiting for work, 26 m above the survey height |
| formation | In its place or on the way to it |
| transit, task, relay | Flying to a task, working on it, holding a relay post |
| return, landing | Flying home, coming down |
| lost_link | Hears nobody |
| fault | Tumbling, or autopilot silent |

**Order of the rules** (`decide`): 1. battery limit, 2. ground station silent for 120 s, 3. landing already begun, 4. nobody heard for 4 s, 5. order for this drone, 6. order for the swarm.

| Rule | Details |
|---|---|
| Battery limit | 22 % + 0.02 % per metre from home + 0 to 24 %, different for every drone, so that they do not all leave at once |
| Way home | Height 24, 30, 36 or 42 m depending on the number. Below 4 m over the pad the autopilot lands |
| New battery | After 20 s on the pad *(toml)*, simulated. Then back to work |
| Lost link | Hover until 12 s → straight up to 70 + 5 · (number mod 6) m → until 32 s to where the others were (not if jammed) → home |
| After landing without contact | Stay down until the swarm has been heard for 5 s |
| Take-off | Rows 0.35 s apart, needs at least 40 % battery and 15 % more than the battery limit |
| Software error | Caught and written to the log, for this drone only. The next step follows 0.1 s later. After 20 errors in a row the program of this drone is switched off, and ArduPilot flies home without it |

**Obstacles seen by the lidar.** Points that fit neither the map nor a drone known by radio are *new*. If they stay in the same 5 × 5 m cell for five pictures, the cell goes on the shared map. It is cleared after six pictures that look through it. Small new things that move are followed with a filter and avoided.

### 6.6 Collision avoidance (`orca.py`, `Agent.avoid`)

For every drone nearby, ORCA gives a half-plane of allowed velocities. The command is replaced by the nearest allowed one. If there is none, the least bad one is used, and limits from obstacles go before limits from drones.

| Value | Setting |
|---|---|
| Protected radius | 2 m per drone *(toml)*, so 4 m between two, plus 0.6 m per second of data age (at most 1.5 m) |
| Looks ahead | 3.5 s *(toml)* |
| Drones considered | The 10 nearest within 35 m whose height comes within 4.5 m in the next 3 s |
| Share of the evasion | Half each. All of it if the other cannot react (lost link, fault, landing, just taking off, silent) |
| Obstacles | Distance 4 m. Approach speed at most min(gap / 1.6, 0.8 · √(2 · 3.5 · gap)). Backs away at up to 2 m/s if too close |
| No-fly zones | Like walls of any height, distance 3 m |
| Straight above or below another drone | No further climb or descent towards it |

### 6.7 Way through a formation (`crowd.py`)

A drone that has to pass others that keep their place gets a sequence of points: vertical out of its place, across at a free height, vertical into the new place. Limits: 4.6 m to the side, 4.8 m for a vertical column, 5.2 m between heights when passing over, 7.2 m above or below a whole stack. Heights from 6 to 110 m in steps of 2 m are tried.

### 6.8 Planning (`planner.py`)

* **Obstacle map:** cells of 5 × 5 m with a height. Known obstacles from the scene file, plus cells found by the lidars. Each cell has a version number, so that all maps become equal in the end.
* **Path:** A* with weight 1.1 on this grid, obstacles enlarged by 5.5 m, 4 m clearance above roofs. The path is then shortened wherever the straight line is free.
* **Survey:** cells of about 30 × 30 m, or larger ones if there would be more than 140. Each has lanes 10 m apart.
* **Relays:** one post for every 150 m between ground station and area *(toml)*, two drones side by side 24 m apart *(toml: `relay_redundancy`)*, 20 m above the survey height.

### 6.9 Auction (`cbba.py`)

CBBA with partial replanning. Each drone holds up to 3 tasks (one more if urgent).

| Task | Value |
|---|---|
| Survey cell | 100 |
| Point added by the operator | 250 |
| Inspect a target | 300 |
| Relay post | 900 |

The bid is the value multiplied by 0.985 for every second until arrival, at 6 m/s, minus what the detour costs the tasks that the drone already has. An existing winner is only replaced by a bid that is 1.3 times higher. A task that has been started cannot be taken away. A message holds the winner and the bid for every task, and how fresh the sender's knowledge about each drone is: 758 bytes for 86 tasks, sent about twice a second.

The start proposal (`seed`) is calculated by every drone from the same list of positions in the order, so all proposals are the same and nothing has to be sent.

### 6.10 Formations and leader (`formation.py`, `Agent.lead`)

* **Shapes:** grid, line, vee, wedge, circle, star, cross, sphere. Smallest distance between places 5 m, sphere 7 m.
* **Places:** Hungarian algorithm on squared distances (as in CAPT).
* **Change of shape:** every drone glides along a smooth curve. Duration = longest way / 4.5 m/s, between 3 and 40 s.
* **Election:** the healthy drone with the lowest number, after 2 s without news from the leader *(toml)*. Not while the channel is disturbed. If two leaders meet, the higher term wins, then the lower number.
* **Gap:** closed after 0.4 s. New drones are included after 1.5 s. For a battery change the place is kept for 240 s.
* **Route:** the middle moves when 85 % of the drones are within 5 m of their places. A turn of more than 25° gives new places.
* **Height:** looks 60 m ahead. If more than one place in ten would be blocked, the whole formation climbs, up to 100 m.

### 6.11 Mesh network (`mesh/`)

**Frame:** 11-byte header (type, sender, key number, time in µs as counter), then the content, encrypted with ChaCha20-Poly1305, with a 16-byte check value that also covers the header.

| Type | Content | Protection |
|---|---|---|
| 0 HELLO | Wish to join, with certificate (210 bytes) | Signed |
| 1 KEYWRAP | Network key for one drone (207 bytes) | Certificate of the sender. Encrypted with a key that only these two nodes can calculate |
| 2 BEACON | State and news, 5 per second (155 to 1,452 bytes) | Network key |
| 3 UNICAST | Message for one node, forwarded by others | Network key |
| 4 ORDER | Order that was asked for again | Network key + signature of the ground station |
| 5 APP | Auction | Network key |
| 6 CALL | "We are on channel n" on the other channels | Network key |

**Beacon content:** own state (42 bytes: position, speed, heading, battery, state, flags, task, place, newest order number, channel, and how well it hears each node), the leader's announcement, a planned channel change, news of the obstacle map, the routing table (every second beacon), up to 26 newest states of others (every second beacon).

**Routes:** distance vector with the rules of Babel (RFC 8966). The cost of a link is the expected number of transmissions (ETX) in both directions. A route is only changed if the new one is at least 12 % better. A neighbour counts as gone after 1.2 s *(toml)*. Messages live for 14 hops at most.

**Orders:** number, time, JSON, Ed25519 signature (64 bytes). Every beacon carries the number up to which a drone has everything. Whoever is behind gets the missing orders from a neighbour after a random 0.02 to 0.25 s, unless three others were faster. An order for the whole swarm replaces older ones, so a late drone needs only the last ones.

**Joining:** HELLO every 0.3 to 0.5 s. Any member checks the certificate and answers with the network key, wrapped with X25519, HKDF-SHA256 and ChaCha20-Poly1305. At most 40 checks per second.

**Lock-out:** a signed order names the drones and the check value of a new key. Members change after 2.5 s and forget the old key 3 s later. Members that got the order hand the new key to the others, but never to a drone that is locked out.

**Channel change:** noise above −84 dBm for 0.8 s → announcement → change 0.9 s later, for everybody at the same moment. At least 8 s between two changes. The order of the 5 channels comes from a secret 64-step sequence. Whoever missed it searches the channels and is found by CALL messages.

**Reasons for refusing a message** (shown on the page): malformed, revoked, unknown_key, forged, replayed, bad_certificate, unsigned_order, flood.

### 6.12 Simulated world (`sim/`)

| Part | Model |
|---|---|
| Radio | Loss 40 dB at 1 m, exponent 2.6, 10 dBm + 4 dBi, noise −95 dBm, random shadowing 1.5 dB, 16 dB per building (at most 3 counted), half of the messages lost at 5 dB. All *(toml)* |
| Range | Free sight: 95 % of messages arrive at 217 m, 50 % at 289 m. Behind one building 53 and 70 m, behind two 13 and 17 m. Chosen short on purpose, so that relays matter on this site |
| Channel use | 12 Mbit/s and 150 µs per message. If the channel is full, messages are lost |
| Lidar | 180 beams all around, 40 m, 3 cm noise, horizontal plane. Sees drones up to 25 m away and 1.2 m higher or lower |
| Camera | Looks down, half angle 32°, finds a target with 60 % per look, twice a second |
| Referee | True distance of all pairs, 10 times a second. Below 2.0 m = near miss, below 0.7 m = collision, both motors off |
| Failures | Motors off (`SIM_ENGINE_FAIL`), radio off, battery level, jammer (one or all channels), intruder (forged, replayed and falsely certified messages), hidden obstacle, wind |

### 6.13 Ground station interface (`gcs.py`)

| Address | Purpose |
|---|---|
| `GET /` | Control page |
| `WebSocket /ws` | First one message `scene` (site, pads, obstacles), then `state` 5 times per second. Accepts the same commands as below |
| `GET /api/state` | Current state as JSON |
| `POST /api/cmd` | One command as JSON |

Only requests from this computer and from the page itself are accepted.

| Command (`op`) | Fields |
|---|---|
| `takeoff`, `hold`, `return`, `land` | `alt` 8 to 100 (for take-off) |
| `formation` | `shape`, `spacing` 5 to 20, `alt` 12 to 100, `route` [[x, y], …] up to 20 points, `heading`, `speed` 1 to 8, `loop` |
| `survey` | `area` [x0, y0, x1, y1] at least 30 × 30 m, `alt` 15 to 80, `after` `hold` or `return` |
| `plan` | `area`, `alt`. Answers with cells, relays and time, without flying |
| `drone` | `ids`, `cmd` `goto`, `hold`, `return`, `land` or `resume`, `x`, `y`, `alt` |
| `task` | `x`, `y`: extra point during a survey |
| `zone`, `zone_clear` | `rect` [x0, y0, x1, y1] |
| `revoke` | `ids` to lock out |
| `sim` | `cmd` with `op`: `kill`, `radio` (`on`), `battery` (`pct`), `jam` (`x`, `y`, `wide`, `dbm`), `jam_clear`, `obstacle` (`x`, `y`, `r`, `h`), `obstacle_clear`, `rogue` (`x`, `y`, `on`), `wind` (`speed`), `restart`, `reset_stats`, and `ids` where drones are meant |
| `demo` | `on` |
| `gazebo`, `quit` | Open the 3D view, end everything |

Example in PowerShell:

```powershell
$order = '{"op":"formation","shape":"circle","spacing":8,"alt":40,"route":[[200,-100]]}'
Invoke-RestMethod -Method Post -ContentType application/json -Body $order http://localhost:8088/api/cmd
```

**Fields of `state`:** `t`; `drones` with `id`, `known`, `age`, `lost`, `x`, `y`, `z`, `vx`, `vy`, `vz`, `hdg`, `batt`, `mode`, `armed`, `air`, `avoid`, `jam`, `task`, `slot`, `ack`, `hops`, `via` (route), `pdr` (share of reports that arrived), `volt`, `amp`, `sat`, `near`, `obst`, `nb`, `path`, `swap`, `fault`, `revoked`; `links`; `leader`, `term`; `goal`, `acked`; `formation`; `mission` with all tasks and winners; `zones`; `cells` (found obstacles); `net` with `reach`, `channel`, `epoch`, `rejected`, `links`, `noise`; `world` (referee, jammers, wrecks); `events`; `truth`; `demo`.

### 6.14 Control page (`web/`)

Plain HTML, CSS and JavaScript, no build step. The map is drawn with three.js, which is included in the folder, so the page works without internet. `window.swarm` in the browser console gives access to the state for own experiments.

Colours: dark = idle or in formation, blue = on a task, magenta = relay, amber = coming home, red cross = no contact.

### 6.15 Gazebo view (`gazebo/view.py`)

Gazebo Jetty (gz-sim 10), installed inside the project folder with the package manager Pixi. The bridge sends the positions of all drones 30 times per second to `/world/swarm/set_pose_vector` and copies new obstacles every 1.5 s. The models are drawn four times larger than life, otherwise they would be hard to see. Closing the window ends only the view.

### 6.16 How to change things

| You want | Do this |
|---|---|
| More or fewer drones | `drones` in `swarm.toml`, or `--drones` |
| Another site | `lat`, `lon`, `alt`, `bounds` in `swarm.toml`, obstacles in `scene.json` |
| More distance between drones | `radius` in `[safety]` |
| Another radio range | `[radio]` in `swarm.toml` |
| A new formation | Add it to `slots()` and `SHAPES` in `formation.py`. The button appears by itself |
| A new order | `Station.command` in `gcs.py` (create), `on_order` and `decide` in `agent.py` (react), a button on the page |
| A new failure test | `World.control` in `world.py`, `TESTS` in `web/app.js` |
| Real autopilots | `swarm/fc.py` with a serial connection instead of UDP. See "What replaces what in the software" in [HARDWARE.md](HARDWARE.md) |

Run the tests after every change:

```powershell
.venv\Scripts\python.exe -m pytest tests
```

---

## 7. Limits

This is a simulation. It shows that the software works together, with real autopilot code and real messages. It does not prove that 50 real drones would fly safely. Please read this list before planning anything with real hardware.

**What the simulation leaves out**

* **Radio.** The model has distance, walls, noise and a full channel, but no reflections, no drones shadowing each other, no other Wi-Fi networks. The radio is the greatest uncertainty of a real swarm. Test 50 radios on the ground first.
* **Sensors.** Lidar and camera are ideal pictures with some noise. There is no rain, no dust, no glass, no thin wires. The simulated lidar sees only one horizontal plane, so something above or below that plane is not noticed.
* **Position.** GPS is good all the time. Between real buildings it is not. RTK GPS and a height sensor are in the hardware list for that reason.
* **Air.** Drones do not feel the downwash of a drone above them. The rules keep them from hovering directly above each other at small distances, but the necessary distance has to be measured.
* **Site.** One test site with 37 obstacles on flat ground.

**What the software does not do**

* **A stolen drone, before it is locked out,** knows the network key. It could send false states for others. It could never give orders, because it does not have the ground station's key.
* **Heavy jamming on all channels** cannot be defeated by software. The drones then come home by themselves.
* **GPS spoofing** is not detected.
* **A formation that flies far away** does not leave relays behind. Out of radio range the drones go on with their order. After 120 seconds without the ground station they come home. Surveys do place relays.
* **After radio contact returns,** a drone on its pad takes off again by itself if the order for the swarm is still active. This is useful in a simulation. On a real field a person should have to release it.
* **Targets** are found by a simulated detector. Real ones need a trained recognition program for the camera.
* **Moving obstacles** such as birds are avoided within lidar range, but manned aircraft are not. That needs an ADS-B receiver and a person watching.

**About Gazebo**

* It shows the flight. It does not calculate it (see [3.9](#39-gazebo)).
* While it is open, two of its network ports (UDP 10317 and 10318) are visible to the local network. Everything else stays inside the computer.

**Before the first real flight:** start with three drones, net or cage, a safety pilot for each drone, and permission from the aviation authority. The steps are in [HARDWARE.md](HARDWARE.md).

---

## 8. Sources and licences

### Programs used

| Program | Used for | Licence |
|---|---|---|
| [ArduPilot](https://github.com/ArduPilot/ardupilot) Copter 4.7.4-beta1 | Autopilot and flight physics | GPL-3.0 |
| [pymavlink](https://github.com/ArduPilot/pymavlink) | Messages to the autopilot | LGPL-3.0 |
| [Gazebo Jetty](https://gazebosim.org/docs/all/install_windows/) | 3D view | Apache-2.0 |
| [Pixi](https://github.com/prefix-dev/pixi) | Installs Gazebo | BSD-3-Clause |
| [three.js](https://github.com/mrdoob/three.js) | Map on the control page | MIT (in `web/vendor`) |
| [B612](https://github.com/polarsys/b612) | Font, made for aircraft displays | OFL-1.1 (in `web/fonts`) |
| [NumPy](https://numpy.org), [cryptography](https://cryptography.io), [aiohttp](https://docs.aiohttp.org), [pytest](https://pytest.org) | Calculation, encryption, web server, tests | BSD-3-Clause; Apache-2.0 or BSD-3-Clause; Apache-2.0 and MIT; MIT |

ArduPilot, Gazebo and the Python packages are not part of this repository. The set-up downloads them from their makers.

### Papers and standards behind the methods

| Method | Source |
|---|---|
| Auction (CBBA) | Choi, Brunet, How: *Consensus-Based Decentralized Auctions for Robust Task Allocation*, 2009, [MIT](http://hdl.handle.net/1721.1/52330) |
| Changes during a mission (CBBA-PR) | Buckman, Choi, How: *Partial Replanning for Decentralized Dynamic Task Allocation*, 2019, [arXiv 1806.04836](https://arxiv.org/abs/1806.04836) |
| Start proposal from known positions | Johnson, Choi, How: *Hybrid Information and Plan Consensus in Distributed Task Allocation*, 2013. Luke Johnson's thesis: [MIT](https://dspace.mit.edu/handle/1721.1/105606) |
| Collision avoidance (ORCA) | van den Berg, Guy, Lin, Manocha: *Reciprocal n-Body Collision Avoidance*, [project page](https://gamma.cs.unc.edu/ORCA/), [RVO2 library](https://gamma.cs.unc.edu/RVO2/), [Python version](https://github.com/snape/rvo2) |
| Assignment of places (CAPT) | Turpin, Michael, Kumar: *CAPT: Concurrent Assignment and Planning of Trajectories for Multiple Robots*, 2014, [CMU](https://ri.cmu.edu/publications/capt-concurrent-assignment-and-planning-of-trajectories-for-multiple-robots) |
| Routes in the mesh | *The Babel Routing Protocol*, [RFC 8966](https://www.rfc-editor.org/rfc/rfc8966.html) |

### Projects and papers looked at for ideas

* [Vásárhelyi et al. 2018](https://hal.elte.hu/drones/scirob2018.html): 30 real drones flying as a flock between obstacles.
* Zhou et al. 2022, *Swarm of micro flying robots in the wild* ([DOI 10.1126/scirobotics.abm5954](https://doi.org/10.1126/scirobotics.abm5954)), and [EGO-Swarm](https://github.com/ZJU-FAST-Lab/ego-planner-swarm): planning on board in a forest.
* [STAR](https://arxiv.org/abs/2406.16671): low-cost swarm research with palm-sized real drones.
* [aerial-autonomy-stack](https://arxiv.org/abs/2602.07264): framework to simulate drones and bring the same software onto real ones, independent of the autopilot.
* [ap-swarm-launcher](https://github.com/skybrush-io/ap-swarm-launcher) and the [ArduPilot forum](https://discuss.ardupilot.org/t/reduce-cpu-usage-for-multiple-sitl-instances/65285): many ArduPilot simulators on one computer.
* ArduPilot documentation on [guided mode](https://ardupilot.org/dev/docs/copter-commands-in-guided-mode.html) and [object avoidance](https://ardupilot.org/copter/docs/common-simple-object-avoidance.html).
* [Gazebo packages on conda-forge](https://discourse.openrobotics.org/t/gazebo-jetty-conda-forge-packages-are-available/50596).

The code in this repository was written for this project, following the papers. One file stays close to existing code: the calculation in `swarm/autonomy/orca.py` follows the authors' RVO2 library (University of North Carolina at Chapel Hill, Apache-2.0).

The owner of this repository has not chosen a licence for the project's own code yet. Without one, others may look at it but not reuse it.
