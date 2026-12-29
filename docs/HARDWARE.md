# Hardware for flying the swarm for real

Everything needed to build the 50-drone swarm of this project: one drone, the ground station, and what else has to be on the field.

**How to read the prices.** They are US shop prices without tax and shipping, looked up in December 2026. Prices with a link come from the linked page (some only from the excerpt a search engine showed of it). Prices marked *(est.)* are rough estimates for small parts that were not looked up. Shops run out of stock and prices move, so treat the totals as an order of magnitude, not as a quote.

**Do not buy 50 at once.** Build three drones, prove every step in [chapter 7](#7-from-the-simulation-to-50-real-drones), then ten, then the rest. Almost everybody changes a part after the first three.

## 1. The short list

| | On each drone | On the ground |
|---|---|---|
| Flying | Frame with motors, speed controllers, propellers; flight controller with power module; battery | Spare batteries, chargers, power supply, landing pads |
| Position | RTK GPS with compass; height sensor | RTK base station on a tripod |
| Thinking | Companion computer with AI accelerator | Laptop and a second laptop as backup |
| Seeing | 360° lidar; downward camera | – |
| Talking | Mesh radio with two antennas | Two mesh radios with better antennas on a mast |
| Safety | Receiver for the safety pilot; Remote ID; flashing light | Remote controls for safety pilots; receiver for crewed aircraft (ADS-B); wind meter; fire protection |

## 2. One drone in detail

| # | Part | What it does here | Recommendation | Weight | Price |
|---|---|---|---|---|---|
| 1 | Airframe, 4 motors, 4 speed controllers, power board, propellers | Carries everything; 650 mm, up to 6.3 kg take-off weight | [Holybro X650 ARF kit](https://holybro.com/products/x650-kits). [Data sheet](https://docs.holybro.com/drone-development-kit/x650-development-kit/overview) | 2,000 g with #2 | $699 |
| 2 | Flight controller with power module | Runs ArduPilot, the same firmware as in the simulation; three motion sensors, two barometers | [Pixhawk 6X set with PM02D](https://holybro.com/products/pixhawk-6x) (needs ArduPilot 4.5 or newer) | in #1 | $389–423 |
| 3 | RTK GPS with compass | Position to about 1 cm with corrections, 1.5 m without. At 7 m between drones, plain GPS is not good enough | [DroneCAN H-RTK F9P Helical](https://holybro.com/products/dronecan-h-rtk-f9p-helical) | 61 g | $219 |
| 4 | Companion computer | Runs one `Agent` of this project: mesh, planning, task auction, formation, collision avoidance | Raspberry Pi 5, 8 GB, with active cooler and a 64 GB industrial card | 80 g *(est.)* | [about $175](https://bgr.com/2150106/raspberry-pi-cost-ram-crisis/) + $35 *(est.)* |
| 5 | AI accelerator | Finds targets in the camera picture in real time | [Raspberry Pi AI HAT+, 13 TOPS](https://www.raspberrypi.com/products/ai-hat/) | 30 g *(est.)* | [$70](https://www.sparkfun.com/raspberry-pi-ai-hat-13-tops.html) |
| 6 | Lidar, all around | Sees buildings, trees, cranes and drones whose radio is dead. 40 m range as in the simulation, 25 m for something as small as a drone. Measure this with the real sensor: the speed without radio (`home_speed`) depends on it | [Livox Mid-360](https://www.livoxtech.com/mid-360/specs), 6.5 W. It sees from 7° below to 52° above the horizon, so mount it upside down under the drone | 265 g | $979, [reported in September 2026](https://dronexl.co/2026/09/21/livox-mid-360l-lidar-half-point-rate-robots/); ask a dealer |
| 7 | Camera, looking down | Pictures for the survey, target detection | [Raspberry Pi Global Shutter Camera](https://www.raspberrypi.com/products/raspberry-pi-global-shutter-camera/) with a 6 mm lens | 90 g *(est.)* | [$50–64](https://www.sparkfun.com/raspberry-pi-global-shutter-camera.html) + $30 *(est.)* |
| 8 | Height sensor, looking down | True height above ground for landing and low flight; the barometer drifts by metres | [Benewake TF02-Pro](https://www.robotshop.com/products/benewake-tf02-pro-lidar-led-rangefinder-ip65-40m), 40 m, IP65. [Types ArduPilot supports](https://ardupilot.org/copter/docs/common-rangefinder-landingpage.html) | 50 g | about $92 |
| 9 | Mesh radio with 2 antennas | Drone to drone and to the ground | [Microhard pMDDL2450](https://www.microhardcorp.com/pMDDL2450.php), 1 W, 2×2 MIMO, up to 25 Mbit/s. **Read [chapter 5](#5-the-radio-the-one-part-to-test-first) before ordering** | 90 g with board, box and antennas *(est.)* | [$450](https://www.modalai.com/products/oem-m0048-4-1) + $60 *(est.)* |
| 10 | Network adapter | The lidar and the radio both use Ethernet, the Raspberry Pi has one port | Small 5-port switch board or USB adapter | 20 g *(est.)* | $25 *(est.)* |
| 11 | Voltage converters | 5 V at 8 A for computer and radio, 12 V for the lidar | Two filtered converters for 6-cell batteries | 40 g *(est.)* | $35 *(est.)* |
| 12 | Safety pilot receiver | Independent of the mesh and of the companion computer: a person can always take over | [ExpressLRS RP3](https://radiomasterrc.com/products/rp3-expresslrs-2-4ghz-nano-receiver). If the mesh is on 2.4 GHz, take the 868/915 MHz version | 5 g | $20 |
| 13 | Remote ID | Broadcasts identity and position; required in many countries | [Overview of modules](https://pilotinstitute.com/remote-id-modules/), e.g. Holybro or Dronetag | 2–28 g | $20–60 |
| 14 | Flashing light | Visible in twilight, helps observers to count drones | Any 3-mile strobe | 15 g *(est.)* | $25 *(est.)* |
| 15 | Mounts, cables, dampers, plugs | – | 3-D printed or carbon plates | 200 g *(est.)* | $60 *(est.)* |
| 16 | Flight battery | 6 cells, 10 Ah, 222 Wh | Tattu 6S 10 Ah or similar with XT60 plug | 1,200–1,350 g | about $250 |

| Sum | |
|---|---|
| Weight ready to fly | about **4.3 kg** (limit 6.3 kg, so 2 kg to spare) |
| Price of one drone with one battery | about **$3,700** |
| Flight time | about **15 minutes** of hover down to 20 % battery (calculated, see below) |

*Flight time.* The maker gives 30 minutes of hover with a 10 Ah battery and nothing else on board, at 3.2 kg, but not how empty the battery was afterwards. That makes 390 to 440 W. Power grows with weight to the power of 1.5: at 4.3 kg it is 610 to 690 W, plus 25 W for lidar, computer and radio. 80 % of 222 Wh then lasts 15 to 17 minutes, less in wind. The simulated drones hover for about 16 minutes until empty, so what you see in the simulation is close to what you can plan with. Measure it on the first drone.

### Cheaper and simpler choices

| Instead of | You could take | Saves | What you give up |
|---|---|---|---|
| ARF kit + Pixhawk 6X set | [X650 development kit](https://holybro.com/products/x650-development-kit) with Pixhawk 6X, $1,289 | costs $170 more | Nothing; it adds a plain GPS and a telemetry radio. On 29 December 2026 it was in stock while the single Pixhawk sets were not |
| Pixhawk 6X | [Pixhawk 6C set](https://pyrodrone.com/products/holybro-pixhawk-6c-plastic-case-pm06-power-module-m10-gps-flight-controller-set), $246 with a plain GPS | $175 | One motion sensor less, no Ethernet, simpler vibration damping |
| Livox Mid-360 | [Livox Mid-360L](https://openelab.io/products/livox-mid-360l-3d-lidar), 245 g, €739 at one dealer and sold out in December 2026 | about $100–200 | Sees less above and below (44° instead of 59°) |
| Livox Mid-360 | [Slamtec RPLIDAR S3](https://www.slamtec.com/en/s3/spec), 115 g, [$549](https://www.dfrobot.com/product-2732.html) | $430, 150 g | Only one flat slice (that is what the simulation uses), and only 15 m on dark surfaces |
| Microhard radio | Wi-Fi card with RTL8812EU chip and [wfb-ng](https://docs.openipc.org/use-cases/fpv/net-cards/rtl8812au/) | about $400 | Range, robustness, support; more own work. It is the closest match to the simulated radio |
| Raspberry Pi 5 + AI HAT+ | [Jetson Orin Nano Super](https://www.cnx-software.com/2026/07/22/nvidia-increases-the-price-of-jetson-modules-and-devkits-by-up-to-101/), $399 | costs $120 more | Heavier and thirstier, but much stronger for camera work |
| X650 | [Holybro X500 V2](https://docs.holybro.com/drone-development-kit/px4-development-kit-x500v2), about $330 | $370 | Not enough payload and flight time for the lidar. Fine for three practice drones without lidar |

## 3. Ground station

| # | Part | Why | Recommendation | Number | Price together |
|---|---|---|---|---|---|
| 1 | Rugged laptop | Runs the ground station and the control page. The software itself is light: any 8-core computer with 16 GB is plenty. Bright screen for sunlight | [Dell Pro Rugged 14](https://www.dell.com/en-us/shop/dell-laptops/dell-pro-rugged-14-laptop/spd/dell-pro-rb14250-rugged-laptop) or Getac S510 | 1 | $2,000–3,000 |
| 2 | Second laptop | Ready with the same mission keys. If the first one dies the drones carry on and wait for it | Any decent laptop | 1 | $1,000 *(est.)* |
| 3 | Mesh radio for the ground, in a housing | Node 0 of the mesh | Same type as on the drones, for Microhard the pMDDL2450-ENC | 2 (one spare) | $1,400 *(est.)* |
| 4 | Antennas and cable | One 5–6 dBi antenna for all directions, one directed antenna for long sites | – | 1 set | $200 *(est.)* |
| 5 | Mast, 5–6 m | Height is the cheapest way to get range. The simulation assumes 6 m | e.g. [6 m field mast](https://www.sotabeams.co.uk/compact-ultra-portable-6-m-19-6-ft-mast/) (£49) or a [6.5 m steel mast](https://aio.lv/en/product--delta-mt-65act--11270837.md) (€184) | 1 | $60–250 |
| 6 | RTK base station and tripod | Sends GPS corrections; they travel to the drones over the mesh. [How ArduPilot takes them](https://ardupilot.org/copter/docs/common-rtk-correction.html) | [Holybro H-RTK F9P Base](https://holybro.com/products/h-rtk-f9p-base) | 1 | $416 + $100 *(est.)* |
| 7 | Remote controls for safety pilots | Work without mesh and computer. Several receivers can listen to one transmitter, which gives an independent "everybody hold" and "everybody land" switch. Test this on the bench first | [RadioMaster Boxer ELRS](https://radiomasterrc.com/collections/all/products/boxer-radio-transparent-version) | 3 | $480 |
| 8 | Receiver for crewed aircraft (ADS-B) | Warns of aeroplanes and helicopters | [uAvionix pingRX Pro](https://uavionix.com/products/pingrx/) | 1 | $349 |
| 9 | Wind meter | The simulated swarm was tested in 12 m/s with gusts. Start real flights below 5 m/s | Hand-held | 1 | $120 *(est.)* |
| 10 | Batteries, sets 2 and 3 | One set flies, one cools or charges, one waits | as on the drone | 100 | $25,000 |
| 11 | Chargers | 13 chargers with 4 channels charge 50 batteries together, in about 2.5 hours from the mains (100 W per battery) | [ToolkitRC Q6AC](https://helidirect.com/products/toolkitrc-q6ac-1000w-4-channel-ac-dc-smart-charger) | 13 | $2,600–3,300 |
| 12 | Power on the field | 13 chargers need about 6 kW: two or three 16 A sockets, or generators. Two of these generators give 5.2 kW, so charging takes a little longer than from the mains. One set of batteries holds 11 kWh | [Honda EU3200i](https://www.sportsmans.com/camping-gear-supplies/safety-survival/portable-generators-accessories/honda-eu3200i-32002600-watts-inverter-generator-49-state/p/1770740), 2.6 kW continuous | 2 | $5,800–6,000 |
| 13 | Battery supply for the ground station | The ground station must survive a generator failure | Power station, about 1 kWh | 1 | $700 *(est.)* |
| 14 | Fire protection | 150 lithium batteries: metal boxes with vents, sand, water, extinguishers, gloves, a place to put a burning battery | – | 1 set | $500 *(est.)* |
| 15 | Landing pads | 50 marked places, 5 m apart, 10 in a row | Weighted mats, 75 cm | 50 | $800 *(est.)* |
| 16 | For the crew | Hand-held radios, vests, barrier tape, cones, first-aid kit | – | 1 set | $500 *(est.)* |
| 17 | Table, tent, screen, network switch, cables | – | – | 1 set | $700 *(est.)* |
| 18 | Spare parts and tools | Propellers (at least 100 pairs), arms, motors, speed controllers, cables | – | – | $8,000 *(est.)* |

## 4. What it costs together

| | |
|---|---|
| 50 drones with one battery each | $185,000 |
| 6 complete spare drones | $22,000 |
| Batteries, sets 2 and 3 | $25,000 |
| Ground station, chargers, power, safety, field equipment | $19,000 |
| Spare parts | $8,000 |
| **Sum** | **about $260,000** before tax, shipping, insurance, permits and people |

With RPLIDAR S3, Pixhawk 6C, Wi-Fi radio and no AI accelerator a drone comes to about $2,650, and the whole swarm to roughly $200,000. The first three drones with a simple ground station: about $14,000.

## 5. The radio: the one part to test first

The mesh in this project does its own routing. Each node sends short broadcasts that only its direct neighbours need to hear, and passes on news in its own next broadcast. So it needs a radio that can **broadcast to the neighbours without repeating the packet through its own mesh**. Many industrial mesh radios repeat every broadcast through all nodes. With 50 nodes that multiplies the traffic and fills the channel.

| Option | Fits because | To check |
|---|---|---|
| Wi-Fi card in broadcast mode, [wfb-ng](https://github.com/svpcom/rtl8812eu) with RTL8812EU | Plain one-hop broadcast with signal strength per packet: exactly what the simulation models | Range with 50 transmitters, driver effort |
| [Microhard pMDDL2450](https://www.microhardcorp.com/brochures/pMDDL2450.Brochure.Rev.1.3.0.pdf) | Small, 1 W, mesh and point-to-multipoint modes | The maker publishes no maximum number of nodes. Ask: 50 nodes, multicast without repeating, noise level and channel change by software |
| [Doodle Labs Mini](https://doodlelabs.com/mini-form-factor-black/) | 34 g, up to 80 Mbit/s, made for drones | Same questions, price on request |

If a radio insists on its own mesh, switch off the routing part of this project (`swarm/mesh/routing.py`) and keep the rest: signed orders, encryption, shared state and self-healing decisions do not depend on it.

**Frequencies.** 2.4 GHz is used by everybody. Find out which bands and how much power are allowed where you fly. The remote control for the safety pilot must be on a different band than the mesh.

**Keys.** The identity key of each drone belongs in a chip it cannot be copied from. The [NXP SE050](https://www.wolfssl.com/?p=38226) can do it (Ed25519, about 0.26 s per signature: enough for joining the network, too slow for every message). The Pixhawk 6X has one on board; on the Raspberry Pi add a small SE050 board.

## 6. How the parts are connected

```
 battery 6S ── PM02D power module ──┬── power board ── 4 speed controllers ── 4 motors
                                    ├── 5 V converter ── Raspberry Pi 5 (+ AI HAT+), mesh radio
                                    └── 12 V converter ── lidar

 Pixhawk 6X   TELEM2 (serial, 921,600 baud) ── Raspberry Pi     MAVLink 2, the same messages as in the simulation
              CAN 1 ── RTK GPS with compass
              GPS 2 or I2C ── height sensor TF02-Pro
              RC IN ── ExpressLRS receiver
              TELEM1 ── Remote ID
              PWM / DShot ── speed controllers

 Raspberry Pi Ethernet ── switch ──┬── lidar
                                   └── mesh radio ── 2 antennas, 20 cm apart, one of them vertical
              CSI ── camera
```

The companion computer can fail, freeze or lose power at any time: ArduPilot then brakes, and flies home by itself after five seconds. That is why the safety pilot's receiver goes to the Pixhawk and not to the Raspberry Pi.

### What replaces what in the software

| In the simulation | On the real drone |
|---|---|
| `swarm/sim/world.py`, the radio channel | Driver of the mesh radio: `send(frame, destination, channel)` out, `on_frame(frame, signal strength, time)` and `on_phy(noise)` in |
| `Lidar.scan()` in `swarm/sim/sensors.py` | Livox driver: take all points within 1.2 m above and below the drone and keep the nearest one in each of 180 directions, five times a second |
| `Camera.look()` | Target detector on the AI accelerator, returns east/north positions |
| UDP link in `swarm/fc.py` | Serial port, same bytes |
| `now()` in `swarm/config.py` | GPS time |
| `swarm/worker.py`, several drones per process | A small start program with one `Agent` per computer |
| `ground_crew()` | People changing batteries |
| `sitl/params/swarm.parm` | Keep the blocks "companion link and fail-safes" and "battery", the latter with values for your battery and with limits by voltage (`BATT_LOW_VOLT`, `BATT_CRT_VOLT`), which the simulation does without. Leave out everything that begins with `SIM_`, go back to a 400 Hz loop and to ArduPilot's own gains, then run AutoTune |

## 7. From the simulation to 50 real drones

1. **Bench, one drone, no propellers.** All sensors alive, computer talks to the Pixhawk, motors turn the right way, every fail-safe triggered once by hand: remote control off, companion unplugged, battery low.
2. **One drone, safety pilot, no swarm software.** Hover, AutoTune, measure flight time and current, test ArduPilot's return and landing.
3. **One drone with the swarm software.** Take-off, go to a point, return, landing on the pad. Then lidar against a wall of cardboard boxes.
4. **Three drones, 15 m apart.** Formation, then slowly closer. Radio off on one drone. Ground station off. Compare the measured distances with the ones the simulation gives.
5. **Radio test on the ground with 50 nodes** in cars or on poles before 50 nodes fly. This is the step most likely to bring surprises.
6. **Ten drones**, all functions, with observers.
7. **Fifty drones**, first only take-off, hold and return.

Two changes to the behaviour are recommended for real flights: let a drone that landed without radio contact stay down until a person releases it, and allow the "launch" only after a second person has confirmed it.

## 8. Permission

Flying several drones with one pilot needs special permission practically everywhere. Rules differ by country and change quickly, so ask your authority early. Three examples, none of them legal advice:

- **USA:** more than one drone per pilot needs a waiver of rule 107.35. In December 2026 the FAA allowed four electricity companies [up to four drones per pilot](https://dronelife.com/2026/12/15/faa-bvlos-waivers-utility-drone-operations/). Rules for flights beyond visual range (Part 108) were [not yet published](https://avweb.com/aviation-news/part-108-clears-white-house-review/) at that time.
- **India:** type certificate, registration and remote pilot certificate under the Drone Rules 2021; there are [exemptions for research and testing](https://www.mondaq.com/india/aviation/1113250/drones-soaring-high-with-the-drone-rules-2021) in green zones on own premises. No clear rule for swarms was found: ask the DGCA.
- **EU:** ["specific" category](https://www.easa.europa.eu/en/the-agency/faqs/specific-category), permission after a risk assessment.

You also need insurance, an agreement with the owner of the land, an observer for every side of the area, and a radio licence if your band or power requires one.
