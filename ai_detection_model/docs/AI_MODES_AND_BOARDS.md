# AI parts, boards, and what the simulation fakes

What runs on which board, what each part does during a rescue mission, and which parts the Gazebo simulation
stands in for. Board assignments are the FYP2 design (report Fig. "AI and mission software"); the code has run
only on the PC in simulation, never on the boards themselves [A].

## 1. The two neural networks (Jetson Nano: they propose, they never drive)

| Network | Input | Output | What it does in the mission |
|---|---|---|---|
| **TravNet** (BEV U-Net, 1.2 M parameters, `train_trav.py`) | both Airy LiDAR clouds | an 8 × 8 m map around the robot, 10 cm cells: **free / crouch / blocked / drop** | Tells the robot where it can drive, where it must crouch, and what to avoid (walls, rubble, holes). Replaces the FYP1 MobileNetV2 driveable / impassable classifier. Also confirms from above that the floor opening is still open before flying down. |
| **PersonNet v4** (SSDLite320-MobileNetV3, `train_survivor.py`) | front RGB camera | boxes around people, with a score | Finds survivors: lying, standing, slumped, partly buried. A box alone never raises an alarm (see confirmation below). |

## 2. The automated algorithms (Raspberry Pi 5: decides)

No neural network, but fully automatic. None of them reads the building plan.

| Part | File | What it does in the mission |
|---|---|---|
| **Scan matching** (localisation) | `localize.py` | Works out where the robot is without GPS: fits each LiDAR scan to the wall map it has built so far, and corrects the wheel odometry. A new floor takes its heading from the outer walls of the floor below. A fit at the edge of the search window is rejected. |
| **Ceiling map / opening finder** | `ceiling.py` | The upper Airy looks at the ceiling. Under a ceiling = inside the building, which becomes the search area; the street never does. A robot-sized hole where beams pass the ceiling = **the opening to the next floor**. |
| **Survivor fusion** | `fusion.py` | Camera box + LiDAR range → survivor position on the map. |
| **Survivor confirmation** | `fusion.py` | Reports someone only after **3 sightings from 2 viewpoints at least 0.5 m apart**, inside the mapped building, with mean score ≥ 0.8. One false alarm never triggers a report. |
| **Survivor belief map** | `policies.py` | Per floor: the chance that an unseen survivor is still in each cell. Every camera frame lowers it where the robot has looked. |
| **AI search** (the "brain") | `policies.py` (`AISearchPolicy`) | Each decision: (1) **VERIFY** an unconfirmed detection from a second angle; (2) **next best view**: go where it expects to see the most per second; (3) **change floor** when the other floor is worth more; (4) **stop** when nothing is worth the time. |
| **Path planner** | `search_env.py` | Paths only through cells known to be traversable, kept the robot's radius away from hazards. Ground it has already driven over stays traversable. |
| **Floor flight + landing choice** | `search_env.py` (`fly`) | Drives under the opening (or to its edge), rises or descends into it, **scans the other floor while hovering**, and lands on the nearest safe patch TravNet shows: at least 1.5 m², within 4 m, and on the upper floor at least 0.6 m from the edge. If there is none, it flies back. |
| **Mode rules** (real v1.6 robot) | `live_transitions.py`, `transitions.py` | v3.1 decision tree on the LiDAR heights ahead: step ≤ 5 cm drive; ≤ 12 cm crawl; low gap → crouch; higher with ≥ 0.8 m clear above → **fly over**, after stopping 0.85 m before it. |
| **Mission report** | `report.py` | INSARAG-style report at the end: V-n by floor, distance from the entry ± 0.8 m, time found, the opening, the area searched. |

## 3. The executors (carry out the decisions; each keeps its own failsafes)

| Board | What it does in the mission | In the simulation |
|---|---|---|
| **ESP32-S3** | servos and wheel motors: drive, crouch, crawl gait, kneel and flip | **not modelled**: the robot is moved along its planned path |
| **Pixhawk 6X (PX4)** | take-off, flight, landing; its IMUs give attitude | **not modelled**: flights are a scripted climb → cross → descend |

## 4. What the simulation fakes or forces

| What | How it is done in the simulation | Why |
|---|---|---|
| Robot motion | kinematic: the robot is placed along its planned path, with odometry noise added (v3.1 values) | no motor / wheel physics in the AI robot |
| Flight | scripted path through the opening to the chosen landing spot | no flight controller in the sim |
| Start | the operator puts the robot just inside the door | TravNet was not trained outdoors |
| AI robot size | 1.04 × 0.68 m box, larger than the real robot | decision 12/12: keep it, no retraining |
| Real v1.6 robot | a separate copy that follows the AI robot's path; every frame is checked against the **true** building shape (0 collisions) | shows the transformations; it is a physics check, not AI |
| Rubble fly-overs of the real robot | 3 of 10 triggered by the live LiDAR rule, 7 by the physics check on contact | the mode rules run alongside the AI and do not steer it |
| Smoke / dust / darkness | only in the fast benchmark (detector at 40 % recall), not in the live Gazebo run | not built into the live mission yet |
| The building plan | used **only** to score the mission at the end | never given to the AI |

## 5. A mission, step by step

| Mission state | What happens | Who does it |
|---|---|---|
| **ENTER** | robot placed inside the door; first scan defines the map | operator (forced) → scan matching |
| **LOOK** | 360° scan: TravNet map, ceiling map, camera frames | Jetson (TravNet, PersonNet) + Pi 5 (maps) |
| **GO** | next best view chosen, path planned through safe cells; drive or crouch | Pi 5 (AI search, planner) → ESP32 (sim: kinematic) |
| on the way | LiDAR heights ahead → drive / crawl / crouch / fly over | Pi 5 mode rules (sim: passive check on the real robot) |
| **VERIFY** | a detection gets a second look from a different angle | Pi 5 (AI search) |
| **CONFIRM** | 3 sightings, 2 viewpoints, score ≥ 0.8 → survivor reported with a position | Pi 5 (fusion) |
| **FLOOR FLIGHT** | opening found from below → fly up, scan while hovering, land on a TravNet-safe spot | Pi 5 decides → Pixhawk (sim: scripted flight) |
| **DONE** | nothing left worth the time → stop, INSARAG report | Pi 5 (AI search, report) |

Final live run (building 137, 13/12/2026): 3 / 3 survivors, 0 false reports, 2 automatic floor changes, search
complete at 527 s; the real robot followed with 0 collisions.
