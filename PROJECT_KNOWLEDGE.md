# Project Knowledge: Multi-Modal Morphobot (BAU · ECE · Final Year Project)

> Paste this file at the start of a new AI session (or keep it as `PROJECT_KNOWLEDGE.md` / `CLAUDE.md` in the project folder) so the assistant knows the project without re-reading old chats.
> Legend: **[R]** = from the FYP1 report · **[D]** = component datasheet / retailer listing · **[CAD]** = from our SolidWorks work · **[A]** = assumption, still to be confirmed.

---

## 1. What the project is

- **Title (FYP1):** a multi-modal morphobot for autonomous terrestrial–aerial obstacle crossing. It is a hybrid robot: a **UGV** (ground rover) by default, and it **transforms into a UAV** (quadcopter) when ground locomotion is not enough (obstacles, gaps, stairs, blocked paths). [R]
- **Team:** Ahmad Hassan, Ali Yehya, Bashar Al Zein, Mohammad Fakih. Beirut Arab University (BAU), Electrical & Computer Engineering.
- **Status:** FYP1 is done and defended (report and slides exist). We are now in **FYP2**: the build, CAD, simulation, the AI model (Gazebo, §5b), and presentation.
- **FYP2 is validated in simulation, not built (Ali, Dec 2026):** because of cost and the situation in Lebanon, the robot was not built physically; implementation and results are shown in Gazebo and the browser sims. The FYP2 report (`ai_detection_model/docs/report/FYP2_Report.docx` / `.pdf`, 84 pages) and the slide script for Claude in PowerPoint (`FYP2_Presentation_Script.md`, v3 of 14/12/2026: 45 slides, 5 of them backup, official FYP2 outline, final v18 results, design reveal and an "ours vs M4" slide) are in `ai_detection_model/docs/report/`. Renders of our v1.6 robot for the slides (`figures/design_hero.png`, `design_modes_render.png`) come from `tools/fig_design_render.py`; `figures/m4_reference_*.png` are from the team's M4 study and must be captioned as M4. Figures and the scripts that draw them are in `figures/` and `tools/` there.
- **Approved extra feature:** a Ground Operations Team station (several operators, live map, victim reports, commands). Spec in `Instruction.md` §3; tracker sim-18…25 and elec-6.
- **Goal / contribution:** make a multi-modal morphobot that is scalable, cheap and replicable by students. Main application: **search and rescue in disaster zones** for underfunded emergency departments. The modular sensor layout allows DIY customization. [R]
- **Closest reference robots:**
  - **Caltech ATMO (2025):** flies and drives, 5.5 kg, 6S LiPo. One motor tilts all 4 arms 0–90°, and the prop guard doubles as the wheel. **Our design is closest to ATMO.**
  - **Caltech/Northeastern M4 (Nature Communications, 2023):** 8 modes (roll, fly, crawl, crouch, balance, tumble, scout, loco-manipulate), about 6 kg, about 0.70 × 0.35 m, Jetson Nano.
    - **Team FreeCAD study of M4 (14/12/2026, "cad design.pdf"):** a reconstruction of M4 from the paper, not our design. M4 uses a Ø250 mm shroud as wheel with a rim gear driven by a 25D gear-motor, and transforms by swinging the legs onto skids (±60°) and then turning them (frontal joint at the chassis).
    - **What we share with M4:** the wheel rim is the prop guard and is driven through a rim gear, and the wheels are lifted before they turn. Credit M4 for this in slides and the report.
    - **What is ours:** the joint order is reversed (hip pitch at the chassis, roll outboard), a 90° kneel onto 4 feet, printed parts, and the autonomous search.
    - **Effect on our design:** no change to the simulation. The 25D gear-motor is the fallback if the N20 rim drive is too weak.
  - "M16" does not exist. That was a mix-up with M4.

## 2. Hardware (from the FYP1 report, with datasheet sizes)

| Part | Spec |
|---|---|
| Mass | 3.71–4.11 kg (sim uses 3.9 kg) [R] |
| Cost | about $2,145 [R]. **FYP2 revised design: about $4,738, 4,220–4,620 g** (FYP2 report Table III.2; the 2 Airy LiDARs are $2,198 of it) |
| Structure | 13 printed parts, PETG / CF-PLA: chassis plus 4 arms, each arm = wheel + main arm + servo cover [R] |
| Flight motors | 4 × **MAD 5010 EEE 370KV**, Ø56 × 32.7 mm, about 162 g. M3 bolt patterns D25 and D30 both listed; our CAD uses D25 [R][D] |
| Props | 4 × **14″ 3-blade** (Ø356 mm) [R] |
| ESC | 4 × 60 A [R] |
| Battery | **6S LiPo 22.2 V**, about 155 × 48 × 50 mm [R][D] |
| Flight controller | **SpeedyBee H7**, 30.5 mm stack [R]. **FYP2 key parts (Ali): Holybro Pixhawk 6X** (PX4), $400 in the FYP2 budget |
| Transform servos | **8 × 45 kg·cm** standard-size servos (40 × 20 × 40.5 mm). FYP1: 2 per arm on the same axis, rotating the arm 90°. Current design: 1 per joint (see §4) [R][D] |
| Wheel drive | 4 × **N20 encoder gearmotor**, 1000 rpm, **10:1** to the wheel → 100 rpm, about 2.09 m/s max with a Ø400 wheel [R] |
| Main computer | **Raspberry Pi 5**: state machine, ROS 2, sensor comms, decision layer [R] |
| AI computer | **NVIDIA Jetson Nano**: camera → MobileNetV2 [R]. FYP2 AI design: PersonNet v4 + TravNet on the same Jetson (§5b) |
| LiDAR | FYP1: **2 × YDLIDAR T-mini Plus** (38.6 × 38.6 × 33.9 mm, 360°, range about 0.05–12 m) [R][D]. **FYP2 AI design (decided 12/12/2026, Ali): 2 × RoboSense Airy 3D**, one dome up and one dome down (§5b). The v2.0 / v3.x browser sims still model the two 2-D T-minis |
| GNSS + compass | **HGLRC M100-5883** [R] |
| Other | camera module, Raspberry Pi Pico (in the budget), IMU [R]. **FYP2 key parts (Ali): ESP32-S3** (DevKitC-1) replaces the Pico as the real-time servo / wheel-motor controller; the Pi 5 and the camera are now in the budget |
| Added in FYP2 | 4 × **6808 bearing** (40 × 52 × 7 mm) for the wheel hubs [CAD] |

## 3. Software / autonomy (FYP1 report)

- **AI model:** MobileNetV2, chosen to avoid thermal throttling and to keep memory access cost low on the edge device (depthwise separable convolutions, inverted residual blocks). Binary classes: **driveable vs impassable** terrain, trained in PyTorch on a custom dataset with flip augmentation. Training/validation curves show no overfitting, and the confusion matrix shows a high true-positive rate. [R]
- **Transition rule:** if **P(impassable) > 85 %**:
  1. Suspend UGV mode and halt the wheel motors.
  2. Send PWM to the servos to rotate the arms 90°.
  3. Verify the servo angle.
  4. Take off. [R]
- **State machine (8 states):** UGV drive → obstacle evaluation → halt motors → rotate servos 90° → verify angle → UAV flight → landing → return to UGV. [R]
- **Localization:** EKF fusing GNSS (global) with IMU + wheel encoders (local odometry). GNSS lat/lon is projected to ENU (equirectangular): `x = R·cos(φ0)·(λ − λ0)`, `y = R·(φ − φ0)` (eq. 10–11). [R]
- **Ground control:** non-holonomic differential drive (eq. 12–14), with point-to-point PID on distance and heading error (eq. 15–18), output as PWM. [R]
- **State handoff:** the 2D state (x, y, θ) is passed to the flight controller as the initial condition. [R]
- **Aerial path:** 5th-order polynomial trajectory with zero velocity and acceleration at both ends (eq. 19–21). Flight control uses an outer loop (thrust/attitude) and an inner loop (rates). Automatic vertical landing, then back to UGV. [R]
- LiDAR + camera provide "sensor-based safety validation" (distance, obstacle awareness). [R]

### Known issues in the FYP1 report (fix before FYP2)
- Flight controller: p.24 says **SpeedyBee F7**, everywhere else says **H7**.
- AI hardware: p.24 says **Pi 5 + Hailo-8**, everywhere else says **Jetson Nano**.
- Budget table: lists a Raspberry Pi Pico but **no Pi 5, no camera, no Hailo-8**.
- Budget lists **2 N20** motors; the design needs **4** (Future Work already says 4).
- Cost ratio: 1/64 + 1/9 = **0.127 (12.7 %)**, not 0.125.
- Dataset: "floors" appear in the impassable class but are also listed as driveable.
- Conclusion says "aerial to terrestrial"; the transform described is ground → air.
- **Thrust-to-weight is never checked.** We have no thrust table for the MAD 5010 370KV with 14″ props on 6S. Hover throttle 0.55 is an assumption: hover needs about 0.98 kgf per motor, and handovers need up to about 1.15× hover. **We need a motor thrust test.**
- The single polynomial from ground to target in eq. 19–21 would clip the obstacle. Use **climb → cross → descend** segments.

## 4. Current mechanical design (evolved in FYP2 simulations)

### Leg / joint layout (v1.6, current)
- **2 servos per leg, 1 per joint** (this replaces the FYP1 layout of two servos on one axis):
  - **Servo A, J1, hip pitch:** bolted to the chassis. It swings the whole leg fore/aft and is used for crouch, kneel and crawl.
  - **Servo B, J2, roll:** carried by servo A through the servo cover. It turns the arm between **90° = wheel** and **0° = thruster**.
- **Transform "Kneel & Flip"** (all 4 arms move together, **0 mm wheel scrub**):
  1. **Kneel:** front legs swing forward and rear legs back. The wheels *roll* outward and the body settles onto **4 short landing feet (220 mm)**. The robot is briefly about 1.2 m long.
  2. **Flip:** the wheels are now about 2 cm off the ground, so the roll servos flip the arms to thruster position with nothing touching.
  3. **Level:** hip pitch returns to 0, the props are horizontal, it spins up and takes off from its feet.
  4. Landing is the reverse.
- **Modes:** drive (skid steer), **crouch** (legs out 60°, body about 9–10 cm lower, still drives at 0.4 m/s), crawl (inchworm: legs push with the wheels locked, then swing forward with the wheels rolling), wheelie (balances on 2 rear wheels, front props hold the nose at 30°), fly (quad X).
- **Peak servo load** across all mode switches is about 18–21 kg·cm, under the 45 kg·cm rating.

### Rejected approaches (don't propose these again)
- **v1.2:** legs transforming one at a time. Rejected: we want all legs together.
- **v1.3:** helicopter skids plus a wider base. Rejected: the base was too long.
- **v1.5:** omni-roller wheels plus thrust assist. Rejected.
- **N20 at the hip with a GT2 belt.** Rejected.
- **N20 driving the hub gear from underneath.** Rejected.

### Arm + wheel (arm-wheel 1.2, current CAD)
- **Arm length L = 235 mm** (roll axis → wheel axis). At L = 200 the wheel rim hit the horn plate and the neck; **235 is final**.
- **The wheel is a "fidget spinner":** Ø400 mm (R = 200), ring tread, 3 curved spokes, hub on a **6808 bearing** around a **fixed, hollow axle stem** at the end of the arm. Only the wheel spins: the arm, stem, motor and N20 stay still.
- **MAD 5010 + 14″ prop** sit on top of the stem, coaxial with the wheel; the wheel ring acts as the prop guard.
- **The rim is the gear:** **150 internal teeth** on the rim. The **N20 is on top of the main arm at its top end**, near the servos, and its **15-tooth pinion** meshes the rim teeth directly, **10:1**.
- **Arm details [CAD]:**
  - horn plate to the roll servo
  - neck / riser 16 × 16 mm at X = 14–30 mm from the roll axis, y −60…+4 mm
  - 24 × 16 mm beam running under the wheel
  - Ø60 motor hub
  - 3 struts at 120°
  - N20 holder tower raised 3 mm for the encoder wires
  - 2 V623 V-groove guide rollers
  - bearing shoulder
  - the same part for all 4 arms (symmetric)
- **Extra small parts:** bearing spacer tube, and a pinion with a hub (to grip the N20's short shaft).
- **Printed arm:** about 272 × 75 × 50 mm, about 209 g solid PETG (about 90 g at 30 % infill).
- **Check before printing:** motor hole pattern (D25 vs D30), N20 screw spacing (7.7 mm, from one brand's datasheet), and servo horn holes (guessed, so measure them).
- **N20 torque is weak:** typically under 1 kg·cm, so 4 of them push a 3.9 kg robot only gently. Check the stall torque, or consider a 25 mm geared motor.

### Measured robot envelope (v2.0 model, L = 235)
- Drive: top at **0.535 m**, length about 0.9 m, width about 0.32 m.
- Crouch: top at **0.443 m**, length 1.32 m.
- Flight: span about 1.23 m. Earlier v1.x numbers: about 0.83 × 0.32 × 0.46 m on the ground, 1.0–1.08 m flight span.

## 5. Sensors and AI in the simulation (v2.0)

- **Top LiDAR:** flat on top, scans the horizontal plane 360°. It sees walls and builds the 2D map.
- **Front LiDAR:** on the nose, **lying on its side with the spin axis across the robot**, so it scans the **vertical plane through the forward axis**: the floor ahead, obstacle faces, overhangs above, and the ground under and behind the robot. (The v1.6 mounting, spin axis pointing forward, was wrong for this job.)
- **Decision rules** (Pi 5 / ROS 2), from the front LiDAR plus the camera:
  - Obstacle height ≤ **0.05 m** step → drive. [A]
  - Overhang gap ≥ drive height + 3 cm (**0.565 m**) → drive. Gap ≥ crouch height + 3 cm (**0.473 m**) → **CROUCH**. Lower than that → blocked / reroute.
  - Obstacle above the step limit, no gap under it, and **MobileNetV2 ≥ 85 %** → halt at **0.85 m** → transform → **FLY OVER**.
  - In flight, land only when the LiDAR shows the robot's footprint is flat.
  - **Person detector ≥ 80 %** → stop, take a GNSS position, alert the base. **This is an FYP2 addition, not in the FYP1 report.**
- In the sim, the AI confidence values are **modelled** from what the camera sees. They are a stand-in for the trained networks, and the page says so.

## 5b. AI design in Gazebo (FYP2, `ai_detection_model/`, owner Ali)

Full details and every result: `ai_detection_model/sim_gz/README.md`. Gazebo Harmonic in WSL Ubuntu 24.04; AI in Windows Python (PyTorch, ONNX Runtime). AI code is edited only inside `ai_detection_model/`.

- **Sensors (sim model, [A] until the Airy datasheet is checked):** 2 × Airy, each 360° × 90° hemisphere, 32 × 450 beams, 0.10–30 m, 10 Hz, Gazebo noise σ 1 cm; top dome at +0.1065 m looking up, bottom dome at −0.1065 m looking down. Front RGB camera 640 × 360, 96° (1.68 rad) HFOV, 0.21 m forward, 6.8° down. The robot's own body is removed from the clouds.
- **Robot in the AI sim (not the §4 envelope):** body box 1.04 × 0.68 m, radius 0.35 m, max step 0.16 m, drive gap 0.55 m, crouch gap 0.40 m, drive 0.4 m/s, crouch 0.2 m/s. Decision 12/12/2026: keep these, no retraining for now. **Open:** they differ from §4/§5 (0.9 × 0.32 m, gaps 0.565 / 0.473 m, step 0.05 m [A]), and the smallest accepted opening (1.1 m) is below the flight span (about 1.23 m).
- **Models:**
  - **PersonNet v4** (SSDLite320-MobileNetV3, Gazebo + Penn-Fudan photos): test buildings AP50 0.868, false alarms 0.4 % of frames at gate 0.5. Replaces the FYP1 person rule.
  - **TravNet** (BEV U-Net, 1.2 M parameters, both Airy clouds → free / crouch / blocked / drop per 5 cm): mIoU 0.70 under 2 m, unsafe rate 7 %. Replaces the FYP1 MobileNetV2 85 % rule in this design.
  - **Fusion:** camera box + LiDAR → survivor position, p90 error 0.81 m.
- **Autonomy (no building plan given):**
  - Building extent and the slab opening come from the upper Airy's ceiling map: the opening is found within 0.1 m on real Airy scans.
  - Position comes from odometry + LiDAR scan matching against the robot's own wall map. A new floor takes its heading from the other floor's outer walls; a match at the edge of the search window is rejected.
  - AI search policy: survivor belief map, next best view, decides itself when to fly up / down and when the search is over.
  - A survivor is reported after 3 sightings, from 2 viewpoints, inside the mapped building, with mean score ≥ 0.8.
  - Each mission ends with an INSARAG-style report: V-n by floor, distance from the entry ± 0.8 m, time, the opening and the area searched.
- **Realism:** the v3.1 values (§6) are used: LiDAR 2 cm + 1 % dropout, `odoWalk` 0.1 m/√m, `gyroWalk` 0.5 °/√s, `flightDrift` 0.04 m/√s, 100 trials with the Wilson interval (`sim_gz/ai/realism.py`).
- **Results (12/12/2026):**
  - **Live Gazebo, 4 unseen test buildings:** 9 / 9 survivors found, 0 false reports, 13 unsafe steps, position error 7–17 cm mean (max 37 cm). Every mission flew up and down by itself and ended the search by itself.
  - **Fast benchmark, 100 unseen buildings:** AI search success 90 % (Wilson 95 % 83–94 %), survivors found 97 %, 0 false reports. With the detector at 0.4 × recall: 86 %. Frontier baseline: 69 % (25 % at 0.4 × recall).
- **Known limits:**
  - TravNet's misses (blocked strips called free) cause most unsafe steps.
  - Live missions start just inside the door: TravNet was not trained outdoors.
  - Motion is kinematic with simulated odometry noise.
- **v3 building with the AI (`ai_detection_model/sim_v3_ai/`, Ali, 12/12/2026):** the Gazebo brain drives the v3.1 simulator page live (`morphobot-v3.1/` untouched).
  - Storey 0: V1 found, 0 unsafe.
  - Storeys 2–3: both holes are found from below and the robot flies up and down safely. V2 is not found (it needs a look over the wall). V3 is seen but discarded by the building-extent rule.
  - TravNet on v3 geometry: unsafe rate 25–28 %. PersonNet v4 on v3 frames: AP50 0.73.
  - Facade-window entry and more than 2 floors are not done.
- **Real v1.6 robot in Gazebo (`sim_gz/ai/v16*.py`, Ali, 13/12/2026):** the AI robot above stays the planner (size kept, decision 12/12). The real v1.6 robot (70 meshes exported from the v1.6 sim, `sim_gz/models/morphobot_v16/`) follows its path as a separate executor, `RealRobot` in `v16_exec.py`, which shows the transformations in the video.
  - Ground-truth physics only (never fed to the AI): every frame checks about 13.6 k mesh surface points (2.5 cm) of every part against the world SDF's collision boxes, and fits the ground (tilt, lift, supports over the slab opening).
  - Every move (drive line, turn, back-off, transformation, take-off, landing, floor flight) is simulated frame by frame before it is chosen.
  - Rules from v3.1: step 0.05 m on wheels, 0.12 m crawling; flight clearance 0.10 m (0.05 m only when nothing else fits). New rule [A] (our reading): after transforming on taller rubble it may move down off it, never onto anything higher than the mode's limit.
  - It also uses stance lookahead (picks the mode that runs furthest ahead, 0.6 m), a 12-frame dwell before going back to wheels, and dog-leg flights around walls.
  - Mode sizes measured from the exported v1.6 meshes (`outputs/search/v16_mode_dims.json`), L × W × top: drive 0.83 × 0.32 × 0.535 m, crouch 1.25 × 0.32 × 0.417 m, crawl gait 1.00 × 0.74 × 0.463 m, kneel 1.31 × 0.32 × 0.42 m, flight 0.83 × 1.08 × 0.32 m. **Open:** these differ from the §4 v2.0 envelope (drive about 0.9 m long, crouch top 0.443 m and 1.32 m long); not reconciled.
- **Final results (13/12/2026, demo building s137, `outputs/search/gz_mission_s137_ai_search_v16phys.*`):**
  - **Live mission:** 3 / 3 survivors, 0 false reports, search complete at 527 s, 136 m, flew up and down by itself (2 floor changes). 1 unsafe step (AI robot, floor 1). Position error 23 cm mean, 41 cm p95, 43 cm max: higher than the 12/12 runs (7–17 cm mean).
  - **Real robot in the same run:** 8,039 frames, 0 collision frames, 0 frames over the opening, 0 step-rule frames, 0 unresolved moves. 10 hops, 24 crawls, 4 crouches, 2 floor flights, 5 back-offs.
  - **Live LiDAR monitor vs geometry:** caught 7 of 10 fly-overs and 26 of 33 crawls, 0 false events. The physical check catches the rest at contact.
  - **Replays** (`v16_replay.py` on 3 recorded missions, 10,101 / 12,383 / 10,450 frames): 0 / 0 / 0 / 0 (collision, opening, rule, unresolved) in all three (`outputs/search/v16_replay_final.json`).
- **Natural-motion search + final recordings (14/12/2026, Ali, `outputs/search/gz_mission_s13{6,7}_ai_search_v17.*`):** `AISearchPolicy` defaults now charge a stop 6 s and a half turn 4 s, skip 0.1–1 m shuffles, check a detection from at most 2 new viewpoints, scan 360° only when 2.5× better than one look, stop at < 6 % belief left. 100 benchmark buildings: survivors found 97 % (same), everyone found 175 s instead of 197 s, missions 555 s instead of 725 s, 0.1 instead of 19 scans; success 88 % [80–93] vs 90 %; at 0.4 × recall 82 % vs 86 % (fewer second looks). Real robot [A]: a height within the 2 cm LiDAR noise above the 12 cm crawl limit is crawled, not flown over; after a flight it prefers a landing spot it can drive on from.
  - **Building 137:** 3 / 3, 0 false, last survivor at 115 s, search complete at 391 s, 1 unsafe step, position error 9 / 27 cm (mean / max); real robot 6,901 frames, 0 / 0 / 0 / 0; LiDAR rules caught 7 / 7 fly-overs.
  - **Building 136:** 2 / 2, 0 false, search complete at 308 s, 0 unsafe steps, position error 15 / 36 cm; real robot 5,006 frames, 0 / 0 / 0 / 0; caught 5 / 5 fly-overs.
- **Final search settings + presentation recordings (14/12/2026, Ali; these replace the v17 videos above):** goal was smooth videos with no needless mode changes, floor ping-pong or 360° scans.
  - **AI search (`AISearchPolicy` defaults):**
    - A floor change gets the same distance discount as the views.
    - A third floor change must be 3 × better than searching on, and there is no flight to a floor that already counts as searched. Floor changes per mission went from 3.1 to 2.0.
    - Upstairs, the detected opening is never planned over.
    - The nearest open detection is checked first, and no belief is left near a confirmed survivor.
    - The search stops with < 10 % of the belief left.
    - Rubble next to a wall costs 5 × more [A], so the robot does not end up where it cannot take off.
  - **Real robot (`v16_exec.py`):**
    - After kneeling at a contact, it stays crawling for 1.5 m.
    - It never switches back, within 0.5 m, to a stance it just left.
    - Turns on the spot are checked before a stance is chosen.
    - A crouch is chosen only by the LiDAR rule.
  - **Benchmark, 100 unseen buildings (`outputs/search/bench_report_v18*.md`):**
    - Normal sensing: success 90 % [83–94], survivors found 96 %, 0 false, **0 unsafe steps** (5–7 before).
    - Detector at 0.4 × recall: 84 % [76–90], survivors found 94 %, 0 unsafe steps.
  - **Building 137 (`gz_mission_s137_ai_search_v18d.*`):**
    - Mission: 3 / 3, 0 false, 0 unsafe, search complete at 283 s, 101 m driven, position error 9 / 17 cm (mean / max).
    - Real robot: 2,918 frames, 0 collisions, 0 frames over the opening, 0 unresolved moves. It made 4 short crawls, 0 hops and 1 floor flight.
  - **Scenario 1137 = building 137 plus a 15 cm rubble ridge across floor 0 (`sim_gz/tools/make_world.py` `SCENARIOS`, `gz_mission_s1137_ai_search_v18c.*`):** this is a test scenario we added, not a generated benchmark building.
    - Mission: 3 / 3, 0 false, 0 unsafe, 234 s, 81 m, position error 11 / 27 cm.
    - Real robot: 2,749 frames, 0 / 0 / 0 / 0 (collision, opening, rule, unresolved). The LiDAR rule flew it over the ridge. It also made 1 short contact hop near V1 and 1 floor flight.
  - **Gazebo:** memory grows about 1.5–2 GB per recording, so restart the sim before each recording. `gz_mission.py` now stops with "simulator lost" after 3 failed observations instead of recording an invalid take.
- **Test site: several entrances and return to base (15/12/2026, Ali, `sim_gz/ai/site_mission.py`, world 2137 in `make_world.py` `SITES`):** building 137 in a yard. The robot starts on the team's base pad outside and is not told where the doors are.
  - **Entrances:** found by the upper Airy. A facade is a straight line of returns 2.35–3.0 m high. An opening is a stretch where beams cross 1.2–2.0 m high with no return. A door is OPEN if there is a lane ≥ 0.75 m wide in front of it, BLOCKED if that area is seen without one. If no door is open, the robot surveys round the building. Assumptions [A]: walls are axis-aligned in the robot's map, and only the building is taller than 2.35 m.
  - **The yard:** mapped by a LiDAR height rule [A], because TravNet works only indoors.
  - **Return:** when the search is complete, or when the time left only just covers the way back (driving time × 1.25 + 45 s, a flight down included). It takes the quickest known way, through any door. `--battery S` sets a smaller battery.
  - **Live (`gz_mission_s2137_ai_search_site2.*`):** 3 / 3, 0 false, 0 unsafe, in at T+0.7 min through the south door, the west door reported blocked, back on the pad at 378 s, position error 30 / 60 cm.
  - **Battery 300 s (`_site_battery.*`):** sent back from floor 1 at 158 s, on the pad at 240 s, 2 / 3 found.
  - **Benchmark (`bench_search.py --return-base`, `bench_report_rtb.md`):** search results unchanged (90 % success, 96 % found), 100 % back at the start, way back 48 s mean, 126 s longest.
  - **Limits:** door B is seen only from inside, so it stays "not seen well enough". In the yard the position error is larger (one long wall gives scan matching little to fix on).
- **Test sites with designed barriers (16/12/2026, Ali, worlds 3138 / 3139 in `make_world.py` `SITES`):** two different buildings in a yard. Each has barriers the real robot must crouch under or fly over, outside (to get in) and inside (to go on).
  - **Tidied buildings:** rubble chips 0.6–1.4 cm, the debris pile a solid 1.2–1.6 m heap, no tilted slab. Without this the real robot crawled and hopped on random rubble. The random buildings and 137 / 1137 / 2137 are unchanged (checked byte for byte).
  - **3138:** base to the north. Door A is behind a lintel fallen 0.6 m in front of it (underside 0.50 m): crouch. Door B and the west door are buried. Inside: the beam (crouch) and a 0.36–0.42 m debris ridge across the east room (fly over).
  - **3139:** base to the east. The east door is behind a U of 0.40–0.45 m debris, 2.4 m deep: fly over to get in. The south and west doors are buried. Inside: a beam fallen across the partition doorway (crouch).
  - **Mode layer (`sim_gz/ai/modes.py`):** the v3.1 decision tree on every cell near the robot, from both Airy clouds. The planner flies only over FLY cells (takes off ≤ 0.30 m before, lands ≥ 0.60 m past). From the air it maps the floor behind the obstacle.
  - **Check:** `v16_replay.py` matches each mode change of the real robot to a barrier in the world's JSON (`site.barriers`). Anything else is printed as "NOT AT A BARRIER".
  - **3138 (`gz_mission_s3138_ai_search_rec5.*`):** 2 / 2, 0 false, 0 unsafe, in at T+0.4 min under the lintel, back at base at 440 s, position error 27 / 56 cm. Real robot: 9 mode changes, all at barriers, 0 collisions, 0 unresolved. Takes `_rec` to `_rec4` are earlier, kept local and not for the presentation.
  - **3139 (`gz_mission_s3139_ai_search_rec.*`):** 2 / 2, 0 false, 0 unsafe, in at T+0.8 min over the debris, back at base at 470 s (out over the debris), position error 15 / 27 cm. Real robot: 8 mode changes, all at barriers, 0 collisions, 0 unresolved.
  - **"Floating" fix:** the hidden Gazebo robot body cast its own shadow beside the drawn real robot. Now only the real robot casts one.
- **Run it:** in PowerShell, `wsl -d Ubuntu-24.04 -u root -- bash /mnt/c/.../ai_detection_model/sim_gz/run_mission_sim.sh 137 --demo`, then `python sim_gz/ai/gz_mission.py --seed 137 --smooth --video --v16-trace` (about 15–25 min with the video since 14/12; `--no-anim` for a quick test; seed 1137 for the ridge scenario; seed 2137 for the test site, add `--battery 300` for a forced return; seeds 3138 / 3139 for the designed barriers; see `sim_gz/RUN_GUIDE.md`). Stop with `sim_gz/stop_sim.sh` the same way. If WSL hangs: `wsl --terminate Ubuntu-24.04`.
- **Kept local, not in git:** mp4 / webm recordings, the screenshot folders in `outputs/sim_v3_ai/*_shots/` (only `live_ground_shots/page_002.png` is pushed, for slide 18), the `*_v16trace.pkl` replay inputs, and `outputs/transitions/transitions_300-399.json`. Ask Ali for them.

## 6. Simulation files (built with the "teardown" Claude skill)

- **Skill:** `elvarofficial/teardown`, installed at `~/.claude/skills/teardown`. Build a folder with `node $HOME\.claude\skills\teardown\sims\build.mjs .\<folder>` → `teardown-out\dist\<folder>.html` (single file, works offline).
- **Windows PowerShell:** don't use `&&`. Use `$HOME`, not `~`.
- **Versions:**
  - v1.0: ATMO-style wall fly-over.
  - v1.1: real parts and 5 modes.
  - v1.2: legs one by one (rejected).
  - v1.3: skids (rejected).
  - v1.4 / v1.5: omni rollers (rejected).
  - **v1.6:** kneel & flip, crouch, perpendicular LiDARs (current robot).
  - **arm-wheel 1.2:** single-leg teardown.
  - **v2.0:** rescue simulation.
- **v2.0 rescue scenario, "collapsed building"** (all numbers in `morphobot-v2.0/world.js`):
  - The robot starts in the street at x = −6.2 m.
  - Corridor 1.9 m wide.
  - **Fallen slab** at x −3.0…−2.15, gap **0.48 m** → crouch under.
  - **Rubble heap** at x 0.45…1.45, **0.52 m** tall, wall to wall → fly over.
  - **Victim** at x 4.45, legs pinned, conscious → found about 1.1 m away, GNSS position sent.
  - The loop restarts.
  - Result: **0 mm scrub, 20.7 kg·cm peak servo load**. Example GNSS origin 33.8886 N, 35.4955 E.
- **v2.0 source:** `morph.js` (numbers, modes, states), `robot.js` (geometry), `sim.js` (mode tree + rescue autopilot), `world.js` (building + raycaster), `perception.js` (scans, measurements, AI models, rules), `page.js` (UI).
- **Controls:**
  - Modes: `R` rescue · `D` `U` `C` `W` `F` manual modes in the test bay.
  - Views: `1`–`6`.
  - Toggles: `Y` rays · `V` onboard camera · `L` labels · `E` exploded · `X` X-ray · `A` auto camera · `Space` pause.
- **v3.1 realism (FYP2, Dec 2026, Bashar; tracker sim-6…sim-16):** source `morphobot-v3.1/` (a copy of the v3.0 source; v3.0 left untouched), built file `teardown-out/dist/morphobot-v3.1.html`. Adds section 1 of `SIM_REALISM_PLAN.md`:
  - `N` realism on/off, `G` new seed, `?seed=N` / `?realism=0` in the URL. Fixed 60 Hz sim step and seeded random streams: the same seed gives the same run, tick for tick (trajectory hash), live or headless.
  - LiDAR range noise + smoke dropout (median filter, robust heights), GNSS only outdoors / at the façade openings, EKF dead reckoning indoors with a 95 % ellipse and ± on every victim, 6S battery V = OCV − I·R with a land-now reserve, façade wind gusts with a window-frame clearance check, ground effect, one seeded person-detector false positive rejected by a second look, Wi-Fi link loss per wall/floor (COST 231) with store-and-forward, a victim evidence bar (camera + thermal + CO2 + mic; the last three are **proposed hardware**), an INSARAG-style final report, and `T` = **Run 100 trials** (headless, Web Workers): success rate, Wilson 95 % lower bound, mean time, mean Wh, failures by cause. `I` lists every number below.
  - The decision layer and the camera detector now run at the LiDAR scan rate (10 Hz) instead of every 60 Hz tick.
  - Fixed on the way (v3.0 bugs): the hole-opening length was measured at the slab underside (hole B read ~1.20 m for 1.40 m, 1 cm from failing); the partial LiDAR sweep ignored the noise model; a BLOCKED decision could never be "near".
  - **Batch result (10/12/2026, seeds 5–104, realism ON, 15 workers, 551 s):** 100 / 100 success, **Wilson 95 % lower bound 96.3 %**, mean 179.4 s and 12.68 Wh; ~2 link losses per run; the one seeded false positive rejected in every run. The building and victim positions are fixed: only noise, gusts, battery, link fading and the decoy change between seeds, so the bound is for this scenario only. In every run the last report (V3 / final) stays queued: the floor-3 closet has no link to the street (store-and-forward until the robot comes out or a relay is dropped).
  - **New numbers** ([S] = from a source, [A] = assumption until a test or datasheet replaces it):

| Key | Value | Tag | What | Source |
|---|---|---|---|---|
| `lidarSigma` | 0.02 m | [A] | LiDAR range noise σ (Gaussian) | sim-to-real LiDAR study, arXiv 2303.01899 (σ = 2 cm); to be replaced by the YDLIDAR T-mini Plus datasheet accuracy |
| `lidarDrop0` | 0.01 | [A] | LiDAR beam dropout in clear air | assumed |
| `lidarDropK` | 0.6 | [A] | extra dropout per unit smoke density (p = p0 + k·smoke) | shape from ALDUS / LiDAR-in-smoke work, arXiv 2105.04193; value assumed |
| `lidarMedian` | 5 beams | [S] | median filter on the front scan before the rules | ROS laser_filters LaserScanMedianFilter (standard scan pre-filter) |
| `slowScan` | 0.8 | [A] | valid-return fraction below which the robot slows to 0.5 m/s | assumed |
| `gnssCep` | 1.5 m | [A] | GNSS horizontal σ per unit HDOP (M10-class receiver in the open) | u-blox M10 class CEP ≈ 1.5 m; HGLRC M100-5883 datasheet to confirm |
| `windowReach` | 1.2 m | [A] | indoor distance from a window / doorway where a degraded fix survives | assumed |
| `odoWalk` | 0.1 m/√m | [A] | wheel-odometry random walk, σ = k·√distance (slip on dust and rubble) | assumed |
| `gyroWalk` | 0.5 °/√s | [A] | heading random walk without a compass fix (steel and rebar indoors) | assumed |
| `frameFix` | 0.05 m | [A] | position σ after the LiDAR passes the doorway / window frame (the report origin) | assumed |
| `wallFix` | 0.05 m | [A] | cross-track σ when the top LiDAR sees both corridor walls | assumed |
| `flightDrift` | 0.04 m/s | [A] | along-track σ growth in flight (IMU + LiDAR, no wheel odometry) | assumed |
| `capMah` | 5000 mAh | [A] | 6S pack capacity | assumed (pack size ≈155×48×50 mm from the report fits a 6S 5000 mAh); confirm with the pack label |
| `rInt` | 0.02 Ω | [A] | pack internal resistance (6 cells × ≈3 mΩ + leads) | assumed until the thrust/battery test (elec-1) |
| `reserve` | 0.2 SoC | [A] | land-now reserve | assumed (common LiPo practice: land with 20 % or more) |
| `socStart` | 0.9 … 1 SoC | [A] | charge at dispatch (random per trial) | assumed |
| `health` | 0.9 … 1 | [A] | pack state of health: capacity factor (random per trial) | assumed |
| `ocv` | table V/cell | [A] | OCV(SoC): generic LiPo resting-voltage table, 3.27 V (0 %) … 4.20 V (100 %) | generic hobby LiPo table; Thevenin model V = OCV − I·R: arXiv 2109.04741 |
| `windMean` | 3 m/s | [A] | steady wind across the façade | assumed (light breeze) |
| `windSigma` | 1.5 m/s | [A] | gust σ (first-order low-pass filtered white noise) | Dryden-style shaping filter (MathWorks / Wikipedia); for hover only "filtered gust noise" |
| `windTau` | 2 s | [A] | gust filter time constant | assumed |
| `cdA` | 0.12 m² | [A] | side drag area × Cd (body + 4 wheel rings edge-on) | assumed from the CAD envelope |
| `kpLat` | 2 1/s² | [A] | lateral position loop gain (P), with D = 2.8 1/s and I = 0.6 1/s³ | assumed |
| `tiltMax` | 25 ° | [A] | max tilt the position loop may command | assumed (typical multirotor limit) |
| `sillMargin` | 0.05 m | [A] | clearance needed to the window frame and the sill when crossing it | assumed |
| `geClamp` | 1.33 | [A] | cap on T_IGE/T_OGE (the formula is not valid below z ≈ R/2) | Cheeseman–Bennett T_IGE/T_OGE = 1/(1 − (R/4z)²) [S]; cap assumed |
| `fpConf` | 0.82 | [A] | person-detector score on the decoy (coat on rubble) | scenario value (one false positive per run) |
| `txDbm` | 19 dBm | [A] | Pi 5 Wi-Fi transmit power (2.4 GHz) | assumed, CYW43455 class |
| `antDbi` | 7 dBi | [A] | antenna gains, robot + base together | assumed |
| `rxMin` | -85 dBm | [A] | link threshold (lowest usable rate) | assumed |
| `wallDb` | 6.9 dB | [S] | loss per heavy wall / rubble crossed | COST 231 multi-wall model (heavy wall 6.9 dB, fitted at 1.8 GHz; used here at 2.4 GHz) |
| `floorDb` | 18.3 dB | [S] | loss for the first floor crossed, then ×n^((n+2)/(n+1) − 0.46) for n floors | COST 231 multi-wall model (Lf = 18.3 dB, b = 0.46) |
| `basePos` | -15.5 … 2 … -3 m | [A] | base station (operator) on a 2 m mast in the street, 8 m out from the door, 3 m to the side | assumed |
| `shadowDb` | 4 dB | [A] | slow fading σ (realism ON) | assumed (indoor log-normal shadowing is 3–8 dB) |
| `co2Gate` | 2000 ppm | [S] | CO2 level that counts as a breathing person nearby | RoboCup Rescue threshold (Warwick Mobile Robotics); CO2 + thermal + mic under rubble: PMC5877370 |
| `bodyDT` | 8 K | [A] | skin-to-ambient contrast a thermal camera sees (less near the fire) | assumed |
| `thermSigma` | 1 K | [A] | thermal reading noise on the body-to-background contrast | assumed (small LWIR module, e.g. 80×60 class) |
| `co2Rise` | V1 1900, V2 2400, V3 3300, FP 0 ppm | [A] | CO2 above 420 ppm background next to each victim (more in a closed pocket) | assumed from the scene: V1 in a rubble pocket, V2 behind a wall, V3 in a closed closet |
| `co2Fire` | 1500 ppm | [A] | extra CO2 from the fire, × local smoke density (a confounder) | assumed |
| `co2Acc` | 40 … 0.05 ppm, of reading | [S] | CO2 sensor accuracy ±(40 ppm + 5 %), used as 1 σ | Sensirion SCD41 datasheet (proposed part) |
| `voiceDb` | 60 dB SPL @1 m | [A] | a conscious victim calling / tapping | assumed (normal speech ≈ 60 dB at 1 m) |
| `noiseDb` | 35 … 55 dB SPL | [A] | background noise at the robot: quiet rubble … next to the fire | assumed |
| `evWeights` | cam 0.4, therm 0.25, co2 0.2, mic 0.15 | [A] | weights of camera / thermal / CO2 / mic in the evidence score | assumed |
| `evGate` | 0.6 | [A] | evidence score that confirms a person | assumed |
| `dispatchClock` | 840 min | [A] | local time the robot is dispatched (14:00) | scenario value |
| `dispatchDate` | 15/12 | [A] | date shown on the INSARAG-style report | scenario value (defence day) |
| `trials` | 100 | [A] | trials per batch (seed, seed+1, …) | Wilson score interval, 95 %: standard reliability reporting |
| `timeLimit` | 900 s | [A] | mission time limit per trial | assumed |

- **v4.0 full 3-D search with the trained networks in the loop (FYP2, 11/12/2026):** source `morphobot-v4.0/` (no build step: ES modules + vendored three.js 0.186.1 and onnxruntime-web 1.20.1). Serve `4-loop` over HTTP (`npx http-server C:\cloud\fyp\4-loop -p 8765`) and open `/morphobot-v4.0/?seed=N`. Details, keys, assumptions and limitations in `morphobot-v4.0/README.md`.
  - The robot moves in **x and z with yaw** (skid-steer) and flies in y; 24 × 18 m collapsed block (house with a crouch door under a 0.48 m beam, a heap-blocked door, a wall-to-wall rubble ridge, a car, a 1.6 m pancaked slab), 3 victims per seed.
  - **AI use:** PersonNet (`person_v3`, int8 SSD) runs on the robot camera frames at 5 Hz → bearing + raycast range → approach → second look ≥ 80 % confirms or rejects. TerrainNet (`terrain_v3`, MobileNetV2) gates every fly-over at ≥ 85 %; refused → mark blocked and re-route. Search coverage = frames the detector analysed. This **replaces the "modelled confidences" note in §5 for v4.0** (the modelled path remains only as a labelled fallback).
  - 2.5-D 0.1 m map from both LiDARs with the §5 decision rules; ground/air Dijkstra; mission FSM with viewpoints, scout/aerial looks, landing scan, probes of top-LiDAR-only obstacles, return to base.
  - **Results:** headless (stand-in nets) seeds 1–8: 16 / 24 victims, 0 false alarms, 7 / 8 back at the start. Browser, real nets, seed 5: 1 / 3 found (98 %), 2 TerrainNet-gated fly-overs (93 %, 96 %), back at the start at 296 s; the misses were PersonNet recall on rendered figures (out of distribution).
- **v4.1 burning building (FYP2, 12/12/2026):** source `morphobot-v4.1/` (v4.0 copy, new scenario; details in its README). Single-storey apartment block with a corridor gas fire, smoke (hazes the camera frames, drops LiDAR beams) and heat inferred from the barometer (no thermal camera). One victim is always behind the fire. Headless seeds 1–8: 20 / 24 victims (stand-in nets). Browser, real nets, seed 3: 2 / 3 found (99 %, 95 %) plus **1 false positive at 96 %**. Multi-storey is not modelled.
- **v5.0 four-storey burning block + Ground Station link (FYP2, 13/12/2026, Bashar; tracker sim-26, sim-18…sim-25):**
  source `morphobot-v5.0/` (v4.1 copy). Details in its README; the control room is in `ops/` (README there).
  - **Building:**
    - 4 storeys of 3.0 m (2.8 m clear) plus a roof, in the v4.1 yard;
    - floor 0 = the v4.1 flats (beam crouch, 0.55 m heap) with a punched-through hole in the hall ceiling;
    - floors 1–3 = offices: a collapsed bay hole between floors 1 and 2, a desk fire on floor 2, floor 3
      smoke-logged;
    - one blown-out balcony opening per upper floor;
    - one victim per floor (4 per seed).
    The robot is given only the outline, the storey count and the storey height [A].
  - **Software:**
    - one 2.5-D map per storey. LiDAR returns go to the storey they belong to; returns ≥ 2.6 m above a floor
      are its ceiling;
    - new map class **DROP**: a beam crossed a slab level without a return, or open air outside the outline;
    - the planner works over (storey, cell, ground/air). Storey changes happen only in the air, outside the outline
      or through a hole that has been seen and is wide enough for the prop span (0.72 m round the centre);
    - slabs hold the robot up; driving over a hole = a fall = mission over;
    - the search runs floor by floor, with façade surveys from outside to find a way in.
    - recovery order:
      1. back out along its own track;
      2. escape by air;
      3. fly to a checked landing spot;
      4. forced landing, logged as a risk.
  - **Flight limits indoors:** fly over obstacles ≤ 1.6 m under a 2.8 m ceiling [A] (v4.x: 2.0 m outdoors); cruise
    1.0–2.3 m above the floor, kept under lintels; take-off and landing spots 0.68 m clear of anything overhead [A].
    Time limit 2400 s [A]; the battery reserve (30 %) usually decides first.
  - **Headless results (seeds 1–12, stand-in nets):**
    - 40 / 48 victims (83 %): floor 0 10/12, floor 1 11/12, floor 2 (fire) 10/12, floor 3 9/12;
    - 7 / 12 seeds found all four on all four floors;
    - 0 false positives, 0 crashes, 9 / 12 back at the start.
    A full browser mission with the real networks is not yet timed (~1 h of inference).
  - **Ground Station (`ops/server.mjs`, port 8766, plain Node, HTTP + SSE [A]):**
    - several operators on their own laptops;
    - roles: lead, analyst, observer. Single-controller rule (the lead grants or takes control); e-stop open to all;
    - live per-floor map, path and route, camera frame (1/s), robot health, heat view from the barometer (**no
      thermal camera fitted**);
    - victim reports (floor + x, z on our map, ±, confidence, still) that operators confirm or reject;
    - commands: pause, resume, return to base, go to a point, search an area again, no-go area, drive by hand;
    - every command logged with name and time;
    - mission stored under `ops/data/<mission>/` for review.
    **Radio modelled with the v3.1 COST 231 numbers** (base on a 2 m mast at the start). Link down → no telemetry,
    commands not delivered, reports stored and forwarded later. Failsafes [A]: driven by hand + link down > 3 s →
    autonomous; paused + link down > 30 s → resume.
- **Gazebo AI sim:** `ai_detection_model/sim_gz/` (worlds, Airy robot model, AI scripts, live evaluation). v3 building with the AI: `ai_detection_model/sim_v3_ai/`. See §5b.
- **Planned scenarios:** flooded / disaster zone (fly over water and debris, maybe drop a supply), and burning building (navigate through smoke with LiDAR, gas and heat sensors).

## 7. SolidWorks

- Nobody on the team has SolidWorks on this PC; a friend runs it.
- For the arm-wheel 1.2 main arm there is:
  - `Main_Arm_aw1.2.bas`: a VBA macro with 12 named features (Tools → Macro → New, paste, F5).
  - `Main_Arm_aw1.2.step`: opens directly with File → Open.
  - `gen_main_arm.py`: the single source of numbers for the macro, the STEP file (built with CadQuery) and the preview.
- The old v1.6 macro is deleted (it was outdated).
- **Next CAD part:** the wheel. It must fit the 6808 bearing, the stem, and the N20 pinion on the rim teeth.

## 8. Working preferences

- Accuracy matters: the teardown and simulation are part of the FYP2 defence. Use real component sizes, mark assumptions clearly, and don't invent specs.
- Keep version names (v1.x, arm-wheel x.y) and keep old versions so we can go back.
- Short answers when asked ("one line max").
- Windows + PowerShell environment.
