# Project Knowledge: Multi-Modal Morphobot (BAU · ECE · Final Year Project)

> Paste this file at the start of a new AI session (or keep it as `PROJECT_KNOWLEDGE.md` / `CLAUDE.md` in the project folder) so the assistant knows the project without re-reading old chats.
> Legend: **[R]** = from the FYP1 report · **[D]** = component datasheet / retailer listing · **[CAD]** = from our SolidWorks work · **[A]** = assumption, still to be confirmed.

---

## 1. What the project is

- **Title (FYP1):** a multi-modal morphobot for autonomous terrestrial–aerial obstacle crossing. It is a hybrid robot: a **UGV** (ground rover) by default, and it **transforms into a UAV** (quadcopter) when ground locomotion is not enough (obstacles, gaps, stairs, blocked paths). [R]
- **Team:** Ahmad Hassan, Ali Yehya, Bashar Al Zein, Mohammad Fakih. Beirut Arab University (BAU), Electrical & Computer Engineering.
- **Status:** FYP1 is done and defended (report and slides exist). We are now in **FYP2**: the build, CAD, simulation, and presentation.
- **Goal / contribution:** make a multi-modal morphobot that is scalable, cheap and replicable by students. Main application: **search and rescue in disaster zones** for underfunded emergency departments. The modular sensor layout allows DIY customization. [R]
- **Closest reference robots:**
  - **Caltech ATMO (2025):** flies and drives, 5.5 kg, 6S LiPo. One motor tilts all 4 arms 0–90°, and the prop guard doubles as the wheel. **Our design is closest to ATMO.**
  - **Caltech/Northeastern M4 (Nature Communications, 2023):** 8 modes (roll, fly, crawl, crouch, balance, tumble, scout, loco-manipulate), about 6 kg, about 0.70 × 0.35 m, Jetson Nano.
  - "M16" does not exist. That was a mix-up with M4.

## 2. Hardware (from the FYP1 report, with datasheet sizes)

| Part | Spec |
|---|---|
| Mass | 3.71–4.11 kg (sim uses 3.9 kg) [R] |
| Cost | about $2,145 [R] |
| Structure | 13 printed parts, PETG / CF-PLA: chassis plus 4 arms, each arm = wheel + main arm + servo cover [R] |
| Flight motors | 4 × **MAD 5010 EEE 370KV**, Ø56 × 32.7 mm, about 162 g. M3 bolt patterns D25 and D30 both listed; our CAD uses D25 [R][D] |
| Props | 4 × **14″ 3-blade** (Ø356 mm) [R] |
| ESC | 4 × 60 A [R] |
| Battery | **6S LiPo 22.2 V**, about 155 × 48 × 50 mm [R][D] |
| Flight controller | **SpeedyBee H7**, 30.5 mm stack [R] |
| Transform servos | **8 × 45 kg·cm** standard-size servos (40 × 20 × 40.5 mm). FYP1: 2 per arm on the same axis, rotating the arm 90°. Current design: 1 per joint (see §4) [R][D] |
| Wheel drive | 4 × **N20 encoder gearmotor**, 1000 rpm, **10:1** to the wheel → 100 rpm, about 2.09 m/s max with a Ø400 wheel [R] |
| Main computer | **Raspberry Pi 5**: state machine, ROS 2, sensor comms, decision layer [R] |
| AI computer | **NVIDIA Jetson Nano**: camera → MobileNetV2 [R] |
| LiDAR | **2 × YDLIDAR T-mini Plus** (38.6 × 38.6 × 33.9 mm, 360°, range about 0.05–12 m) [R][D] |
| GNSS + compass | **HGLRC M100-5883** [R] |
| Other | camera module, Raspberry Pi Pico (in the budget), IMU [R] |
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
