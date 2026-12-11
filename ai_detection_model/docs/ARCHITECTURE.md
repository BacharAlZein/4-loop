# System architecture (FYP2)

This document describes the complete autonomy system of the morphobot as designed in the project simulator
(`morphobot-sim-v2.0.html`, extended by `morphobot-sim-v3.0.html`), and how each part is implemented in this
repository. Since the final FYP2 revision, everything runs on the **Raspberry Pi 5**, with no Jetson board (§2). The
camera networks are **TerrainNet v3** and **PersonNet v3** ([MODEL_CARD.md](MODEL_CARD.md)). The deliverable
simulation runs them live in the v3 sim ([LIVE_SIM.md](LIVE_SIM.md)).

- [1. What changed from FYP1](#1-what-changed-from-fyp1)
- [2. Hardware and compute mapping](#2-hardware-and-compute-mapping)
- [3. Software layers and data flow](#3-software-layers-and-data-flow)
- [4. Coordinate frames and sensor mounts](#4-coordinate-frames-and-sensor-mounts)
- [5. Decision layer](#5-decision-layer)
- [6. Mission state machine](#6-mission-state-machine)
- [7. ROS 2 deployment](#7-ros-2-deployment)
- [8. Code map](#8-code-map)
- [9. Fidelity to the HTML sim, and deliberate deviations](#9-fidelity-to-the-html-sim-and-deliberate-deviations)

---

## 1. What changed from FYP1

| Aspect | FYP1 report (IV.1, IV.2) | FYP2 design (sim v2.0, this repo) |
|---|---|---|
| Modes | UGV ↔ UAV | DRIVE · CROUCH · CRAWL · WHEELIE-SCOUT · FLY UP · FLY OVER · STOP-VICTIM |
| Camera AI | MobileNetV2, binary, frozen backbone, outdoor scenes | **TerrainNet v3**: same network; real indoor/rubble photos **plus auto-labelled sim frames** (domain randomisation); partial fine-tuning; calibrated P(impassable); INT8 ONNX; temporal gate |
| Victim search | — | **PersonNet v3**: SSDLite-MobileNetV3, COCO weights fine-tuned on trapped-survivor views with real pedestrian photos in every batch; gate 80% (also releases the oxygen bottle in the v3 mission) |
| Compute | Raspberry Pi 5 + Jetson Nano | **Raspberry Pi 5 only** (ONNX Runtime, FP32 / INT8); optional Hailo-8L AI HAT+ |
| LiDAR use | "distance measurement, safety validation" | **2 × 2-D LiDAR → 3-D map** (top horizontal + front vertical), multi-level heatmaps, side-profile analysis |
| Path | point-to-point PID to a GNSS waypoint | **multi-modal A\*** over (cell, floor, mode) on the LiDAR map, energy-costed; PID heading law kept for path following |
| Transition trigger | P(imp) > 85 % on one frame | LiDAR-measured geometry **and** temporally confirmed P(imp) ≥ 85 % **and** safety supervisor PASS |
| Localisation | EKF: GNSS + IMU + wheel odometry | + 2-D ICP on the top LiDAR indoors, LiDAR altimeters, barometric floor counting |

## 2. Hardware and compute mapping

Matches the component list in the HTML sim's detail panel and Table 2 of the FYP1 report.

```mermaid
flowchart LR
  subgraph Sensors
    LT["T-mini Plus LiDAR<br/>TOP · horizontal<br/>10 Hz · 360 rays · 12 m"]
    LF["T-mini Plus LiDAR<br/>FRONT · vertical<br/>10 Hz · 360 rays · 12 m"]
    CAM[Camera]
    GNSS["GNSS + compass<br/>HGLRC M100-5883"]
    ENC["4 × N20 encoders"]
  end
  subgraph Pi["Raspberry Pi 5 · ROS 2 · ONNX Runtime"]
    TN["TerrainNet v3 (INT8)<br/>P(impassable)"]
    PN["PersonNet v3<br/>P(person)"]
    STACK["morphobot stack<br/>localisation · 3-D map · heatmaps<br/>planner · decision · mission FSM"]
  end
  HAT["optional Hailo-8L AI HAT+"] -.-> TN & PN
  FC["SpeedyBee F7/H7 FC<br/>IMU · barometer · ESCs"]
  PICO["RPi Pico<br/>servos · wheel motors"]
  LT --> STACK
  LF --> STACK
  CAM --> TN & PN
  TN --> STACK
  PN --> STACK
  GNSS --> STACK
  ENC --> PICO --> STACK
  FC -- attitude, baro --> STACK
  STACK -- mode, v, yaw rate --> PICO
  STACK -- altitude / velocity setpoints --> FC
```

| Unit | Runs | Rate |
|---|---|---|
| Raspberry Pi 5 | `terrain_net_node` (TerrainNet v3 INT8) and `person_net_node` (PersonNet v3 ONNX + NumPy NMS), ONNX Runtime CPU; optional Hailo-8L | ≥ 5 FPS target (measure at bring-up, [HARDWARE_READINESS.md](HARDWARE_READINESS.md)) |
| Raspberry Pi 5 | `stack_node`: localisation, voxel map, front profile, decision, mission FSM (10 Hz); heatmaps + planner (0.2 Hz) | 10 Hz |
| Flight controller | attitude stabilisation, barometer, ESC control | 1 kHz inner loop |
| RPi Pico | servo PWM (8 × 45 kg·cm), N20 drive motors, encoder counting | 50 Hz |

## 3. Software layers and data flow

```mermaid
flowchart TD
  ST["/scan_top"] --> LOC
  SF["/scan_front"] --> LOC
  OD["odometry · IMU · baro · GNSS"] --> LOC
  LOC["Localisation<br/>EKF (odometry predict, ICP + GNSS update)<br/>altitude filter (LiDAR altimeters + baro)"] --> ASM
  ST --> ASM
  SF --> ASM
  ASM["Scan assembler<br/>T_map_base · T_base_sensor · ray"] --> VOX["Log-odds voxel map (5 cm)"]
  VOX --> MLS["Multi-level surface map<br/>one 2.5-D layer per floor"]
  MLS --> HM["Heatmaps<br/>elevation · clearance · step · roughness<br/>traversability · per-mode feasibility · openings"]
  HM --> PLAN["Multi-modal A*<br/>(cell, floor, mode), energy cost"]
  SF --> PROF["Front side-profile analysis<br/>obstacle · gap · opening · clear-above · flat"]
  CAMN["TerrainNet P(imp)"] --> TG["Temporal gates<br/>EMA + 4-frame confirm + hysteresis"]
  PER["Person detector P(person)"] --> TG
  PROF --> DEC["Mode decision rules"]
  TG --> DEC
  DEC --> FSM["Mission FSM<br/>12 stages + 3-D scan manoeuvres"]
  PLAN --> FSM
  SAFE["Safety supervisor"] --> FSM
  FSM --> CMD["mode · v · yaw rate · altitude"]
```

Two time scales:

- **Reactive (10 Hz):** the front LiDAR side profile plus the gated nets drive the mode decision. This is the sim's
  logic and it reacts within one scan.
- **Deliberative (0.2 Hz):** the accumulated 3-D map is turned into heatmaps and the multi-modal planner computes the
  mode schedule to the goal. It runs on everything seen so far, so it can plan routes the front LiDAR cannot see from
  where the robot is standing, and it produces the path that is reported to the base.

## 4. Coordinate frames and sensor mounts

ROS REP-103 everywhere: x forward, y left, z up; positive pitch is nose **down**. The HTML sim uses three.js
(y up); the conversion is `x_ros = x, y_ros = −z_three, z_ros = y_three` (`morphobot/geometry.py`, `THREE_TO_ROS`).

| Frame | Parent | xyz [m] | rpy [rad] | Source in sim |
|---|---|---|---|---|
| `base_link` | `map` | from localisation | from localisation + IMU | chassis box centre |
| `lidar_top` | `base_link` | (−0.11, 0, 0.073) | (0, 0, 0) | anchor `lidar`, scans the horizontal plane |
| `lidar_front` | `base_link` | (0.20, 0.014, 0) | (π/2, 0, 0) | anchor `lidarF`, `rotation.x = π/2`: scans the x–z plane |
| `camera` | `base_link` | (0.196, −0.035, 0.008) | pitch 6.8° down | anchor `camera`, `fwd.y −= 0.12`, fovY 64° |

`base_link` height above the floor per configuration: drive 0.454 m, crouch 0.362 m, crawl 0.42 m, wheelie 0.52 m
(overall robot height 0.535 m driving and 0.443 m crouched, as `oi.drive` / `oi.crouch` in the sim).

## 5. Decision layer

`morphobot/decision/rules.py`, a port of the sim's `Ck()`. Thresholds are in `configs/morphobot.yaml → decision` and
are identical to the sim's `Ne` object.

```mermaid
flowchart TD
  A{"P(person) ≥ 80 %?"} -- yes --> V["STOP · VICTIM"]
  A -- no --> B{"obstacle ≤ 5 cm?"}
  B -- yes --> C{"gap ≥ 0.535 + 0.03?"}
  C -- yes --> D[DRIVE]
  C -- no --> E{"gap ≥ 0.443 + 0.03?"}
  E -- yes --> F["CROUCH UNDER"]
  E -- no --> G[BLOCKED]
  B -- no --> H{"obstacle ≤ 12 cm?"}
  H -- yes --> I[CRAWL]
  H -- no --> J{"P(impassable) ≥ 85 %<br/>(temporally confirmed)"}
  J -- no --> K[EVALUATING]
  J -- yes --> L{"ceiling opening ≥ 1.19 m?"}
  L -- yes --> M["FLY UP"]
  L -- no --> N{"clear above ≥ 0.80 m?"}
  N -- yes --> O["FLY OVER"]
  N -- no --> P["SCOUT (wheelie)"]
```

**Dual confirmation.** The camera network is consulted only after the LiDAR has measured an obstacle taller than the
12 cm crawl limit, so a false "impassable" frame on flat ground can never start a transformation (unit test
`test_camera_alone_cannot_trigger_flight`). This is how the FYP1 requirement "the robot does not depend only on the
AI model" (I.2.4) is met.

**Safety supervisor** (`decision/safety.py`) runs before take-off and must PASS every check:
stationary, tilt < 10°, battery ≥ flight energy + 20 %, prop clearance from the top LiDAR, opening confirmed,
P(imp) latched by the temporal gate, LiDAR-confirmed obstacle height > 12 cm. A failure puts the robot in HOLD and
logs which checks failed. This implements report III.2.2.

## 6. Mission state machine

`morphobot/decision/mission.py`, a port of the sim's `Rg()`, with the same 12 stages so logs line up with the HTML
timeline.

```mermaid
stateDiagram-v2
  [*] --> street: GNSS fix
  street --> enter: doorway, GNSS lost
  enter --> overhang: CROUCH UNDER and near
  overhang --> scan3d: stopped
  scan3d --> crouch
  crouch --> stand: overhead clear for 1 s
  stand --> rough: CRAWL and near
  rough --> scan3d
  scan3d --> crawl
  crawl --> wheels: flat ahead and under rear wheels
  wheels --> blocked: FLY UP and near
  blocked --> scan3d
  scan3d --> align: centre under the opening
  align --> preflight
  preflight --> lift: all safety checks PASS
  preflight --> preflight: HOLD (log failed checks)
  lift --> scan3d: at altitude, 360° spin
  scan3d --> cross
  cross --> land: floor 1 flat
  land --> search
  search --> scout0: SCOUT and near
  scout0 --> scout: wheelie
  scout --> found: P(person) ≥ 80 %
  found --> report: position + floor sent
  report --> [*]
```

`scan3d` is new. At every stop before a mode change the robot sweeps ±40° in yaw, which turns the vertical front
LiDAR into a 3-D scanner of the obstacle ahead; at the top of the climb it spins 360° in hover. See
[MAPPING_AND_HEATMAPS.md](MAPPING_AND_HEATMAPS.md).

Path following between decisions uses the FYP1 point-to-point law (report Eqs. 15–18) on a look-ahead point of the
path: α = atan2(y_g − y, x_g − x) − θ, ω = K_α α.

## 7. ROS 2 deployment

Package `ros2_ws/src/morphobot_ros` (ament_python). The nodes are thin wrappers that call the same `morphobot`
Python package the simulator validates.

| Node | Host | Subscribes | Publishes |
|---|---|---|---|
| `ydlidar_ros2_driver` × 2 | Pi 5 | USB | `/scan_top`, `/scan_front` |
| `terrain_net_node` | Pi 5 | `/camera/image_raw` | `/terrain/p_impassable` |
| `person_net_node` | Pi 5 | `/camera/image_raw` | `/person/p_person`, `/person/detection` |
| `camera_ros` | Pi 5 | Pi Camera Module 3 (CSI) | `/camera/image_raw` |
| `stack_node` | Pi 5 | scans, `/odom`, `/imu`, `/baro/altitude`, `/gnss/enu`, net outputs, `/morphobot/robot_status` | `/morphobot/cmd_mode`, `/cmd_vel`, `/morphobot/cmd_altitude`, `/morphobot/state`, `/morphobot/map_cloud`, `/morphobot/heatmap/L{k}/*`, `/morphobot/plan` |
| mode executor (to write) | Pi 5 / Pico | `cmd_mode`, `cmd_vel`, `cmd_altitude` | servo sequences, `/morphobot/robot_status` |

The heatmaps are published as `nav_msgs/OccupancyGrid` and the map as `PointCloud2`, so they display in RViz with no
plugins. The mode executor, which turns `cmd_mode` into the servo sequences (kneel → flip → level → spin up), belongs
to the mechanical-control work package; its interface is fixed here.

> The ROS 2 package compiles (`py_compile`) but has **not been run on hardware yet**: there is no ROS installation on
> the development PC. Everything it calls is covered by `tests/` and the closed-loop simulator.

## 8. Code map

```
configs/morphobot.yaml        every constant, traced to the sim variable it came from
src/                          camera model pipeline (TerrainNet v1/v2, person detector, export, benchmark)
morphobot/
  sim/world.py                collapsed building (151 boxes exported from the HTML sim) + ray casting
  sim/sensors.py              2-D LiDAR, odometry/IMU/baro/GNSS, sim stand-ins for the nets
  sim/robot.py                kinematic morphobot (terrain-following, modes, nod/spin, flight)
  localization/icp.py         point-to-line ICP (top LiDAR), IMU levelling
  localization/ekf.py         planar EKF + altitude filter
  mapping/voxel_map.py        2-D scans -> 3-D log-odds voxel map, PLY export
  mapping/multilevel.py       multi-level surface map + all heatmap layers
  mapping/io.py               save / load maps for offline re-planning
  planning/planner.py         multi-modal multi-level A*
  perception/terrain_net.py   ONNX runtime wrapper (calibrated P(imp))
  perception/person_net.py    jetson-inference / torchvision wrapper
  decision/profile.py         front side-profile analysis (port of Kp/Nk/gg)
  decision/rules.py           mode decision tree (port of Ck)
  decision/temporal.py        EMA + confirmation + hysteresis gates
  decision/safety.py          pre-transformation checks
  decision/mission.py         12-stage mission FSM (port of Rg) + scan manoeuvres + heading law
  system.py                   MorphobotStack: one 10 Hz tick of everything
  viz/plots.py                report figures
scripts/run_rescue_mission.py closed-loop simulation of the sim's rescue mission
ros2_ws/src/morphobot_ros/    ROS 2 nodes, launch file, LiDAR parameters
tests/test_core.py            19 tests (geometry, decisions, gates, ICP, mapping, planning)
```

## 9. Fidelity to the HTML sim, and deliberate deviations

**Ported unchanged:** world geometry (all 151 boxes, exported with Node from the sim's own builder), robot
dimensions, LiDAR mounts, rays, range and rate, every threshold in `Ne`, the decision tree `Ck`, the mission stages
`Rg`, the flat-landing test `gg`, the floor-profile bins `Nk`, and the modelled P(imp) / P(person) stand-ins (`Dk`,
`Yk`) used when no camera frames exist.

**Changed, because the sim relies on information a real robot does not have:**

| Sim | Problem on a real robot | Here |
|---|---|---|
| Surface normals and object kinds come from the scene graph | a LiDAR returns ranges only | normals estimated from neighbouring returns; floor vs. obstacle decided geometrically |
| True robot pose | must be estimated | EKF + ICP + LiDAR altimeters; all mapping and decisions use the estimate |
| Flat test ±1.5 cm on every sample | noise-free data only; real estimates spread ±2–3 cm | ≥ 90 % of samples within ±2.5 cm of their median |

**Changed, because they are bugs or gaps in the sim's logic:**

| Sim behaviour | Effect | Fix |
|---|---|---|
| `dGap` = nearest overhead return of any height | indoors the ceiling straight above is always nearest, so the robot crouches as soon as a low beam enters the 2 m look-ahead | distance to the nearest return below driving height |
| crouch exits the first scan the overhead reads clear | a grazing underside that drops out of one scan makes the robot stand up mid-beam | overhead must read clear for 1 s |
| crawl exits when the strip *ahead* is flat | rear legs may still be on the rubble when the wheels unlock | the strip under the rear wheels must also be flat, and no crawl-sized obstacle may remain within 0.6 m |
| robot only moves along x | no heading control: after any yaw manoeuvre it drifts sideways | FYP1 heading law ω = K_α α |
| camera net trusted per frame | one dusty frame at 0.86 starts a transform | EMA + 4-frame confirmation + hysteresis |
| at a tall obstacle the camera has not confirmed (EVALUATING), or a gap too low to crouch under (BLOCKED), the mission keeps cruising at 0.3 m/s | hidden while the stand-in always passes the gate; with the real TerrainNet in the loop the robot drove through the debris wall (the sim has no collisions) | hold the drive motors when the decision is EVALUATING or BLOCKED and near (report Figure 6: "halt drive motors"); BLOCKED measures "near" to the gap. Found with the live-AI sim ([LIVE_SIM.md](LIVE_SIM.md)) |
