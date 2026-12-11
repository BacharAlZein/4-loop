# From two 2-D LiDARs to a 3-D map, heatmaps and a path

The morphobot carries two YDLIDAR T-mini Plus units (sim: "2 × T-MINI PLUS · 10 Hz"). Each one measures a single
plane: 360 rays per revolution, up to 12 m. This document explains how the system turns those two planes into a 3-D
model of a collapsed building, how the heatmaps are computed from it, and how the path and mode schedule are planned
on them. The code is in `morphobot/mapping/` and `morphobot/planning/`.

- [1. The two scan planes](#1-the-two-scan-planes)
- [2. Sweeping the planes through space](#2-sweeping-the-planes-through-space)
- [3. Scan assembly](#3-scan-assembly)
- [4. Log-odds voxel map](#4-log-odds-voxel-map)
- [5. Multi-level surface map](#5-multi-level-surface-map)
- [6. Heatmap layers](#6-heatmap-layers)
- [7. Multi-modal path planning](#7-multi-modal-path-planning)
- [8. Results in the simulated mission](#8-results-in-the-simulated-mission)
- [9. Open-source references](#9-open-source-references)

## 1. The two scan planes

| LiDAR | Mount | Plane | What one scan shows |
|---|---|---|---|
| TOP | on the chassis lid, 7.3 cm above `base_link` | horizontal | walls, columns and doorways at ~0.53 m height: a 2-D floor plan; used for ICP localisation |
| FRONT | on the nose, rolled 90° | vertical (x–z) | a 360° side profile: floor ahead and behind, obstacle faces, ceiling, holes in the ceiling |

One scan from either sensor is 2-D. The third dimension comes from **moving the plane**.

## 2. Sweeping the planes through space

None of these needs extra hardware; they reuse the robot's own degrees of freedom.

| # | Sweep | How | What it adds | Where in the code |
|---|---|---|---|---|
| 1 | **Push-broom** | drive forward; the vertical FRONT plane slides along the path | a dense centre-line strip: floor heights, obstacle heights, ceiling, openings | always on |
| 2 | **Body nod** | hip-pitch servos tilt the chassis 0 → 10° → 0 every 4 s while driving | the TOP plane cuts the floor along a full-width line at distance h / tan θ (2.9 m at 10°, 6 m at 5°) | `SimRobot.nod_*`, `Command.nod` |
| 3 | **Yaw sweep** | at each decision stop, turn ±40° in place (skid steer) | the FRONT plane fans out into a 3-D wedge of the obstacle ahead: beam underside, block widths, opening edges | `MissionFSM._start_sweep` |
| 4 | **Hover spin** | 360° yaw in hover at the top of the climb | the FRONT plane becomes a rotating 3-D scanner: a full scan of the new floor | state `lift → scan3d` |
| 5 | **Altitude sweep** | climbing / descending in UAV mode | the horizontal TOP plane passes through every height: a vertical stack of floor plans | automatic in flight |

Sweeps 3 and 4 are the classic "rotating 2-D LiDAR = 3-D scanner" construction, with the robot itself as the
rotation stage. Sweep 2 is a "nodding LiDAR", with the hip servos as the nodding mechanism.

**Ablation (simulated mission):** turning the body nod off reduces the mapped drivable floor on the ground level from
16.8 % to 13.0 % of the map area (−23 %), and increases unknown area from 65.6 % to 69.2 %. The mission still
succeeds, because the yaw sweeps already provide the 3-D detail at the places where decisions are taken.

## 3. Scan assembly

Every beam endpoint is placed in the map with the estimated robot pose at capture time (the `laser_assembler`
principle):

```
p_map = T_map_base(t) · T_base_sensor · [ r cos a,  r sin a,  0 ]ᵀ
```

- `T_map_base(t)`: x, y, yaw from the EKF (wheel/leg odometry, TOP-LiDAR ICP, GNSS outdoors); z from the altitude
  filter; roll, pitch from the flight controller's IMU.
- `T_base_sensor`: fixed mount transforms (`configs/morphobot.yaml → sensors.lidar`).

**Range gate.** Height error grows with range: a 0.2° attitude error is 3.5 cm of height at 10 m, which is enough to
fake a 5 cm step. Only returns within 6 m enter the map (`mapping.max_hit_range`); far returns still mark the space
in front of them as free, and the robot re-observes those surfaces from closer as it advances. ICP still uses the full
12 m.

## 4. Log-odds voxel map

5 cm voxels over the mission volume (17 × 7 × 6.6 m = 6.3 M voxels, 25 MB). Each voxel stores a log-odds value
(Hornung et al., OctoMap, 2013):

```
L(v) ← clamp( L(v) + l_hit )     the voxel containing a beam endpoint          l_hit  = +0.85
L(v) ← clamp( L(v) + l_miss )    every voxel the beam passed through           l_miss = −0.40
occupied: L > 0.6        free: L < −0.3        unknown: otherwise              clamp [−2.0, 3.5]
```

Free space is carved by sampling each beam every 5 cm, up to one voxel short of its endpoint. A voxel hit and passed
in the same scan counts as a hit.

Each voxel also keeps

- the **mean z of its hits**, so surface heights are not quantised to 5 cm (essential: the drive/crawl threshold is
  itself 5 cm);
- a **seen-from-below** count: hits made by an upward-pointing beam. This separates a ceiling or beam underside
  (crouch under it) from a slice of a wall seen side-on (cannot pass).

Cost: 3.8 ms per scan (p95 5.7 ms) on the development laptop CPU (`outputs/benchmark.json`); two LiDARs at 10 Hz use ~8 % of one core.

## 5. Multi-level surface map

A single elevation map (one height per x–y cell, as in ETH's `elevation_mapping`) cannot represent a building with two
floors. The system uses a **Multi-Level Surface map** (Triebel, Pfaff & Burgard, IROS 2006): one 2.5-D layer per floor
*k*, at nominal height `base_k = 3.0·k` m. The floor index comes from barometric floor counting, as in the sim
("barometer +3 m").

For every x–y column and every level, the voxel column is scanned upward:

1. **Ground**: top of the highest occupied run that *starts* within [base_k − 0.30, base_k + 0.15]. That is the floor,
   or anything standing on it that was seen as one run (blocks, steps). Its height is the mean hit z of the run's top
   voxel.
2. **Ceiling**: the first occupied voxel above the ground run. It is treated as an **overhang** if it was seen from
   below (dilated ±10 cm, so a beam's face joins its underside) *or* if free space was observed between it and the
   ground. Otherwise it is a **wall slice** and the cell is blocked.
3. **Clearance** = ceiling − ground.
4. Cells with no ground but with occupied voxels in the body band (0.10–0.60 m), and no free space observed beneath
   them, are **side obstacles**: walls, columns, piles.

**Inpainting.** Each nod angle lays one line of floor hits, and the lines land 0.2–0.9 m apart, so 5 cm cells between
them can stay empty. As in `elevation_mapping_cupy`'s inpainting layer, holes within 15 cm of observed ground are
filled with the median of their observed neighbours; clearance takes the neighbours' minimum, which is conservative.
Inpainted cells are flagged (`layers.npz → L*_inpainted`).

## 6. Heatmap layers

Computed per level at 5 cm (`morphobot/mapping/multilevel.py`); figures in `outputs/mission/heatmaps_level{0,1}.png`;
arrays in `outputs/mission/layers.npz`.

| Layer | Definition | Used for |
|---|---|---|
| elevation | ground height (3 × 3 NaN-median filtered against ±1 cm range noise) | everything below |
| clearance | ceiling − ground, minimum over the **body** footprint (r = 0.15 m: chassis + top LiDAR) | drive / crouch / crawl height tests |
| step | max − min elevation over the **wheel** footprint (r = 0.31 m) | drive ≤ 5 cm, crawl ≤ 12 cm |
| slope | arctan ‖∇ elevation‖, degrees | drive / crouch ≤ 20° |
| roughness | standard deviation of elevation in a 25 cm window | traversability |
| traversability | t = 1 − (0.3 s/s_crit + 0.5 h/h_crit + 0.2 r/r_crit), t = 0 if any ratio > 1 | ETH-style continuous score, published for RViz |
| ok_drive | step ≤ 0.05 m, clearance ≥ 0.565 m, slope ≤ 20°, no side obstacle in the footprint | planner |
| ok_crouch | step ≤ 0.05 m, clearance ≥ 0.473 m, slope ≤ 20° | planner |
| ok_crawl | step ≤ 0.12 m, clearance ≥ 0.565 m (no slope test: crawling exists to step over edges) | planner |
| air_ok | no occupied voxel 0.35–1.05 m above the surface over the flight footprint (1.19 × 1.23 m), and free space observed there | planner (FLY) |
| open_up | the whole column from this floor to 1.05 m above the next is free over the flight footprint, the slab band was seen *through*, and slab exists within 1 m on ≥ 3 of 4 sides (a hole **in** a ceiling, not open sky) | planner (FLY UP) |
| mode_map | cheapest feasible mode per cell: drive < crouch < crawl < fly-only < blocked; unknown if ground was never observed | figures, RViz |

The thresholds are the sim's (`Ne`, `oi`, `Ik`). Two design notes:

- The overhead test uses the body footprint, not the wheel track, because the arms sit below the body. This matters:
  the sim's beam leaves only 7 mm of margin (underside 0.480 m vs. 0.443 + 0.03 = 0.473 m), and a minimum over the
  full wheel track of noisy clearances fails it.
- The opening test requires the flight footprint plus margins (0.79 + 2 × 0.20 by 1.03 + 2 × 0.10 m) to fit in the
  hole. The sim's opening is 1.6 × 1.4 m, so the valid centres form a small region (about 0.2 × 0.1 m), and the
  planner and the `align` state both target it.

## 7. Multi-modal path planning

`morphobot/planning/planner.py`. State `s = (level k, cell i, j, mode m)`, with m ∈ {drive, crouch, crawl, fly} on a
10 cm grid. A coarse cell is usable for a mode if some 5 cm cell in it was seen usable and none is known to be
unusable.

**Edge costs** are energy in joules, from the sim's battery model (idle 25 W, 9 g/W hover efficiency, 3.9 kg):

| Edge | Cost |
|---|---|
| move within mode m | d · P_m / v_m: drive 90 J/m, crouch 125 J/m, crawl 3 170 J/m, fly 1 530 J/m |
| switch mode in place | t_switch · P (servo motion at 60°/s): drive ↔ crouch 1 s, drive ↔ crawl 2 s, drive ↔ fly 6.5 s |
| climb one floor (fly, where open_up) | 3 m / 0.4 m/s · P_fly |
| take-off / landing | only where ok_drive and air_ok (stand, then rise; the sim's "flat floor → land") |
| unknown cells (optional) | × 2.5, ground modes only |

**Drive-first policy.** On energy alone the planner flies over the 10 cm blocks: crawling costs ~3.2 kJ/m against
~1.5 kJ/m flying. The FYP1 report's policy is that flight is used only when ground movement is not enough, and flying
in a dusty corridor carries collision and prop-wash risk. Flight edges are therefore weighted by
`fly_risk_factor = 2.0` in the search, so the robot flies only where flying at least halves the cost of the best
ground option. Reported energies are always the unweighted physical estimate.

A\* uses the admissible heuristic `h = straight-line distance × cheapest J/m + |Δlevel| × climb energy`.

**Result on the final simulated map** (start → floor-1 goal, `outputs/mission/plan.png`):

```
DRIVE 4.5 m → CROUCH 0.9 m → DRIVE 0.8 m → CRAWL 1.7 m → DRIVE 1.1 m → FLY UP → FLY 4.9 m → DRIVE 0.5 m
≈ 19 kJ (5.2 Wh, 4.7 % of the 111 Wh pack), ≈ 105 s
```

This is the same mode sequence the HTML sim's mission performs, but here it is **derived from the map** rather than
scripted. Baselines on the same map:

| Allowed modes | Result | Shows |
|---|---|---|
| drive, crouch, crawl | no path | floor 1 is unreachable without flight |
| drive, fly | no path | the 0.48 m beam cannot be flown under (air_ok fails), so crouching is necessary |
| all four | path above | every mode is used where it is needed |

During the mission the planner re-runs every 20 s on the map built so far:

| t [s] | robot x [m] | schedule to the floor-1 goal | energy [kJ] |
|---|---|---|---|
| 20 | −4.89 (before the beam) | no path: nothing above the ceiling has been seen yet | — |
| 40 | −2.73 (crawling) | CRAWL 0.9 → DRIVE 0.8 → FLY UP → FLY 4.2 → DRIVE 1.6 | 14.7 |
| 60 | −2.10 | CRAWL 0.3 → DRIVE 0.9 → FLY UP → FLY 4.2 → DRIVE 1.5 | 12.8 |
| 80 | −1.23 (under the opening) | DRIVE 0.3 → FLY UP → FLY 4.2 → DRIVE 1.2 | 11.4 |
| 100 | in the air above floor 1 | FLY 2.3 → DRIVE 0.4 | 6.6 |
| 120 | 0.88 (landed) | DRIVE 0.6 | 0.05 |

By t = 40 s the upward rays of the front LiDAR have already passed through the opening, so the planner knows the
hole and the free air above it before the robot gets there (unseen floor-1 ground is allowed optimistically, with the
×2.5 penalty).

## 8. Results in the simulated mission

`python scripts/run_rescue_mission.py` runs the closed-loop mission: estimated poses only, sensor noise on.

| Output | Content |
|---|---|
| `map_section.png` | vertical cut through the 3-D map along the corridor: beam, blocks, ceiling slab with its opening, floor 1, sloped debris, sagging slab, floor-1 wall, plus the robot trajectory by mode |
| `map_3d.png`, `occupied_voxels.ply`, `cloud.ply` | the reconstructed 3-D environment (PLY opens in CloudCompare, MeshLab, Open3D) |
| `heatmaps_level0.png`, `heatmaps_level1.png` | the six layers of §6 per floor |
| `plan.png`, `plan.json` | the multi-modal path and its segments |
| `timeline.png` | stages, gated P(imp), P(person), mode, height, battery |
| `localisation.png` | estimated vs. true trajectory, error over time |
| `summary.json`, `events.json`, `telemetry.csv` | all numbers |

See [AI_MODELS.md](AI_MODELS.md) for the camera networks and [PROCESS.md](PROCESS.md) for how to run everything.

## 9. Open-source references

These projects implement the same ideas at full scale on ROS. They are the recommended upgrade path once the robot
runs ROS 2.

| Project | Relation to this design |
|---|---|
| YDLIDAR `ydlidar_ros2_driver` — github.com/YDLIDAR/ydlidar_ros2_driver | driver for the T-mini Plus (used in the launch file) |
| `laser_assembler` — github.com/ros-perception/laser_assembler | assembling 2-D scans into 3-D clouds with TF (§3) |
| OctoMap — github.com/OctoMap/octomap | probabilistic log-odds 3-D occupancy (§4) |
| ANYbotics `elevation_mapping` and `grid_map` — github.com/ANYbotics | robot-centric elevation maps and layered grid maps (§5–6) |
| `elevation_mapping_cupy` — github.com/leggedrobotics/elevation_mapping_cupy | GPU elevation mapping with traversability and inpainting layers (Jetson-capable) |
| `traversability_estimation` — github.com/leggedrobotics/traversability_estimation | slope / step / roughness traversability filter (§6) |
| `slam_toolbox` — github.com/SteveMacenski/slam_toolbox | 2-D SLAM with loop closure for the TOP LiDAR (replaces scan-to-keyframe ICP) |
| Nav2 — github.com/ros-navigation/navigation2 | costmaps and planners for ground-mode navigation |
| jetson-inference — github.com/dusty-nv/jetson-inference | TensorRT SSD-MobileNet-v2 person detection on the Jetson Nano |

Papers: Triebel, Pfaff, Burgard, "Multi-Level Surface Maps for Outdoor Terrain Mapping and Loop Closing", IROS 2006 ·
Hornung et al., "OctoMap", Autonomous Robots 2013 · Fankhauser et al., "Probabilistic Terrain Mapping for Mobile
Robots with Uncertain Localization", RA-L 2018 · Wermelinger et al., "Navigation Planning for Legged Robots in
Challenging Terrain", IROS 2016 · Censi, "An ICP variant using a point-to-line metric", ICRA 2008.
