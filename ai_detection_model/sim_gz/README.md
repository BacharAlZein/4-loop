# sim_gz: 3-D LiDAR morphobot in Gazebo (AI search design)

Simulation for the next design: two RoboSense Airy hemispherical 3-D LiDARs (top dome up, bottom dome down),
a front RGB camera and an IMU, in randomised two-storey collapsed buildings. It produces auto-labelled training
data for the AI models, and will run them in the loop.

Runs in WSL Ubuntu 24.04 with Gazebo Harmonic (gz-sim 8) and its Python bindings. No ROS needed yet.

New machine setup (about 30 min, mostly downloads):

```powershell
# Windows: Python packages for the AI side, then WSL + Ubuntu (admin prompt)
python -m pip install torch torchvision pillow numpy matplotlib scikit-learn onnx onnxscript onnxruntime tqdm scipy pyyaml pytest opencv-python
wsl --install -d Ubuntu-24.04 --no-launch
wsl -d Ubuntu-24.04 -u root -- bash /mnt/c/<path>/sim_gz/setup_wsl.sh      # Gazebo Harmonic + Python bindings
wsl -d Ubuntu-24.04 -u root -- bash /mnt/c/<path>/sim_gz/fetch_models.sh   # survivor models into the Fuel cache
```

`gpu_env.sh` (sourced by the launch scripts) makes Gazebo render on the GPU through WSL's D3D12 driver instead of
software (llvmpipe), and picks the discrete GPU by name (`SIM_GPU`, default `5500M`). Check with
`GALLIUM_DRIVER=d3d12 glxinfo -B | grep renderer`.

## Run

```bash
# inside WSL, from this folder
python3 tools/make_textures.py            # once: procedural concrete / plaster / brick / tiles / wood / dust
bash run_sim.sh 3                         # building seed 3, with the Gazebo window
bash run_sim.sh 3 headless                # no window: checks every sensor, saves samples to outputs/check_s3
gz topic -t /cmd_vel -m gz.msgs.Twist -p "linear: {x: 0.3}"      # drive (from another WSL terminal)
```

Capture a dataset (world running headless in the background):

```bash
export GZ_SIM_RESOURCE_PATH=$PWD/models
python3 tools/make_world.py --seed 3
gz sim -s -r --headless-rendering worlds/building_s3.sdf &
cd tools && python3 capture_dataset.py --world ../worlds/building_s3 --n 300 --out ../../data/sim_gz/s3
```

## Files

| Path | What it is |
|---|---|
| `models/morphobot_airy/` | the robot (ground configuration): sensors, skid-steer drive, odometry, ground-truth pose |
| `tools/make_world.py` | random building per seed: door, window, slab hole, partitions, low beam, debris pile, tilted slab, rubble 3-15 cm, 2-4 survivors (lying, standing, slumped, 40% partly buried), random textures and lights. Writes the `.sdf` and a `.json` ground truth |
| `tools/make_textures.py` | procedural textures (NumPy only) |
| `tools/check_sensors.py` | sensor rates and one saved sample of each |
| `tools/capture_dataset.py` | teleports the robot to random poses (55% aimed at a survivor) and saves image, person boxes, both clouds, pose |
| `capture_all.sh` | the full dataset: buildings 100-139 x 300 samples (100-131 train, 132-135 val, 136-139 test) |
| `tools/gz_bridge.py`, `run_mission_sim.sh` | sensor bridge for closed-loop missions: the AI on Windows observes Gazebo from any pose |
| `ai/` | the AI models, their training / testing / export, and the search brain (next section) |

## AI (`ai/`, Windows Python: PyTorch, onnxruntime, SciPy)

```powershell
python sim_gz/ai/run_pipeline.py --wait-capture     # everything, in order, after the capture finishes
```

| Script | What it does | Output |
|---|---|---|
| `common.py` | paths, building-level split, camera model, frames, LiDAR loading (self-hits removed) | |
| `build_index.py` | indexes the captured samples; matches each person box to its survivor (distance, posture, buried); flags slivers as `ignore` | `data/sim_gz/index/` |
| `train_survivor.py` | **PersonNet v4**: SSDLite320-MobileNetV3 from v3 weights, Gazebo buildings + Penn-Fudan real photos, rescue augmentations (zoom, dim light, haze, blur, occluders) | `outputs/person_v4/` |
| `eval_survivor.py` | test buildings: v4 vs v3 vs COCO; gate chosen on validation (<= 1 % false alarms per frame); recall by distance, posture, buried, floor, size; miss / false-alarm galleries | `outputs/person_v4/metrics/test_report.md` |
| `export_survivor.py` | ONNX FP32 + INT8, parity check, TensorRT command for the Jetson | `outputs/person_v4/onnx/` |
| `fusion.py` | camera box + both clouds -> survivor 3-D position; multi-view confirmation map; `--eval` measures the error | `outputs/fusion/` |
| `geometry.py` | exact traversability ground truth from the generator: free / crouch / blocked / drop per 5 cm | `data/sim_gz/trav_cache/` |
| `trav_data.py` | BEV input from both Airy clouds (height bands, overhang, free space from the lower Airy) | |
| `train_trav.py` | **TravNet** (BEV U-Net, 1.2 M parameters): train, test against a height-band rule (unsafe rate, missed hazards), ONNX | `outputs/trav_v1/` |
| `realism.py` | the team's v3.1 realism numbers (LiDAR 2 cm + dropout + smoke, odometry / gyro / flight random walks, 100 trials, Wilson interval), one place to change them | |
| `report.py` | INSARAG-style mission report from the robot's own map (victims V-n by floor, distance from entry +-0.8 m, time, opening, area searched) | `..._report.txt` |
| `eval_trav_noise.py` | TravNet (deployed ONNX) on the 1200 test scans with the v3.1 LiDAR noise and smoke dropout, no retraining | `outputs/trav_v1/metrics/noise_report.md` |
| `ceiling.py` | upper Airy -> ceiling map: the building's extent (under a ceiling) and the opening between floors, no plan given | |
| `localize.py` | LiDAR scan matching against the robot's own wall map: position from odometry + Airy, no ground truth | |
| `search_env.py` | fast search environment (exact geometry + the networks' measured error rates); `pose_err` = experimental localisation-error model | |
| `policies.py` | frontier baseline, frontier + 360 deg scan baseline, **AI search** (survivor belief map, next best view, multi-view verification, floor changes) | |
| `bench_search.py` | policies over 100 unseen buildings (seeds 300-399, 1 trial each), every rate with its Wilson 95 % interval; `--recall-scale 0.4` for smoke / dust / darkness | `outputs/search/` |
| `gz_mission.py` | closed loop in Gazebo with the real networks (start `run_mission_sim.sh SEED` in WSL first); `--demo` = live dashboard + MP4 + smooth motion; `--noise 1` (default: v3.1 values, 0 = perfect) / `--no-slam`; `--v16-trace` records the inputs of the real-robot executor for `v16_replay.py`; writes the INSARAG report | `outputs/search/gz_mission_*` |
| `v16.py` | the real v1.6 robot's mode tree, joint angles, servo rate and crawl gait (from the v1.6 simulator); part poses for the 70 exported meshes | |
| `v16_physics.py` | ground-truth physics for the v1.6 model only (never fed to the AI): the world SDF's collision boxes, mesh surface points of every part (2.5 cm), ground fit (tilt, lift, supports over the opening), point-in-box contacts | |
| `v16_exec.py` | `RealRobot`: the real v1.6 robot follows the AI robot's path as a separate, physically checked executor. Every frame is checked against the building; every move (drive line, turn, back-off, transformation, take-off, landing, floor flight) is simulated frame by frame before it is chosen; flights keep 10 cm (5 cm when nothing else fits) from everything; step rule: wheels 5 cm, crawl 12 cm, and after transforming on taller rubble it may only move down off it; hops prefer a pad with 0.6 m of drivable path after it, floor-flight landings a pad it can drive back to the AI's spot from [A] | stats in the mission JSON (`real_robot_physics`) |
| `v16_replay.py` | replays a `--v16-trace` recording of a live mission through `RealRobot` offline (seconds of tuning instead of a 12-minute Gazebo run) | `*_v16physics.json`, plan-view png |
| `run_live_eval.ps1` | live missions over several buildings, simulator restarted for each (`stop_sim.sh` stops it); `-Tag _v31 136 137 138 139` | `outputs/pipeline_logs/gz<tag>_s*.log` |
| `dashboard.py` | mission dashboard: 3-D follow view, robot camera with detections, the robot's map, LiDAR + TravNet, survivor belief, status | `..._dashboard.png`, `.mp4` |
| `run_pipeline.py` | runs all of the above in order, one log per step | `outputs/pipeline_logs/sim_gz_*.log` |

Presentation run (after training):

```bash
bash sim_gz/run_mission_sim.sh 137 --demo          # WSL: demo world = same building + follow camera (tools/make_demo_world.py)
python sim_gz/ai/gz_mission.py --seed 137 --demo   # Windows: dashboard window + outputs/search/gz_mission_s137_ai_search.mp4
```

Add `--gui` to the first command to also open the Gazebo 3-D window. The demo world turns gravity off (the robot is moved
kinematically anyway) so the animated flight through the slab hole does not fall; the robot's own sensors are unchanged.

### Fully automatic: what the robot works out for itself

The building plan (`building_s*.json`) is only used to simulate the sensors and to score a mission. The robot
works out everything else from its own sensors:

| What | How | Measured |
|---|---|---|
| where the building is (search area) | `ceiling.py`: cells under a ceiling the upper Airy has seen; outdoors (no return overhead) never becomes search area | 93% of the floor after one pass, 0-6 cells outside |
| the opening between floors | an enclosed, robot-sized patch where upward beams pass the ceiling height and hit the slab / roof above | real Airy scans, 3 test buildings: within 0.1 m of the true opening |
| is the opening still clear (before descending) | TravNet's drop patch over it, seen from the upper floor (too coarse to *find* an opening: up to 1 m too big, one false patch) | safety check only |
| where to land | scan taken while hovering in the opening; a safe spot with >= 1.5 m2 of drivable floor around it | |
| its own position | odometry (v3.1 noise: 0.1 m/sqrt(m) wheel walk, 0.5 deg/sqrt(s) gyro walk, 0.04 m/sqrt(s) in flight) corrected by `localize.py` scan matching every 0.5 m; a match at the edge of its +-0.4 m window is rejected (a wrong wall); a new floor takes its heading from the outer walls mapped on the other floor | live: 7-17 cm mean, max 37 cm |
| is a sighting a real survivor | 3 sightings, 2 viewpoints 0.5 m apart, inside the building's mapped extent (+0.2 m), mean detector score >= 0.8 | live: 0 false reports in 4 buildings |
| safety under position uncertainty | paths keep 0.15 m extra from hazards where they can (a cost, not a hard limit: doorways stay passable) | |
| the yard outside (test site, from 15/12) | `site_mission.OutdoorMapper`: a LiDAR height rule [A] instead of TravNet (trained only indoors: it calls the street a drop): blocked = returns 0.16-0.55 m high, free = cells a beam crossed below 16 cm on the way to the ground, rubble = returns 5-16 cm; the ceiling map is fed only under a structure (returns 2-6.5 m up within 0.6 m) | site 2137: 0 unsafe moves |
| the entrances and whether it fits through | `site_mission.DoorFinder`: facades = straight lines of returns 2.35-3.0 m high (the wall above the lintels), outward = where the robot stood when it first saw them; an opening = >= 0.7 m of facade that beams cross 1.2-2.0 m high with no return there; open = a lane >= 0.75 m wide in the 0.25-1.8 m in front, blocked = that area seen without one [A] | site 2137: west door blocked by debris, south door A open (every live run) |
| where the REAL robot drives, crouches, flies over or must not go (from 16/12) | `modes.py`: the v3.1 decision tree (as `live_transitions.py`) on every 10 cm cell within 3.5 m, from both Airy clouds at every scan, with votes (>= 2 scans, >= 30 %): DRIVE / CROUCH (overhang 0.473-0.565 m) / CRAWL (5-12 cm) / FLY (taller, >= 0.8 m free above) / NOGO (rubble under a beam, overhang < 0.473 m) / WALL (anything 1-2 m up). The planner may cross FLY cells in the air (slowly: x 12 the driving time, + 5 s up and 5 s down), takes off within 0.30 m of them and lands >= 0.60 m past them; from the air (0.6 m up) the lower Airy sees the floor behind the obstacle (blind band from the ground) and maps it by the same rule. Never over a possible survivor (1 m) | sites 3138 / 3139: the real robot's mode changes all at the designed barriers |
| when to go back, and which way | `site_mission.SiteMission`: back to base when the search is complete or when the time left only just covers the way back (driving time along the planned path x 1.25 + 45 s, a flight down included); the quickest known way, through any door | 100 buildings: 100 % back at the start, search results unchanged |

Fusion fix: a LiDAR cluster more than 1 m beyond where the box's bottom edge meets the floor is the wall *behind* a
partly hidden survivor; the locator then takes the cluster at the expected distance or the floor estimate
(test boxes: p90 error 0.90 -> 0.81 m, within 1 m 91.3% -> 92.8%).

### Results

Realism and reporting follow the team's v3.1 simulator (`realism.py`, all values [A] as in v3.1's table):
LiDAR range noise 2 cm in total (Gazebo adds 1 cm, the mission the rest along each beam) + 1 % beam dropout,
wheel-odometry random walk 0.1 m/sqrt(m), gyro heading walk 0.5 deg/sqrt(s), 0.04 m/sqrt(s) per axis in flight.

Live closed loop in Gazebo, final code (`run_live_eval.ps1 -Tag _v31 136 137 138 139`: the 4 test buildings, real
PersonNet / TravNet / fusion / scan matching, v3.1 noise, no building plan, start inside the door):

| Building | Found | False reports | Unsafe steps | Position error mean / max | Mission |
|---|---|---|---|---|---|
| 136 | 2/2 | 0 | 2 | 9 / 20 cm | 553 s |
| 137 | 3/3 | 0 | 0 | 17 / 37 cm | 572 s |
| 138 | 2/2 | 0 | 1 | 14 / 27 cm | 852 s |
| 139 | 2/2 | 0 | 10 | 7 / 17 cm | 549 s |
| **all** | **9/9** | **0** | **13** | | |

Every mission found the opening itself, flew up and back down on its own decision and ended the search itself
(SEARCH COMPLETE in its report, `gz_mission_s*_ai_search_v31_report.txt`). Unsafe steps are counted where the robot
really drove (true pose); each is logged with its place and what the robot's map said (`unsafe_log` in the JSON).
10 of the 13 are one leg in s139 where TravNet called a blocked strip free (position error < 15 cm then): a map error,
not localisation. With the old drift model (3 % of distance + 1.5 deg/m) the same buildings gave 9/9, 0 false, 8 unsafe,
18 / 47 cm.

What the v3.1 noise exposed: the old model drifted slowly and steadily; v3.1's random walk is larger over short legs
(7 cm per 0.5 m instead of 1.5 cm). On the first scans after flying up, the floor-1 wall map is only one or two
scans, and the matcher accepted a wrong wall 50 cm away (at the edge of its search window): the whole upper-floor map
then sat 0.5-1.3 m off, and the robot drove into the opening it had mapped from below (first v3.1 runs: 42 unsafe
steps over the 4 buildings, the worst 70 cm into the opening). Fix: reject a match at the window edge (`localize.py`); the move from hovering to landing uses
the flight drift, not wheel odometry. TravNet with the v3.1 LiDAR noise, offline on the 1200 test scans: mIoU (<2 m)
0.703 -> 0.715, unsafe rate 0.071 -> 0.066 (no change); with smoke 0.3 (19 % dropout) 0.710 / 0.067
(`outputs/trav_v1/metrics/noise_report.md`).

Fast benchmark, 100 unseen buildings (seeds 300-399, 1 trial each, as v3.1's 100-trial batch), 15 min budget, no
building plan, every rate with its Wilson 95 % interval (`outputs/search/bench_report_v31*.md`). Success = everyone
found, 0 false confirmations and 0 unsafe steps:

| Policy | Success, normal | Survivors found | Success, recall x0.4 | Survivors found x0.4 | No false confirmation (both) |
|---|---|---|---|---|---|
| frontier | 69% [59-77] | 83% [78-87] | 25% [18-34] | 57% [51-62] | 100% [96-100] |
| frontier + 360 deg scan | 76% [67-83] | 87% [83-91] | 46% [37-56] | 72% [67-77] | 100% [96-100] |
| AI search | **90% [83-94]** | **97% [95-99]** | **86% [78-91]** | **97% [95-99]** | 100% [96-100] |
| AI search, natural motion (13/12) | 88% [80-93] | 97% [95-99] | 82% [73-88] | 96% [93-98] | 100% [96-100] |
| **AI search, final (default from 14/12)** | **90% [83-94]** | 96% [93-98] | **84% [76-90]** | 94% [91-96] | 100% [96-100] |

Final settings (14/12/2026, `bench_report_v18*.md`, chosen for the smooth presentation videos): the floor change gets
the same distance discount as the views and a third one must be 3 x better than searching on (floor changes per
mission 3.1 -> 2.0), no flight to a floor that already counts as searched, upstairs the detected opening is never
planned over, the nearest open detection is checked first, no belief left near a confirmed survivor, stop with
< 10 % of the belief left. **0 unsafe steps** in both conditions (5-7 before); 1-2 % fewer survivors found. Live
(`gz_mission_s137_ai_search_v18d.*`): 3/3, 0 false, 0 unsafe, search complete at 283 s, error 9 cm, the real robot
4 short crawls, 0 hops, 1 floor flight, 0 collisions; scenario 1137 (137 + a 15 cm ridge across floor 0,
`gz_mission_s1137_ai_search_v18c.*`): 3/3 in 234 s, the LiDAR rule flies the real robot over the ridge.

Test site 2137 (15/12/2026, `ai/site_mission.py`; building 137 in a yard, the robot put down on the team's base
pad 6.5 m west of it, entrances not given): it marks the west door blocked (a 0.5-1 m heap, no lane), surveys round
the SW corner, checks the opening in the south wall, goes in at T+0.7 min, searches with the unchanged policy and
drives back. `gz_mission_s2137_ai_search_site2.*`: 3/3, 0 false, 0 unsafe, search complete at 349 s, back on the
pad at 378 s (way back 29 s, out through the south door), 129 m, position error 30 / 60 cm (mean / max: the yard has
few walls to match), real robot 0 collisions, 2 floor flights, 0 unresolved. `_site_battery.*` (`--battery 300`):
the reserve sends it back from floor 1 at 158 s, it flies down and is on the pad at 240 s (60 s spare), 2/3 found
(the third is upstairs where it had not looked yet), 0 false, 0 unsafe. Benchmark with `--return-base`
(`bench_report_rtb.md`, 100 buildings): the search results are the same as the final settings (success 90 %
[83-94], 96 % found, 0 false, 0 unsafe), 100 % [96-100] back at the start within the budget, way back 48 s on
average (longest 126 s), 4 returns forced by the reserve (all 4 had found everyone). `_site.*` is an earlier take
of the same mission (map view cut off at the yard): not for the presentation.

Test sites 3138 / 3139 (16/12/2026, designed barriers, `make_world.py` `SITES`): two buildings in a yard whose
barriers make the real robot crouch or fly, outside to get in and inside to go on. Buildings 138 / 139 are tidied
(rubble chips 0.6-1.4 cm, the debris pile a solid 1.2-1.6 m heap, no tilted slab), so that no mode change happens
anywhere else. 3138: base north; door A behind a lintel fallen 0.6 m in front of it (underside 0.50 m: crouch), door B
and the west door buried; inside the beam (crouch) and a 0.36-0.42 m debris ridge wall to wall across the east room
(fly over). 3139: base east; the east door behind a U of 0.40-0.45 m debris 2.4 m deep (fly over to get in), the
south and west doors buried; inside a beam fallen across the partition doorway (crouch). `v16_replay.py` matches
every mode change of the real robot to the barriers in the world's JSON (`site.barriers`; a floor flight to the slab
opening) and prints any other as NOT AT A BARRIER. `gz_mission_s3138_ai_search_rec5.*`: 2/2, 0 false, 0 unsafe, in
at T+0.4 min under the lintel, V1 at T+0.5 min, over the ridge once, V2 at T+1.9 min, floor 1 searched, back over the
ridge and out under the lintel, on the pad at 440 s (way back 35 s), 139 m, position error 27 / 56 cm; real robot: 9
mode changes, all at a barrier (lintel 2, beam 3, ridge 2, slab opening 2), all by the LiDAR rule, 4,486 frames, 0
collisions, 0 contact hops or crawls, 0 unresolved. Earlier takes of 3138 (`_rec` to `_rec4`, kept local) are not
for the presentation: 1 m flights beside the ridge after a look, two contact crawls (a doorway turn, a turn between
the lintel and the facade), a buried survivor not confirmed (1/2), a 0.6 m "held up" flight; all fixed since (see
`docs/SESSION_HISTORY_2026-12-13.md`, 16/12). `gz_mission_s3139_ai_search_rec.*`: 2/2, 0 false, 0 unsafe; it finds the east
door behind the U, flies up over the debris to look and lands inside the U, in at T+0.8 min; V1 at T+0.8 min, V2 at
T+1.2 min (crouching under the fallen beam into the west room), floor 1 searched, back on the pad at 470 s (out over
the U, way back 68 s), 157 m, position error 15 / 27 cm; real robot: 8 mode changes, all at a barrier (U 2, beam 4,
slab opening 2), all by the LiDAR rule, 4,610 frames, 0 collisions, 0 contact hops or crawls, 0 unresolved.

Natural-motion settings (`AISearchPolicy` defaults since 13/12/2026, chosen for the presentation video): a stop costs
6 s and a half turn before setting off 4 s, no 0.1-1 m shuffles, 2 second looks per detection, a 360 deg scan only
when it is 2.5 x better than one look, stop with < 6 % of the belief left. Normal sensing: same survivors found and
everyone found in 93 % of buildings (as before), everyone found after 175 s instead of 197 s, missions 555 s instead
of 725 s, 0.1 instead of 19 scans per mission. With the detector at 0.4 x recall it loses the extra looks of the
scans: everyone found in 89 % instead of 93 %. The rows above are the earlier settings (`stop_s=2, min_move=0,
verify_max=3, turn_s=0, spin_bias=1, done_fraction=0.03`). Live, building 137 (`gz_mission_s137_ai_search_v17.*`):
3/3, 0 false, last survivor at 115 s (158 s before), search complete at 391 s (527 s), position error 9 / 27 cm,
the real robot 0 contact / 0 over the opening / 0 rule frames, the LiDAR rules caught 7 of 7 fly-overs.

The AI search found everyone in 93% of buildings (both cases) and never reported a false survivor; its failures to
"succeed" are unsafe steps (6 and 7 in 100 buildings, 5-7 % of missions). The 40-building results below are the
same code on seeds 300-339 (`bench_report_auto*.md`; `bench_report_fix*.md` = with the plan given):

| Policy | Found, normal sensing | All found | Found, recall x0.4 | All found | Unsafe moves (normal / x0.4) |
|---|---|---|---|---|---|
| frontier | 84% | 75% | 63% | 35% | 0 / 0 |
| frontier + 360 deg scan | 90% | 85% | 74% | 52% | 0 / 0 |
| AI search | 97% | 95% | 97% | 95% | 5 / 3 |

With the plan given, the AI search found 98% (normal) and 97% (x0.4); without it, 97% and 97%: working everything
out from its own sensors costs about one survivor in a hundred. The fast benchmark uses the exact position; `--pose-err` (a slowly varying offset of the
whole map) is experimental: it smears walls in a way real scan matching does not, so localisation is judged on
the live runs above.

The detector sees well only up close (recall 98% under 2 m, 32% at 4-6 m), so exploring once is not enough: the AI
search keeps a map of where a survivor could still be and goes back closer to look.

Search rules that matter (search_env.py, policies.py):
* a sighting within 1.5 m (one body length) of a confirmed survivor is the same person, so nobody is reported twice
  (cost: two survivors lying closer than 1.5 m count as one);
* cells the robot has driven over stay traversable and its own track is always a way back, so a wrong scan cannot
  box it in (only the exact track: trusting a 0.3 m band erased wall edges and caused unsafe moves);
* a viewpoint (0.4 m, 30 deg) is counted once: a detector looking again from the same spot repeats its mistake;
* just after a flight, flying straight back must promise twice as much (no ping-pong between floors).

Known limits:
* TravNet was trained only inside buildings and calls the street outside a drop, so live missions start just inside
  the doorway (where the operator puts the robot down); outdoor/entrance captures are needed to start on the street.
* PersonNet sometimes fires on a wooden beam (score ~0.6-0.9); the 0.8 mean-score rule stops it being reported, but
  that rule rests on 9 survivors and 2 false clusters: hard-negative training on beams is the real fix.
* motion is still kinematic (teleport + animation) and odometry noise is simulated (v3.1 values, all [A]); real
  wheel / IMU odometry and the CAD robot with joints come next. The fast benchmark has no motion noise (exact pose):
  localisation is judged on the live runs.
* the report's +-0.8 m victim location error is the fusion p90 on test boxes combined with ~0.2 m localisation;
  the camera cannot tell live from deceased (INSARAG L / D is left to the rescuers).

## Sensors (Gazebo topics)

| Topic | Sensor | Notes |
|---|---|---|
| `/lidar_top/points` | Airy, dome up | ceiling, holes, windows, walls |
| `/lidar_bottom/points` | Airy, dome down (rolled 180 deg) | floor, rubble, gaps, drops |
| `/camera` | RGB 640 x 360, 96 deg, pitched 6.8 deg down | |
| `/camera_boxes` | 2-D boxes of labelled objects (label 1 = person), visible part only | simulation-only label source |
| `/imu`, `/odom`, `/ground_truth` | IMU 100 Hz, wheel odometry, true pose | |
| `/cmd_vel` | drive command | |

The Airy runs at 32 x 450 points per sweep for development (integrated graphics); the real sensor is 96 x 900
(`make_world.py --full-res`). On the development laptop (Intel Iris Xe) the sim runs at about 65% real time.

## Findings so far

- **LiDAR blind band.** Each Airy covers a 90 deg hemisphere, so with both mounted flat the lower one sees only below
  its own height (0.19 m above the floor) and the upper one only above 0.41 m: nothing between 0.19 and 0.41 m is
  measured directly, which is exactly the height of debris that stops the robot. TravNet infers it from context
  (a return from the lowest ring already means "taller than a step"), but on the robot consider tilting the lower
  Airy 10-15 deg nose-up, or let the front camera cover that band.
- With a 96 deg lens at the planned mount, the 0.20 m front wheels fill about a quarter of the image (left and
  right edges). On the robot: mount the camera higher or further forward, or use a narrower lens.
- The available human models are all modelled standing; survivors are laid down by rotating them, with the floor
  contact computed from the measured mesh bounds (`PEOPLE` in `make_world.py`).
