# Session history: FYP2 AI work, 12-13 Dec 2026 (Ali)

A handover of one long working session, so another session (or a teammate) can continue without the chat.
Read `Instruction.md` and `PROJECT_KNOWLEDGE.md` at the repo root first: they are the source of truth. This file
only adds what happened in this session and what is still open.

Deadline: **15/12/2026, 23:59 Beirut time.**

## 1. Rules that applied all session

- Edit only inside `ai_detection_model/`. `morphobot-v3.1/` is read-only (Bashar's simulator).
- Do not touch `tracker/tasks.json` unless Ali says so.
- Never invent specs; mark assumptions **[A]**; report anything out of date instead of silently changing it.
- Git: everyone pushes to `main`. `git pull --rebase origin main` first, then `git push origin main`.
  Commit messages end with `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`.
- Large data stays local (see §6). Decision of 12/12: keep the Gazebo AI robot's size, no TravNet retraining.

## 2. What was done (all pushed unless marked)

### 2.1 FYP2 report and slides
- Ali's key FYP2 hardware: **Pixhawk 6X, Jetson Nano, Raspberry Pi 5 / ESP32-S3, 2 × RoboSense Airy 3-D LiDAR**.
  FYP2 is shown in simulation, not built (cost and the situation in Lebanon).
- `docs/report/FYP2_Report.docx` / `.pdf` (84 pages), built from `FYP1.docx` (repo root, the team's FYP1 report)
  by a builder script that lived in the session scratchpad (temporary folder, may be gone).
  Revised budget (Table III.2): about **$4,738**, 4,220-4,620 g (FYP1: $2,145).
- `docs/report/FYP2_Presentation_Script.md`: 34 slides for Claude in PowerPoint, following the official FYP2
  outline (Introduction, Planning, Design, Implementation, Conclusion, previous courses, References), with image
  slots. Placeholders marked [team]: BAU course names (slide 32), milestone dates (slide 7), CAD render,
  M4 / ATMO photos, tracker screenshot.
- Figures: `docs/report/figures/` (generators in `docs/report/tools/`).

### 2.2 Real v1.6 robot physics in Gazebo (`sim_gz/ai/v16*.py`)
- The AI robot (1.04 × 0.68 m box) plans; the real v1.6 robot (70 exported meshes) follows its path as a separate
  executor, `RealRobot` in `v16_exec.py`. Every frame: about 13.6 k mesh surface points against the world's
  collision boxes. Every move is simulated before it is chosen.
- v3.1 rules: step 5 cm (wheels), crawl 12 cm, flight clearance 10 cm (5 cm only if nothing else fits).
  New [A]: after transforming on taller rubble it may move down off it, never onto anything higher.
- Also: bounded pad search, stance lookahead (0.6 m), 12-frame dwell before going back to wheels, dog-leg flights.
- `v16_replay.py` replays a recorded mission trace offline (minutes instead of a 45-min Gazebo run).

### 2.3 Final live recording (13/12, building 137, `outputs/search/gz_mission_s137_ai_search_v16phys.*`)
- 3/3 survivors, 0 false reports, search complete at 527 s, 136 m, 2 automatic floor changes, 1 unsafe step,
  position error 23 cm mean / 43 cm max.
- Real robot: 8,039 frames, 0 collisions, 0 frames over the opening, 0 rule breaks, 0 unresolved.
- LiDAR monitor: caught 7/10 fly-overs, 26/33 crawls, 0 false events.
- Replays of 3 recorded missions (10,101 / 12,383 / 10,450 frames): all zeros.
- The mp4 (194 MB) is local only.

### 2.4 Other results to quote (from `sim_gz/README.md`)
- 4 test buildings, live Gazebo (136-139): 9/9 survivors, 0 false, 13 unsafe steps (10 in s139).
- Fast benchmark, 100 unseen buildings (300-399): AI search 90 % success (Wilson 83-94 %), 97 % survivors
  found; frontier baseline 69 %; with detector recall × 0.4: AI 86 % vs frontier 25 %.
- Training: networks trained on 32 buildings (100-131), 300 samples each; 132-135 validation; 136-139 test.
  Survivors per building are random: 2-4, random place and posture, 40 % partly buried.

### 2.5 Docs written this session
- `PROJECT_KNOWLEDGE.md` (repo root) updated and pushed: status, FYP2 parts, budget, §5b real-robot executor,
  final results, run commands, what stays local.
- `sim_gz/RUN_GUIDE.md` (**not committed yet**): exact steps to run any building and the options for
  circumstances (noise, no-SLAM, frontier baseline, start outside, smoke only in the benchmark).
- `docs/AI_MODES_AND_BOARDS.md` (**not committed yet**): each network / algorithm, which board runs it, what it
  does in the mission, and what the simulation fakes.

## 3. How the AI really works (short answers given to Ali)

- **Automated:** all decisions come from the robot's own sensors (Airy clouds, camera, odometry). The building
  plan is used only to score the mission.
- **Faked by the simulation:** kinematic motion (no motor physics), scripted flights, start placed inside the
  door, AI robot larger than the real one, real robot checked against the true geometry.
- **Floor change (UAV → UGV):** AI decides to fly; opening found from the ceiling map; while hovering it scans
  the other floor, TravNet marks safe ground, it lands on the nearest safe patch ≥ 1.5 m² within 4 m
  (≥ 0.6 m from the edge upstairs), or flies back.
- **FYP1 passable / impassable (MobileNetV2 > 85 %) was replaced** by TravNet (free / crouch / blocked / drop,
  10 cm cells, 8 × 8 m). The AI robot routes around "blocked"; it only flies between floors. Fly-overs of rubble
  belong to the real robot (v3.1 height rules, passive) plus the physical check at contact.
- **Board split (design, not run on hardware):** Jetson Nano = TravNet + PersonNet; Pi 5 = scan matching,
  ceiling map, fusion, belief map, AI search, planner, mode rules, report; ESP32-S3 = servos + wheels;
  Pixhawk 6X = take-off, flight, landing.

## 4. A + B + D: done (14/12/2026, about 01:30)

Ali chose fixes **A, B and D** (not C). All committed; the two recordings' mp4 / pkl stay local.

- **A. Natural, faster search** (`sim_gz/ai/policies.py`, `AISearchPolicy` defaults): a stop costs 6 s, a half
  turn before setting off 4 s, no 0.1-1 m shuffles (unless nothing else is worth it), at most 2 second looks per
  detection, a 360° scan only when 2.5× better than one look, stop with < 6 % of the belief left. Old values:
  `stop_s=2, min_move=0, verify_max=3, turn_s=0, spin_bias=1, done_fraction=0.03`.
  Benchmark, seeds 300-399 (variants tried: A, B, C, D, E, F; E chosen):

  | settings | success | all found | survivors | time to find all | mission | 360° scans | short moves | verifies |
  |---|---|---|---|---|---|---|---|---|
  | old | 90 % [83-94] | 93 | 97.2 % | 197 s | 725 s | 19.4 | 5.4 | 8.7 |
  | new (E) | 88 % [80-93] | 93 | 97.2 % | 175 s | 555 s | 0.1 | 2.3 | 5.5 |
  | new, recall × 0.4 | 82 % [73-88] (old 86 %) | 89 (old 93) | 95.9 % | 251 s | 893 s | 0.1 | 7.3 | 7.5 |

  Trade-off: without 360° scans it gets fewer second looks in smoke.
- **B1. Crawl band** (`live_transitions.py`, `CRAWL_BAND = 0.02` [A]): within the LiDAR noise above the 12 cm crawl
  limit it crawls instead of flying over.
- **B2. Landings** (`v16_exec.py`, `RUNWAY = 0.6`, `LAND_TRIES = 25` [A]): hops prefer a pad with 0.6 m of
  drivable path after it; floor-flight landings prefer a pad from which it can drive to the AI robot's spot.
  Replays of the 2 local traces: 0 / 0 / 0 / 0. Limitation: near the opening in building 137 no such pad exists
  within 2 m, so a hop back to the path a few seconds after landing can still happen (fixing it means changing
  where the AI robot lands).
- **D. Recordings** (`outputs/search/gz_mission_s13{7,6}_ai_search_v17.*`, mp4 local):

  | building | found | false | unsafe | last found | search complete | error mean / max | real robot | fly-overs caught |
  |---|---|---|---|---|---|---|---|---|
  | 137 (before, 13/12) | 3/3 | 0 | 1 | 158 s | 527 s | 23 / 43 cm | 0 / 0 / 0 / 0 | 7 of 10 |
  | **137 (v17)** | 3/3 | 0 | 1 | 115 s | **391 s** | 9 / 27 cm | 0 / 0 / 0 / 0 (6,901 frames) | **7 of 7** |
  | **136 (v17)** | 2/2 | 0 | 0 | 43 s | **308 s** | 15 / 36 cm | 0 / 0 / 0 / 0 (5,006 frames) | **5 of 5** |

- Updated with these results: `sim_gz/README.md` (benchmark row + text), the report (Table V.8 row, Table V.10
  last rows, a natural-motion paragraph, disclosure now says 137 and 136 were repeated; 85 pages), slides 25-27 of
  the script, `PROJECT_KNOWLEDGE.md` §5b.
- Still open: `PROJECT_KNOWLEDGE.md` §5b says TravNet works "per 5 cm"; the code uses **10 cm cells** (reported,
  not changed). Buildings 138 and 139 were not re-recorded. README's four-building table says "v3.1 noise" while
  the report (Table V.9) says those runs had LiDAR noise only (the 12/12 configuration fault): check which is right.

## 5. Presentation advice given

- 12-15 min of slides + 3 edited clips of 60-90 s (entry and first survivor; opening, flight up, landing,
  survivor upstairs; dashboard + INSARAG report). No raw 9-min recording; no live Gazebo (WSL has hung twice).
- One slide with the 4-building table + trajectory maps (`outputs/search/trajectories_s136..139_gz_ai_search.png`) and
  the 100-building benchmark chart; say "victims placed at random, buildings never seen in training".
- Optional live part: the browser simulator v3.1 (instant, reliable).
- Option C (same-floor fly-over by the AI over a wall-to-wall barrier) was proposed and **not chosen** for now.

## 6. Kept local, not in git

`*.mp4`, `*.webm` recordings; `outputs/sim_v3_ai/*_shots/` (except `live_ground_shots/page_002.png`);
`outputs/search/*_v16trace.pkl` (replay inputs); `outputs/transitions/transitions_300-399.json`; root
`FYP1.docx` and the FYP1 PDF (team files). Rules are in `ai_detection_model/.gitignore`.
Tracked `__pycache__/*.pyc` files keep showing as modified: never staged.

## 7. Practical notes

- Gazebo runs in WSL Ubuntu-24.04; start and stop it from **PowerShell** (Git Bash mangles `/mnt/c` paths).
  If WSL hangs: `wsl --terminate Ubuntu-24.04`. A leftover `gz_bridge.py` once busy-looped at 68 % CPU: stop only
  processes you started.
- Before a benchmark, set `OMP_NUM_THREADS=1` (parallel workers otherwise fight over threads; the first 2-variant run took 14 min without it).
- `v16_replay.py` on one trace takes about 7 minutes.

## 8. 14/12/2026: smooth final recordings v18 (Ali: "no awkward mode shifts, no returns, smoothest possible")

Problems seen in the v17 video: wheels-crawl-wheels flicker on rubble, a take-off again just after landing upstairs,
up-down-up-down between the floors, long holds. Every fix below was checked by replaying the recorded trace through
the real-robot executor (`v16_replay.py`) and, for the search rules, on the 100-building benchmark (seeds 300-399).

**Search policy (`policies.py`, benchmarked):** nearest open detection verified first; no belief left within 1.5 m of
a confirmed survivor; far views count less (`far_pow` 1.5) and the floor change gets the same discount (`fly_far`:
floor changes per mission 3.1 -> 2.0); a third floor change must be 3 x better than searching on (`revisit`); no
flight to a floor that already counts as searched (`skip_searched`); a candidate seen >= 5 times gets 4 second looks
instead of 2 (a half-hidden survivor scores ~0.77 < the 0.8 gate); stop with < 10 % belief left.

**Planner (`search_env.py`, `gz_mission.py`):** upstairs, cells within 0.35 m of a detected opening are never planned
over (fixed driving across the slab opening: unsafe steps 5 -> 0 on the benchmark); rubble map from the Airy clouds
(>= 1 return 5-16 cm in a cell, 0.45 m around it) costs x20, x5 more beside a wall (no room for the 0.74 m crawl
stance there: the real robot would have to hop); re-plan when new rubble appears on the path; landing and take-off on
clean cells; no 360 deg spin after landing; wide scan-matching window after a flight (fixed a 65 cm position error).

**Real-robot executor (`v16_exec.py`):** after kneeling at contact it crawls until 1.5 m past that point; never
straight back to a stance it just left there; no crouch at contact (the LiDAR rule still crouches under beams); the
wheels look-ahead also checks turns on the spot; long hop instead of the "left behind" teleport; hover -> landing
animated as flight (no hop after landing).

**Benchmark, final defaults** (`outputs/search/bench_report_v18*.md`): success 90 % [83-94], survivors found 96 %
[93-98], 0 false confirmations, 0 unsafe steps (13/12 natural-motion defaults: 88 %, 97 %, 0 false, 7 unsafe).

**Final recordings (local mp4, 1080p, ~3 min each):**
- `gz_mission_s137_ai_search_v18d.*`: 3/3, 0 false, 0 unsafe, 283 s, 101 m, error 9 cm; real robot: 4 short
  crawls, 0 hops, 1 floor flight, 0 collisions, 0 unresolved.
- `gz_mission_s1137_ai_search_v18c.*` (scenario 1137 = 137 + a 14-15 cm ridge across floor 0, built for the demo):
  3/3, 0 false, 0 unsafe, 234 s, error 11 cm; the LiDAR rule says FLY OVER at the ridge and the real robot flies
  1.4 m over it; 1 floor flight; one short contact hop in the start rubble at 6 s.
- Other takes (`_v18`, `_v18b`, `_v18c` of 137, `_v18d` of 1137) were worse and are not for the presentation.

**Practical:** Gazebo's memory grows ~1.5-2 GB per recorded mission: restart it before each recording (one take
failed when WSL ran out of memory; missions now stop with `simulator lost` after 3 failed observations). Git Bash
mangles `/mnt/c` paths: use `MSYS_NO_PATHCONV=1` or PowerShell for `wsl ... stop_sim.sh`.

## 15/12/2026: test site with several entrances, return to base

Asked by Ali: "outside environment for multiple entry and exit options" and "return to base logic". Everything is
opt-in: the random buildings, the benchmark defaults and the 137 / 1137 recordings are unchanged (137's world and
labels were regenerated and compared: identical).

- **World 2137** (`tools/make_world.py`, `SITES`, `build_site`): building 137 in a 32 x 24 m yard (`margin` 8 m in
  its JSON, read by `geometry.BuildingLabels`). Base pad at (-6.5, -1.0) with a tent (2.1 m), generator and vehicle;
  road barriers south; the west door buried by a 0.5-1.0 m heap; two new south doors, A (x 2.2) and B (x 9.0, small
  rubble in front). `geometry.world_boxes` now keeps only boxes still in the final world (the removed south wall
  had made door A "blocked" in the labels).
- **`ai/site_mission.py`**: `OutdoorMapper` (yard by a LiDAR height rule, TravNet only indoors), `DoorFinder`
  (facades from returns 2.35-3.0 m high, openings from beams crossing 1.2-2.0 m high, open / blocked / unknown by
  the lane in front), `SiteMission` (ENTER -> SEARCH -> RETURN -> DONE around the unchanged policy). In
  `gz_mission.py` the ceiling map is fed only under a structure on the site (facade returns outside would be read as
  ceiling). `--battery S` sets the time the battery allows. `bench_search.py --return-base` adds the way back.
- **Bugs found on the way:** the reserve first used the planner's cost as a time (10x near walls, 20x on rubble):
  it sent the robot back with 176 s left for a 52 s drive; now the driving time along the planned path. An inner wall
  seen through a door from inside became an "east facade" with an "open door": wall lines are now learnt only
  outside and must be the outermost. A survey round the north side drifted 1.5 m (one long straight wall: scan
  matching cannot fix the position along it): the survey now looks at nearby unclear openings first and goes on
  round along the side it has looked at least.
- **Results:** see `sim_gz/README.md` (test site paragraph). Final takes: `gz_mission_s2137_ai_search_site2.*`
  (full battery) and `_site_battery.*` (300 s battery); `_site.*` is an earlier take (map cut off).
- **Open:** door B is seen only from inside (beams out through it find nothing tall to hit), so it stays "not seen
  well enough" and is not used as an exit unless the planner's way out happens to pass it (named then as an opening
  seen from inside). The door finder assumes axis-aligned walls and nothing but the building above 2.35 m [A].
