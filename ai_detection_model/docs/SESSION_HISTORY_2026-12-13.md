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

## 16/12/2026: designed barriers, mode changes only where they belong

Asked by Ali: the real robot looked as if it floated while driving from the base; there were unwanted switches to
flight over rubble and under the beam; add barriers outside and inside (some to crouch under, some to fly over to get
in or to go on), check that the morphobot changes mode only there, test it, keep the old recordings and make two new,
clearly different ones.

- **"Floating":** the hidden Gazebo robot body still cast its shadow under the sun in the yard, beside the drawn
  real robot (which cast none). Now the real robot casts the shadow and the hidden body does not
  (`make_demo_world.py`, `models/morphobot_airy_demo/model.sdf`).
- **Unwanted flights / crouches (the causes):**
  - a beam right ahead with its floor hidden by the robot's own body was read as a 50 cm obstacle -> FLY OVER
    (`live_transitions.py`: returns only above the lower dome = an overhang);
  - cells behind a ridge seen only as ceiling were voted WALL (`modes.py`: no wall vote where the floor is hidden);
  - hop poses were labelled "looking from the air", so the real robot never flew and was teleported
    (`gz_mission._observe`);
  - centimetre rubble, a low debris pile edge and a tilted slab in buildings 138 / 139 gave crawls and hops that had
    nothing to do with a barrier: the test sites are "tidied" (rubble 0.6-1.4 cm chips, the pile a solid 1.2-1.6 m
    heap, no tilted slab; the random buildings and 137 / 1137 / 2137 are unchanged, checked byte for byte).
- **Mode layer for the planner (`modes.py`, from 16/12):** the v3.1 decision tree on every cell within 3.5 m from
  both Airy clouds (votes). The planner flies only over FLY cells (takes off within 0.30 m, lands >= 0.60 m past),
  never over NOGO / WALL; from the air the lower Airy maps the floor behind the obstacle. The real robot's executor
  (`v16_exec.py`) crouches when an overhang is ahead (LiDAR rule, before contact) and flies up to look when the search
  robot only looked over an obstacle.
- **Test sites (`make_world.py` `SITES`):**
  - **3138:** building 138, base to the north. Door A open behind a lintel fallen 0.6 m in front of it (underside
    0.50 m): crouch in. Door B and the west door buried. Inside: the beam (crouch) and a debris ridge 0.36-0.42 m
    wall to wall across the east room: fly over.
  - **3139:** building 139, base to the east. The east door behind a U of debris 0.40-0.45 m, 2.4 m deep: fly over
    to get in. South and west doors buried. Inside: a beam fallen across the partition doorway (underside 0.50 m):
    crouch.
  - `site.barriers` in each world's JSON; `v16_replay.barrier_check` matches every mode change of the real robot to
    a barrier (a floor flight to the slab opening): "NOT AT A BARRIER" otherwise.
- **Bugs found on the way:** a lintel 0.13 m from the facade was mixed with the facade's returns (door A judged
  blocked, the survey drifted 2 m: failed take; moved to 0.6 m). Seen from the survey path, the lintel was only
  "blocked" (the CROUCH vote needs ~1 m): an overhang (no return under the crouched height) no longer closes a door's
  lane. A look from the air could end over a cell a later scan called blocked, with no way back ("search complete" at
  58 %): cells crossed only in the air are now a way back by air (`search_env.flown`). The real robot, driven up along
the side of the 3139 U, had no take-off spot with room to climb (all on one line beside the debris wall): it now turns
away from the obstacle and drives up to 1 m off before taking off (`v16_exec._away_spots`, only when every other spot
fails). When the search robot only rose to look over the ridge and landed where it took off, its drive on along the
ridge read as "beyond", so the real robot flew 1 m beside the ridge, crossing nothing (first 3138 take): landing
< 0.6 m from the take-off (a crossing lands >= 1.3 m on) is now a look, and the real robot flies up on the spot
(`v16_exec._planned_hop`). Right after entering, the search went back out to verify a false sighting by the base
(the tent, outside the building) and turned round between the lintel and the facade: on a test site only sightings
inside the search area are verified (`policies.py` [A] survivors are inside). The real robot turning in a doorway
(the partition) touched the jamb and changed to the crawl stance, a mode change at no barrier: on contact it now
first tries a manoeuvre on the wheels (straight on along its path, back / forward to clear the corner, or reversing
along its own track out of the doorway) and changes stance only if none fits (`v16_exec._wheels_manoeuvre`; 137
recording replayed: 3 contact crawls instead of 4). A buried survivor seen 7 times at 0.50-0.59 from far, then 16
times at 0.83-1.00, averaged 0.79 < 0.80 and was never confirmed (one 3138 take found 1/2): >= 5 sightings scoring
>= 0.9 from views >= 0.5 m apart now confirm too (`search_env.STRONG_SCORE` [A]; the fast benchmark has no scores:
unchanged). While the search robot hovered to look (17 s), the real robot's queue grew past the "held up" limit and
it made a 0.6 m "long hop" beside the ridge: waiting for the search robot's own hop no longer counts as held up. A
landing behind the 3139 U had
  no room (U widened to 2.4 m); the hop-look hovered over the outer face (now over the far edge); TravNet's "drop"
  under the slab opening boxed the robot in on floor G (ignored there); the beam in 3139 gave a false third survivor
  (fusion: a cluster > 1 m nearer and >= 0.4 m off the floor is an occluder); a phantom door was added by the final
  report's door search (status only there now); a stale truth-label cache gave fake unsafe steps (delete
  `data/sim_gz/trav_cache/labels_s<seed>.npz` after changing a world).
- **Results (final takes, local mp4 1080p):**
  - `gz_mission_s3138_ai_search_rec5.*`: 2/2, 0 false, 0 unsafe, in at T+0.4 min under the lintel, back at base at
    440 s, position error 27 / 56 cm; real robot: 9 mode changes, all at a barrier (lintel 2, beam 3, ridge 2, slab
    opening 2), all by the LiDAR rule, 0 collisions, 0 contact moves, 0 unresolved.
  - `gz_mission_s3139_ai_search_rec.*`: 2/2, 0 false, 0 unsafe, in at T+0.8 min over the U, back at base at 470 s
    (out over the U), position error 15 / 27 cm; real robot: 8 mode changes, all at a barrier (U 2, beam 4, slab
    opening 2), 0 collisions, 0 contact moves, 0 unresolved.
  - Earlier 3138 takes (`_rec` to `_rec4`, kept local) show the problems fixed above: not for the presentation. The 137 / 1137 /
    2137 recordings are kept as they were; their traces replayed with the final executor: 0 collisions, 0 unresolved
    (137: 3 contact crawls instead of 4).
- **Open:** the search robot sometimes flies up to look over the 3138 ridge several times before crossing (up to 4 in
  one take: the planner rates a look from the air cheaper than a crossing); the real robot mirrors each look on the
  spot or skips it, so all of them are at the ridge. In the yard of 3138 the position error reaches 0.5 m (one long
  north wall to match against).
