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

## 4. Work in progress when this file was written (NOT committed)

Ali chose fixes **A, B and D** (not C):

- **A. A more natural, faster search** (not just faster playback). Problems seen in the s137 log: 45 view
  decisions, many 0.1-0.5 m apart (16 stops in 17 s at t=214-231 s); 17 VERIFY attempts, the same false detection
  retried 3 times in a row; 13 full 360° scans of 8 s each.
  Change in `sim_gz/ai/policies.py`, `AISearchPolicy.__init__` new options (defaults = old behaviour):
  `stop_s` (time per stop, was fixed 2 s), `min_move` (no short shuffles unless nothing else is worth it),
  `verify_max` (was 3), `turn_s` (time charged for a half turn before setting off), `spin_bias` (a 360° scan
  must beat the best single view by this factor).
  Benchmark on seeds 300-399 (tuning script was in the scratchpad: runs variants in parallel, counts short moves,
  spins and verifies):

  | variant | success | all found | survivors | unsafe | time to find all | short moves | spins | verifies |
  |---|---|---|---|---|---|---|---|---|
  | base (old) | 90 | 93 | 97.2 % | 6 | 197 s | 5.4 | 19.4 | 8.7 |
  | A: stop_s 6, min_move 1.0, verify_max 2, turn_s 4 | 88 | 93 | 97.6 % | 5 | 170 s | 2.0 | 19.9 | 5.8 |

  Running at the time of writing: B = A + spin_bias 1.5; C = A + spin_bias 2.5; D = B + done_fraction 0.06.
  **Next:** pick the variant that keeps success ≥ 88-90 % with the fewest spins and short moves, then make
  those values the defaults in `AISearchPolicy` (and update the README benchmark table).
- **B1. No accidental fly-over** (`sim_gz/ai/live_transitions.py`): `CRAWL_BAND = 0.02` [A]. A height within
  the 2 cm LiDAR noise above the 12 cm crawl limit is a crawl, not a fly-over (s137 t=13 s: 8 cm then 13 cm
  turned a crawl into a kneel-flip-fly). The physical check still hops at contact if it is really higher.
- **B2. No take-off straight after landing** (`sim_gz/ai/v16_exec.py`): `RUNWAY = 0.6` [A]. Hops first look
  for a pad where the wheels fit for the next 0.6 m of the path; floor-flight landings move up to 3 m further
  along the path if the path right after the landing spot cannot be driven or crawled (counter
  `landing_ahead`). Seen in s137: hop 23 s after landing on floor 1 (t=124-147 s), a 0.89 m hop after landing
  on floor 0 (t=395-421 s), and a chain of three short hops at t=304-310 s.
  **Next:** replay the 3 traces (`*_v16trace.pkl`, local) with `v16_replay.py` and check 0 collisions /
  0 over opening / 0 rule frames / 0 unresolved, and fewer hops right after landings.
  Backups of the files before these changes were in the scratchpad (temporary).
- **D. New recordings** after A and B pass: building 137 again and building 136 (cleanest result), with
  `--demo --v16-trace` (about 45 min each, see `RUN_GUIDE.md`).
- Then: commit code + docs (not the mp4 / pkl), update the report numbers and slide 26-27 if they change,
  and correct `PROJECT_KNOWLEDGE.md` §5b "per 5 cm" → TravNet uses **10 cm cells** (reported to Ali, not yet changed).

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
