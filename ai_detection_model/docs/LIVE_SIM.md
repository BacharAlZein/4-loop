# Live AI-in-the-loop simulation (FYP2 deliverable)

The project simulator (`morphobot-sim-v3.0.html`; v2.0 also supported) shows two AI gauges labelled "MODELLED
OUTPUTS · STAND-IN FOR THE NETS": P(impassable) and P(person) are computed from the scene geometry, not by networks.
This tool runs the **trained networks on the simulator's own onboard-camera view while the mission plays**, and can
hand the robot's decisions over to them. The networks see only rendered pixels, at the robot's camera pose, the way
the real camera would. The original HTML files are not modified.

## Run it

```bash
pip install -r requirements.txt
python scripts/sim_ai_server.py              # v3 sim, newest models -> opens http://127.0.0.1:8765/
```

| Option | Effect |
|---|---|
| `--sim v2` | the earlier single-survivor scenario |
| `--terrain v2` / `--person-weights coco` | run the older models for comparison |
| `--no-person` | TerrainNet only (faster on slow laptops) |
| `--save-every 25` | keep every 25th analysed frame as a JPEG |
| `--port 8766` | if 8765 is taken (a second server on the same port is refused) |
| `--capture-only` | dataset capture server, no models (used by `scripts/capture_sim_dataset.py`) |

Every analysed frame is logged to `outputs/sim_ai/live_<date>_<time>.csv`: sim time, stage, model and stand-in
values, and latency.

## What you see

The simulator runs as usual, with a panel on the right (`›` hides it):

| Panel part | Meaning |
|---|---|
| **Model watches / Model decides** | *Watches*: the simulator's modelled outputs drive the robot and the networks run alongside. *Decides*: the networks' outputs, after the temporal gate, replace the modelled outputs inside the simulator's own decision tree and mission logic (the LiDAR rules are unchanged). The simulator's AI panel then reads "LIVE · REAL MODELS". |
| **Test the models live** | degrade the camera feed sent to the networks: **smoke** (60% grey haze), **dark** (25% exposure), **noise** (sensor noise σ = 0.1), **dirty lens** (a blob over a third of the image). The simulator view is untouched; watch the networks' outputs and, in *Decides*, the robot react. |
| **What the models see** | the exact frame sent to the networks (448 × 252, the robot's camera pose, 64° FOV). **Evidence map**: MobileNetV2 class-activation map (orange pushes towards *impassable*, blue towards *driveable*). **Person box**: the detector's best box (dashed below 80%). |
| **Table** | per-frame output, gated value (EMA 0.35, 4 frames, hysteresis 0.10, as on the robot), the modelled output, gate state |
| **Stage / decisions** | mission stage, the decision with the networks and with the modelled outputs (orange when they differ), drive-motor halt state |
| **Charts, events** | last 60 s of sim time; every disagreement, halt and degradation is logged |

## How it works

```
 browser: patched morphobot-sim-v3.0.html                 python: scripts/sim_ai_server.py
 ───────────────────────────────────────────              ─────────────────────────────────────────────
 render onboard camera at the robot's mount pose  ──►   POST /infer  raw RGBA 448×252 (+ sim time, stage)
 (LiDAR beams, robot body, survivor markers hidden)        TerrainNet v3  -> calibrated P(impassable)
 optional degradation (smoke / dark / noise / lens)                         + 7×7 activation map
                                                           PersonNet v3   -> P(person) + box
 temporal gate  ◄──────────────────────────────────────    (both networks in parallel; CSV log)
 each sim step: simulator's modelled outputs ──► MBAI.sense() ──► decision tree ──► mission logic
               (replaced by the gated network outputs in MODEL DECIDES)
```

The server patches the simulator in memory with six exact-match replacements, listed in `sim_ai_server.py` for
v2 and v3. If one does not match (for example after a new simulator build), the server refuses to start instead of
running without the models. The patches:

1. route the modelled outputs through the bridge;
2. render the model camera before each frame;
3. make room for the panel;
4. halt the drive motors at an obstacle the camera has not confirmed (EVALUATING) or a gap that is too low
   (BLOCKED), instead of cruising on (see "Defect found" below);
5. measure "near" for BLOCKED to the gap;
6. load the bridge script (`web/mbai.js`).

## Dataset capture mode

The same bridge also generated the synthetic training data: `python scripts/capture_sim_dataset.py --episodes 8`
runs complete missions in headless Chrome. It randomises exposure, lights, fog and camera mount, adds orbit views
near survivors, and labels every frame (terrain from the front LiDAR, survivor boxes and visibility from the 3-D
scene). See [DATASHEET.md](DATASHEET.md).

## Automated end-to-end test

```bash
python scripts/test_live_sim.py --mode model                                    # networks decide
python scripts/test_live_sim.py --mode shadow                                   # networks watch
python scripts/test_live_sim.py --mode model --perturb smoke --perturb-at 40     # live degradation test
```

Each run records every stage change, the simulator's own mission report (survivors, oxygen), agreement statistics
and screenshots (`outputs/sim_ai/v3_runs.json`, `outputs/sim_ai/screens/`).

## Results

See the section appended below (generated from `outputs/sim_ai/v3_runs.json`) and report §VI.7.2.

## Defect found by putting the real networks in the loop

With the FYP1/v2 models in the v2 simulator, the first "model decides" run drove straight through the debris wall.
The simulator has no collisions, and its mission logic kept cruising at 0.3 m/s while the decision was
EVALUATING (tall obstacle, camera not confirming). This was hidden as long as the modelled P(impassable) always
passed the gate. The simulator (patch 4) and the robot software (`morphobot/decision/mission.py`, test
`test_mission_halts_when_camera_does_not_confirm`) now halt the drive motors, as FYP1 Figure 6 specifies.

## Results of the automated runs (generated)

| Date | Mode | Degradation | End | Sim time | Survivors | Oxygen | Frames | TerrainNet / detector gate agreement | Same decision |
|---|---|---|---|---|---|---|---|---|---|
| 2026-12-07T19:31:30 | model | — | report | 182.0 s | 3 / 3 | delivered | 906 | 94.1% / 90.3% | 88.6% |
| 2026-12-07T19:35:36 | model | — | wheels | 332.0 s | 1 / 3 | carried | 1642 | 31.8% / 97.9% | 38.4% |
| 2026-12-07T19:43:02 | shadow | — | report | 180.3 s | 3 / 3 | delivered | 887 | 92.1% / 93.2% | 91.4% |
| 2026-12-07T19:47:08 | model | smoke | report | 187.3 s | 3 / 3 | delivered | 868 | 94.0% / 90.6% | 88.6% |
| 2026-12-07T19:51:36 | model | — | report | 186.1 s | 3 / 3 | delivered | 703 | 93.2% / 90.5% | 88.0% |
| 2026-12-07T19:55:25 | model | smoke | report | 184.5 s | 3 / 3 | delivered | 634 | 95.0% / 91.2% | 88.8% |

Stage sequence of the latest *networks decide* run:

street → overhang → crouch → stand → found1 → plan1 → reverse1 → recrouch → reverse2 → stand2 → reverse3 → climb → scanwin → enter_win → landw → search2 → rough → crawl → wheels → scout0 → scout → found2 → plan2 → align2 → lift2 → cross2 → land3 → found3 → approach3 → deliver → report
