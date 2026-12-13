# sim_v3_ai: can the AI stack drive the v3 simulator by itself (AI search + mapping, like sim_gz)?

Feasibility study, December 2026 (Ali). Question: can the current AI stack (PersonNet v4, TravNet, ceiling map /
openings, scan matching, AI search brain), which is now validated in Gazebo (`sim_gz/`), also run the morphobot v3
simulator's collapsed building fully AI-driven, building its own map, instead of the v3 scripted autopilot?

Everything here is new and lives in this folder. It only **imports** `sim_gz/ai`, `morphobot/` and `src/`; it
changes nothing in them, in `morphobot-v3.1/` (Bashar's simulator source) or in the built HTML files.

## Short answer

**Yes, it is possible, and most of the brain works unchanged. It needs a bridge plus four extensions, and two
models need v3 data before the run counts as a fair result.**

- The v3 building is now available to the Python AI as exact geometry: `v3_world.py` is a port of
  `morphobot-v3.1/building.js` that matches the JS exactly (405 of 405 boxes, checked by running the real
  building.js in headless Chrome).
- Mapping works: the upper-Airy ceiling map finds **both** slab openings of the v3 building (holes A and B) with
  no plan given, within one 10 cm cell, with **no false openings** on storeys 0 and 3.
- The search brain (`gz_mission.GzSearchEnv` + `ai_search` policy) runs **unchanged** on the v3 building through a
  stand-in bridge (`v3_mission.py`: real Airy clouds, TravNet, ceiling map and scan matching; camera modelled).
  - Storey 0: it maps the hall, crouches under the beam, confirms V1, ends the search by itself, 0 unsafe steps.
  - Storeys 2-3: it finds both holes and flies up by itself. But it needs three v3-specific fixes to be safe and
    not ping-pong between floors: a sensor-solid near wall, openings stamped as drop on the floor above, and a
    floor-change rule. It does not reach V3 in the closet (0.55 m door) with the Airy robot's heights. Details in
    "Check 4".
- **Live in the real v3.1 simulator** (`v31_live.py`, recorded to video): the brain drives the v3.1 robot with
  real PersonNet on rendered v3.1 frames.
  - Storey 0: it finds V1 with no false confirmation and no unsafe step.
  - Storeys 2-3: it flies up through a hole it found itself and back down safely, but confirms neither survivor.
    The detector saw V3 four times; the brain's building-extent rule discarded those sightings. See "Live".
- What does not transfer yet:
  - **TravNet**: on v3 geometry its unsafe rate is 25-28% against 8% in Gazebo. Most of that is the two slab holes
    seen from above, which it calls free at 2-4 m.
  - **PersonNet v4** on v3 camera frames: AP50 0.73 (0.98 for the v3-trained PersonNet v3) and 5% false alarms
    per frame at the 0.8 gate (0.2% in Gazebo).
- What the brain cannot do yet in v3: go outside, fly up the façade and enter a window (the only way from
  storey 0 to storey 2); find V2, who is only visible from a wheelie over the fallen wall; crawl; fire / smoke;
  oxygen delivery. These are v3 mission features the Gazebo brain never had.

## The checks (all reproducible, outputs in `outputs/sim_v3_ai/`)

### Check 1: PersonNet v4 on the v3 simulator's camera (`check_person.py`)

Held-out v3 mission (ep07, 761 frames, 560 with a survivor, v3.0 onboard camera 448 x 252, 64 deg):

| Detector | AP50 | Frame TPR @0.5 / @0.8 | Frame false alarms @0.5 / @0.8 | CPU ms/frame |
|---|---|---|---|---|
| PersonNet v4 (Gazebo-trained) | 0.729 | 0.698 / 0.607 | 9.0% / 5.0% | 20 |
| PersonNet v3 (trained on v3 sim, in-domain) | 0.981 | 0.748 / 0.718 | 1.5% / 0.5% | 16 |
| *v4 on Gazebo test buildings (reference)* | *0.868* | *0.643 / 0.590* | *0.4% / 0.2%* | |

v4 by survivor size in the image: >80 px tall 99%, 40-80 px 75%, <40 px 0-8%. v3 is similar for close and small
survivors. v4's problem in v3 is **false alarms** (rubble and furniture renders), not recall. Multi-view
confirmation (3 sightings, 2 viewpoints, mean score >= 0.8) absorbs some of it.

**Options:** use PersonNet v3 in the v3 sim (it is in-domain), or fine-tune v4 on v3 frames plus Gazebo (the data
exists: `data/sim_v3/person/train.json`). Retraining is a decision for Ali, see "Decisions".

### Check 2: TravNet on the v3 building (`check_trav.py`, `airy_v3.py`)

200 random poses on free cells with 0.35 m clearance (50 per group), both Airy domes simulated exactly like the
Gazebo model (32 x 450, mounts from `model.sdf`, 1 cm noise), scored with the same scorer as the Gazebo test report.

| Group | Accuracy | Unsafe rate | Missed hazards (10 cm) | False hazards | Crouch recall |
|---|---|---|---|---|---|
| *Gazebo test buildings (reference)* | *0.964* | *0.082* | *0.044* | *0.027* | *0.89* |
| v3, all inside (storeys 0, 2, 3) | 0.818 | 0.280 | 0.233 | 0.102 | 0.60 |
| v3 storey 0 (door, beam, V1) | 0.856 | 0.101 | 0.023 | 0.117 | 0.61 |
| v3 storey 2 (block field, fallen wall) | 0.838 | 0.144 | 0.087 | 0.093 | - |
| v3 storey 3 (holes A/B from above, fire corridor) | 0.752 | 0.487 | 0.440 | 0.095 | - |
| v3 street (outside the door) | 0.902 | 0.108 | 0.028 | 0.092 | 0.58 |
| v3 inside, near wall solid to the LiDAR | 0.852 | 0.249 | 0.206 | 0.059 | 0.59 |

What causes it:

1. **Slab holes seen from above** (storey 3): 77-80% of the observed hole cells are called FREE. Up close and facing
   the hole (about 1 m) TravNet does call it a drop (190-204 of 224 cells). From 2-4 m the lower Airy's sparse
   rings cannot tell a hole from the floor between two rings. The Gazebo README already says TravNet is "too
   coarse to find an opening" from above. **Fix in the brain, no retraining:** stamp every opening found from
   below (Check 3, exact) as DROP on the floor above.
2. **The cut-away near wall.** The simulator removes the near wall so the viewer can see in. To the LiDAR that is
   a 9 m open edge on every storey, which TravNet never saw. Making that wall solid to the sensors only (not drawn,
   `V3_NEAR_WALL=1`) halves the false hazards (10.2% to 5.9%) and lowers the unsafe rate on storey 2 (14% to 10%).
   **Recommended for the AI run:** keep the picture, make the wall sensor-solid.
3. **Different robot rules.** TravNet labels use the Airy robot's heights (step 0.16 m, crouch 0.40-0.55 m). The
   v3 robot climbs 0.05 m and crawls up to 0.12 m. So the v3 block field (8-12 cm) is FREE to TravNet, and the
   closet lintel (0.55 m) is exactly at the drive limit. One robot definition has to be chosen for the AI run (see
   "Decisions").

Street: only ~7% of street cells are called a drop. The Gazebo limit "TravNet calls the street a drop" is much
weaker here (the v3 street is flat and empty).

### Check 3: openings from the upper Airy (`check_ceiling.py`)

The robot drives each storey's corridor (scan every 0.5 m). Each upper-Airy cloud goes through `ceiling.py`
unchanged, with no plan.

| Storey | Ceiling height measured | Openings found | True openings | Error | False openings |
|---|---|---|---|---|---|
| 2 | 2.775 m (true 2.80) | 2 | A (1.6 x 1.4 m), B (1.4 x 1.4 m) | 0.0 m on every edge (10 cm cells) | 0 |
| 0 | 2.775 m | 0 | none | - | 0 |
| 3 | 2.775 m | 0 | none | - | 0 |

The v3 holes are axis-aligned and grid-aligned, so the zero error is partly luck. In Gazebo the error was within
0.1 m. Both holes are bigger than the brain's `MIN_SIDE` 1.1 m, so it accepts them as fly-through openings.

### Check 4: the AI search brain in the v3 building (`v3_mission.py`)

The Gazebo brain, unchanged, runs in the v3 building through `V3Bridge` (the `gz_bridge` protocol):
- real: Airy clouds -> TravNet (ONNX) -> its own map; ceiling map -> openings; odometry drift (v3.1 realism
  values) + LiDAR scan matching; `ai_search` policy; multi-view confirmation; INSARAG report.
- modelled: the camera. There is no browser render here, so sightings come from the brain's detector model
  (PersonNet v4 recall by distance from the Gazebo test, false alarms 5%/frame as measured on v3 frames).
  Modelled sightings carry no score, so the live "mean score >= 0.8" rule cannot reject false ones.
- The brain handles two floors with openings between them, so v3 is split in two: **ground** = storey 0 (start
  inside the door, V1 behind the beam) and **upper** = storeys 2 + 3 (start inside the floor-2 window, V2 behind
  the fallen wall, V3 in the closet). Budget 900 s, as in Gazebo.

| Run | Found | False conf. | Unsafe steps | Floor changes | Position error mean / max | Mission | Ended |
|---|---|---|---|---|---|---|---|
| ground, as is | **1/1** (V1 at 9 s) | 0 | **0** | 0 | 5 / 30 cm | 515 s | by itself |
| upper, as is | 1/2 (V3 at 198 s) | 1 | 215 | 3 | 12 / 27 cm | 856 s | by itself |
| upper + openings stamped as drop (item 6) | 0/2 | 0 | 103 | 11 | 12 / 25 cm | 900 s | budget |
| upper + stamped + near wall solid to sensors | 0/2 | 0 | 11 | 16 | 19 / 45 cm | 900 s | budget |
| same + stay >= 240 s per floor, noise seed 0 | 0/2 | 0 | **1** | 2 | 20 / 45 cm | 445 s | by itself |
| same + stay >= 240 s per floor, noise seed 1 | 0/2 | 1 | 15 | 2 | 12 / 41 cm | 417 s | by itself |

(2-4 min wall time per mission on the laptop CPU. Maps: `outputs/sim_v3_ai/mission_*.png`.)

What this shows:

1. **Storey 0 works end to end as is**: the brain maps the entrance hall, crouches under the beam, confirms V1,
   decides by itself that the search is complete, 0 unsafe steps, 5 cm mean position error.
2. **On storeys 2-3 the brain finds both openings itself and flies up.** All of these runs found them (within
   0.2 m).
3. **Unsafe steps come from the two v3 geometry problems in Check 2.** As is, 125 of the 215 unsafe steps are
   past the cut-away near wall or past the open end at x 9. Most of the rest are over the slab holes, which
   TravNet calls free from above. A sensor-solid near wall plus stamping the openings brings it down to 1-15.
4. **Floor ping-pong.** Once the holes read as drops from above (stamped), the brain can descend, and then it
   flies up and down 11-16 times. Its floor-change rule counts survivor belief over everything under a ceiling,
   including places it can never see from where it can drive (behind the fallen wall, the end heap, the closet).
   That belief never goes down, so the other floor always looks better. Gazebo buildings had no such places. A
   minimum stay of 240 s per floor stops it (2 floor changes, the search ends by itself). The real fix is to
   count only belief that a reachable viewpoint can see.
5. **V2 is never found**, as expected. The camera at 0.32 m cannot see over the 0.55 m wall (item 8).
6. **V3 is found only when the near wall is open.** With the wall solid, the closet behind its 0.55 m lintel is
   never added to the search area. Through that low gap the upper Airy hardly sees the closet ceiling, and
   TravNet marks the doorway blocked for the Airy robot (0.55 m is its drive limit). So the brain never goes to
   look. As is, it saw V3 only by driving along the open edge (unsafe). This is the "which robot" decision: the
   v3 robot crouches through that door.

## Live: the AI drives the real v3.1 simulator, recorded to video (`v31_live.py`)

Checks 1-4 used the v3.1 *building* only. This step runs the real **v3.1 simulator page** with the AI in control.
The v3.1 scripted autopilot is off, and the Python brain moves the v3.1 robot:

- **Page.** `serve_v31.py` serves `morphobot-v3.1/` from its source files; Bashar's folder is not changed. Three
  small edits to `page.js` are applied in memory only, and the run stops if v3.1 changes so that an edit no longer
  matches exactly:
  1. an AI hook in the frame loop;
  2. page handles for the bridge;
  3. no auto camera while the AI drives.
- **Bridge.** `web/v31_ai_bridge.js` moves the v3.1 robot to the brain's poses with v3.1's own joint graph,
  servo rate and kneel angle (drive ↔ crouch; kneel → flip → flat → spin up → fly), placed by v3.1's own placer.
  It renders the AI camera from the v3.1 scene (Gazebo design: 640×360, 96°) and sends the pixels to Python.
- **Python.** The unchanged Gazebo brain: **real PersonNet v4 on the rendered v3.1 frames**, TravNet on the two
  Airy clouds (ray cast in the same building, `airy_v3.py`), ceiling map, openings, odometry noise with scan
  matching, multi-view confirmation, INSARAG report.
- **Recording.** Playwright drives Chrome and records the page; v3.1's own panels are hidden, because they show the
  scripted autopilot. The video shows the section view and an "AI SEARCH" panel: the brain's decision, the
  confirmed survivors, and the AI camera with PersonNet's boxes. It is re-encoded to VP9 WebM, which plays in
  Chrome, Edge, VLC and Windows Media Player.

| Run (12/12, seed 0) | Found | False conf. | Unsafe steps | Floor changes | Mission | Position error mean / max | Video |
|---|---|---|---|---|---|---|---|
| `--part ground` | **1/1** (V1 at 21 s, p 0.99) | 0 | 0 | 0 | 215 s, ended by itself | 3 / 8 cm | `live_ground.webm`, 5.2 min |
| `--part upper --fixes` | 0/2 | 0 | 1 | 2 (up at 103 s, down at 371 s) | 471 s, ended by itself | 20 / 28 cm | `live_upper_fixes.webm`, 8.7 min |

**What the live run shows:**

- **Detector.** PersonNet v4 on real v3.1 frames behaves as in Check 1.
  - V1: 37 sightings at p 0.8-1.0.
  - False alarms: a few per minute at p 0.5-0.85, on rubble and furniture. None was confirmed; the rule needs
    3 sightings from 2 views with mean p ≥ 0.80.
- **Mapping and flight.** On storey 2 the brain finds both holes (A at x -1.8..-0.1, B at 4.1..5.6) and flies up
  through one. On storey 3 it marks both holes as drops and searches the storey. It then flies back down,
  waiting at least 240 s between floor changes, so there is no ping-pong.
- **V3: seen but discarded.** The detector saw V3 in the closet through the closet door four times (p 0.73-0.99,
  at x 8.2-8.7, truth 8.4). The brain's `inside_building` rule then discarded all four sightings. The rule accepts
  only the box around what the robot has seen under a ceiling, plus 0.2 m. The closet is behind a 0.55 m lintel the
  Airy robot cannot pass, so that box ends at x ≈ 7.4. So the missing find on storey 3 is a brain rule, not the
  detector. A fix would extend the building extent with walls the LiDAR sees at the far end; not changed here,
  because `sim_gz/ai` is shared.
- **V2: not seen.** V2 is behind the 0.55 m fallen wall on storey 2. Only a wheelie or hover look over the wall
  can see V2, and the brain has no such look (as in Check 4).
- **Fire.** v3.1's fire is drawn and the robot drives through the fire on storey 3. The brain has no fire or
  smoke input (as in Check 4).

## What it takes to run the v3 simulator fully AI-driven

| # | Item | Status / effort | Where |
|---|---|---|---|
| 1 | v3 geometry in Python (labels, sensors, scoring) | **done** (`v3_world.py`, exact) | here |
| 2 | Two Airy domes in the v3 building | **done** (`airy_v3.py`, exact ray casting, 20-80 ms per dome). In the browser it could use the sim's own `terrain.js cast()` instead | here |
| 3 | Bridge with the `gz_bridge` protocol (`observe(pose)` -> RGB + 2 clouds, `move(poses)`) so `gz_mission.py` runs as is | **stand-in done** (`V3Bridge`: clouds yes, camera no). Live version: a page in "puppet mode" that sets the robot's pose and renders the onboard camera; ~1-2 days | here + a patched page copy |
| 4 | Puppet mode in the page: the v3 robot only moves along x (`S.x`, small side offset `bz`, no heading), driven by the scripted autopilot. The brain needs x, y, heading, storey and mode (drive / crouch / fly animation) set from outside | needs a patched copy of the page, like `scripts/sim_ai_server.py` patches v3.0 in memory. The v3.1 sources are not built here (no Node / teardown toolchain on this PC): either Bashar builds `morphobot-v3.1.html`, or the patch targets v3.0 | new file here, sim untouched |
| 5 | Camera: render at the Gazebo camera's intrinsics (640 x 360, 96 deg, 0.21 m forward, 6.8 deg down) so `fusion.py` and `common.project` work unchanged | small (three.js camera settings) | page patch |
| 6 | Openings found from below stamped as DROP on the floor above (Check 2, cause 1) | **done as an option** (`--stamp-openings`); unsafe steps 215 -> 103, with item 6b down to 1-15 | here |
| 6b | Near wall solid to the sensors only (`V3_NEAR_WALL=1`) | **done as an option** | here (or in the page patch) |
| 6c | Floor-change rule: count only survivor belief a reachable viewpoint can see. Stand-in for now: `--min-stay 240` | stand-in done; proper fix ~0.5 day in a policy subclass | here |
| 7 | More than two floors, plus **façade windows** as portals (storey 0 -> street -> fly -> storey 2 window). The brain is hard-wired to 2 floors (`(2, nx, ny)` arrays, `fly(0/1)`) and has no outdoor flight | **largest item**: an N-floor version of `search_env` / `policies` and a façade-window finder from the upper Airy (the window sill and lintel are in the scan, `explore.js windowFit` does the same from the v3 2-D LiDARs); ~3-4 days | copies under here |
| 8 | V2 behind the fallen wall (0.55 m wall, slab 0.45 m above it): the camera at 0.32 m cannot see over it. v3 does a wheelie ("scout"). The brain needs a "look over" action: wheelie or a short hover | ~1 day | here |
| 9 | Crawl over the block field, fire / heat hazard on storey 3, oxygen delivery to V3 | v3 features with no AI counterpart: keep v3's own rules for them (hybrid) or leave them out of the AI run | - |
| 10 | PersonNet false alarms on v3 renders (Check 1) | use PersonNet v3 in the v3 sim, or fine-tune v4 on v3 + Gazebo | decision |
| 11 | TravNet on v3 geometry (Check 2) | items 6 + sensor-solid near wall first. Then, if needed, fine-tune with v3 scans (labels are free from `v3_world.label_rasters`) | decision |

Suggested order: 6c + the robot decision (closet door) -> 3/4/5 (live bridge with the rendered camera,
storeys 0 and 2-3, which already match the 2-floor brain) -> 7 -> 8.
That gives a fully AI-driven v3 run on storeys 2-3 first, then the whole building.

## Decisions needed (not made here)

- **Which robot?** v3 robot (step 5 cm, crouch gap 0.473 m, crawl, wheelie) or the Airy design robot (step 16 cm,
  SELF_BOX 1.04 x 0.68). Memory decision 12/12: keep the current Airy robot size, no retraining. The v3 run would
  then be "Airy robot in the v3 building", and the v3 crawl and wheelie are not used.
- **Retraining:** none was done (decision 12/12). Checks 1-2 show where v3 data would help.
- **Near wall:** sensor-solid in the AI run (recommended) or open as drawn.

## Run

```powershell
cd ai_detection_model
python sim_v3_ai/v3_world.py           # port check + per-storey labels -> outputs/sim_v3_ai/v3_labels.png
python sim_v3_ai/check_person.py       # Check 1 (about 30 s)
python sim_v3_ai/check_trav.py         # Check 2 (a few minutes); $env:V3_NEAR_WALL=1 for the sensor-solid near wall
python sim_v3_ai/check_ceiling.py      # Check 3
python sim_v3_ai/v3_mission.py --part ground   # Check 4, storey 0 (2-3 min)
python sim_v3_ai/v3_mission.py --part upper    # Check 4, storeys 2-3, as is
$env:V3_NEAR_WALL=1; python sim_v3_ai/v3_mission.py --part upper --stamp-openings --min-stay 240   # with the fixes

# live in the v3.1 simulator (Chrome opens and you watch it; add --headless to hide it). Needs, once:
#   pip install playwright;  python -m playwright install ffmpeg
python sim_v3_ai/v31_live.py --part ground            # ~5 min -> outputs/sim_v3_ai/live_ground.webm (+ .json .png _report.txt)
python sim_v3_ai/v31_live.py --part upper --fixes     # ~9 min -> outputs/sim_v3_ai/live_upper_fixes.webm
#   options: --person v3 (v3-trained detector), --speed 3 (animation x real speed), --shots 25 (screenshots), --no-video
python sim_v3_ai/serve_v31.py                         # only the v3.1 page from source (scripted), http://127.0.0.1:8770/
```

## Files

| File | What it is |
|---|---|
| `common_v3.py` | paths; puts `sim_gz/ai`, the package and `src/` on the import path |
| `v3_world.py` | `building.js` ported to Python (seeded streams bit-exact), z-up frame, per-storey traversability labels, optional sensor-only near wall |
| `airy_v3.py` | two Airy domes in the v3 building (exact ray casting with azimuth-sector culling), clouds in the robot frame |
| `check_person.py` | Check 1 |
| `check_trav.py` | Check 2 |
| `check_ceiling.py` | Check 3 |
| `v3_mission.py` | Check 4: `V3Bridge` (gz_bridge protocol) + the unchanged Gazebo brain on the v3 building; `make_env_class(modelled_camera=False)` is used by the live run |
| `serve_v31.py` | serves the v3.1 simulator from `morphobot-v3.1/` source (three.js r186 from `web/vendor/`), with optional in-memory overrides |
| `v31_live.py` | the live run: the server, three in-memory `page.js` edits, Chrome via Playwright, `BrowserBridge` (gz_bridge protocol: the v3.1 page renders the camera, `airy_v3` the clouds), the "AI SEARCH" panel, the video |
| `web/v31_ai_bridge.js` | in the page: moves the v3.1 robot to the brain's poses with v3.1's joint graph, renders the AI camera, draws the panel |
| `web/vendor/three/` | three.js r186 (the version v3.0 is built with), so the page runs offline |
