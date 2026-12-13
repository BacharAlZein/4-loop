# MorphoBot v4.0 — 3-D search & rescue with the trained networks in the loop

v3.1 moved along one line (x) plus altitude. v4.0 is a full 3-D site: the robot drives and turns in **x and z
(skid-steer, yaw)**, crouches, kneels & flips, and **flies in y** (with sideways strafe in manual mode). The two
networks trained in `ai_detection_model/` run **inside the page** (onnxruntime-web, WASM) on frames rendered from the
robot's own camera, and the mission depends on their answers.

v3.1 and every older version are untouched.

## Run it

The page loads ES modules and the `.onnx` files over HTTP, so open it from a local server at the **repo's `4-loop`
folder** (the models are read from `../ai_detection_model/outputs/...` relative to `4-loop`):

```powershell
npx http-server C:\cloud\fyp\4-loop -p 8765 -c-1
```

Then open `http://localhost:8765/morphobot-v4.0/?seed=1`. In Claude Code the launch config `tracker` does the same.

URL options: `?seed=N` (victim layout + noise), `?fp32` / `?int8` (network precision).
Everything is offline: three.js 0.186.1 and onnxruntime-web 1.20.1 are vendored in `vendor/`.

### Keys

| Key | Action |
|---|---|
| `Space` | pause / run |
| `1`–`4` | camera: follow · orbit · top · chase |
| `M` | manual: `W A S D` drive/turn, `Q E` strafe (air), `R F` up/down, `T` take off / land, `C` crouch |
| `Y` | show the LiDAR rays |
| `G` | ground truth (hidden victims) on the map |
| `I` | trained networks on / off (off = the labelled *modelled* fallback) |
| `N` | new scenario (next seed) |

The right panel shows the robot camera frame the networks see (with PersonNet boxes), the TerrainNet / PersonNet
gauges with their gates, image degradation buttons (smoke, dark, noise, dirty lens: the nets really get the degraded
frame), the live 2.5-D map, and the decision log. A report opens when the mission ends.

## The site (`site.js`)

24 × 18 m collapsed block: a two-room house with the roof fallen in (2.6 m walls), door A under a fallen beam
(0.48 m gap → crouch), door B blocked by a 0.55 m heap, an open middle door; a rubble ridge wall-to-wall across the
yard (≈0.6 m, no ground route north → a fly-over decision is forced), a crushed car, a rubble heap, and a pancaked
slab 1.6 m up. Three victims per seed: one in the house, one in the yard, one on the slab (only visible from the air).

## How the AI is used (not decoration)

1. **PersonNet (SSD-lite, int8, 320×320) finds people nobody told the robot about.** Each analysed frame (5 Hz) is
   decoded (anchors, box coder 10/10/5/5, NMS 0.55) and passed through the temporal gate (EMA 0.35, 4 frames,
   hysteresis 0.10, gate 0.80). The box centre gives a bearing; a LiDAR-style raycast along that bearing gives range →
   a 3-D position. The robot drives (or flies) to a 1.0–1.6 m stand-off point and must get a **second look ≥ 80 %**,
   or the detection is rejected as a false alarm.
2. **TerrainNet (MobileNetV2, 224×224) gates every fly-over.** When the planned route meets an obstacle above the
   0.05 m step with no gap under it, the robot halts facing it; only if TerrainNet's calibrated P(impassable) ≥ 0.85
   does it kneel, flip and fly. Otherwise the spot is marked blocked and the planner re-routes.
3. **Camera coverage drives the search.** Only frames the detector actually analysed count as "searched"; the next
   viewpoint is chosen by unseen-coverage gain per second of travel.

If the networks are off or fail to load, a modelled stand-in produces the confidences and the page says so.

## Autonomy stack

- **Sensors (`sensors.js`):** top LiDAR (horizontal 360°), side/front LiDAR (vertical plane, −170…170°, 1.5°, body
  wedge excluded, 5-beam median), σ = 2 cm range noise [A].
- **Map (`map.js`):** 0.1 m 2.5-D grid (lowest/highest surface per cell) classified by the FYP rules:
  FREE / CROUCH (gap ≥ 0.473 m) / FLY (≤ 2.0 m) / WALL / UNKNOWN. Cells only the top LiDAR has seen have unknown
  height (`unkH`): a wall to the wheels, plannable for the air layer. Front-LiDAR rays clear top-LiDAR marks they pass
  through; a top-LiDAR cell beside a measured crawl gap is treated as part of the gap; the robot's own footprint is free.
- **Planner (`planner.js`):** Dijkstra over (cell × {ground, air}); take-off/landing only on flat known patches;
  ground margin 0.5 m (turn in place), straight "squeeze" passages down to 0.32 m at ×6 cost; air margin 0.78 m
  (1.23 m prop span); air cost ×(1 + penalty) so it flies only when it must.
- **Mission (`mission.js`):** look around → go to best viewpoint → … ; scout (fly to unseen ground the wheels cannot
  reach / hover beside pockets hidden behind debris), aerial look-down on raised surfaces, person approach + second
  look, TerrainNet evaluation, hover landing scan before touch-down, bumper back-off, escape by air when wedged,
  **probe** (face a top-LiDAR-only obstacle so the vertical LiDAR measures the gap under it) when there is no known
  route home or to a person, then return to base.

## Tests

```powershell
node --test C:\cloud\fyp\4-loop\morphobot-v4.0\tests\core.test.mjs
```

10 unit tests (ray/box, heap, mode tree, decision rules per cell, top-surface vs gap, top-LiDAR unknown height,
planner fly-over, ridge closes the yard, victim placement, temporal gate) — all pass.

```powershell
node C:\cloud\fyp\4-loop\morphobot-v4.0\tests\headless.mjs 3
```

Headless mission without rendering. The networks are replaced by a stand-in (TerrainNet always confirms; PersonNet
fires when a victim is within 6 m, ±0.8 rad of the heading, with line of sight).

## Results (11/12/2026)

**Headless, seeds 1–8 (stand-in nets):** 16 / 24 victims confirmed, 0 false alarms, 7 / 8 runs back at the start,
mission time 263–359 s, 1–5 flights, 0.86–0.92 state of charge left. Misses: 3 of 8 slab victims, 4 house corners
behind debris, 1 yard victim. One run (seed 3) ends inside the house: 20 probes found no crawl-able exit after the
robot entered through the air, so it reports from there.

**In the browser with the real networks (seed 5):** back at the start at 296 s; 1 / 3 found — the room-A victim
"behind the door" (PersonNet 94 %, second look 98 %, position error ≈ 0.35 m); two fly-overs, each gated by the real
TerrainNet (93 % and 96 % ≥ 85 %); 0 false alarms, no console errors. On the same seed the headless stand-in finds all
three, so the yard (behind the car) and slab victims were missed by real PersonNet recall on the rendered figures, not
by the search. Inference on
WASM ×1 in a worker: TerrainNet ≈ 45 ms, PersonNet ≈ 120 ms per frame.

## Assumptions [A] (replace with measurements)

Drive 1.0 m/s, crouch 0.5 m/s, turn 1.1 rad/s, fly 1.2 m/s, climb 0.6 m/s, hover 440 W, battery 111 Wh,
camera horizontal FOV ≈ 96°, detector useful range 6 m, LiDAR range 12 m and σ 2 cm, footprint margins above,
max 20 probes per mission, time limit 900 s, return home below 30 % charge.

## Limitations

- The rendered site is not the photographs the nets were trained on: real PersonNet scores on these figures are an
  out-of-distribution check, not a validation.
- No localisation error: the robot knows its pose (v3.1's EKF/GNSS model is not ported yet).
- Air layer cannot pass a 1.4 m doorway (0.78 m margin), and 2.6 m walls exceed the 2.0 m fly-over rule, so the house
  is entered on the ground (door A crouch, door B fly-over of the heap) or from the slab side.
- Batches of hundreds of seeds are not built in (headless runs are ~1 s per seed in Node; a runner like v3.1's `T` is a
  natural next step).
