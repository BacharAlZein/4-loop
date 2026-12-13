# MorphoBot v5.0: 4-storey burning block, trained networks in the loop, linked to the control room

v5.0 combines **v4.1** (full 3-D world, the trained networks running on the robot's rendered camera, the robot's own
2.5-D map, multi-modal planner, mission FSM, smoke and heat) with **v3.0's multi-storey building**. It is also the
first version that talks to the **Ground Station control room** (`../ops/`), which runs on its own port.
v3.x, v4.0 and v4.1 are untouched.

## Run it

Two servers, two ports:

```powershell
# 1. the simulation (static files), port 8765
npx http-server C:\cloud\fyp\4-loop -p 8765 -c-1
# 2. the control room + message bus, port 8766 (no npm install, plain Node)
node C:\cloud\fyp\4-loop\ops\server.mjs
```

- Simulation: `http://localhost:8765/morphobot-v5.0/?seed=3`
- Control room: `http://localhost:8766/` (other laptops on the same network: `http://<this PC's IP>:8766/`)

URL options: `?seed=N`, `?ops=off` (no control room), `?ops=192.168.1.20:8766` (control room on another PC),
`?fp32=1` / `?int8=1` (network variants, as v4.0).

Keys are as in v4.0, plus **V**, which cycles the floor shown in the cut-away (auto → 0 → 1 → 2 → 3 → all).
Floors above the one you watch are hidden. The robot's camera still sees every ceiling.

## The building (`site.js`)

24 × 18 m fenced yard. The building is 18.4 × 11.4 m, **4 storeys of 3.0 m** (slab 0.2 m, 2.8 m clear), with a roof.

| Floor | What is there |
|---|---|
| 0 | v4.1 flats: main door, fallen beam in the corridor (0.48 m: crouch), 0.55 m rubble heap wall to wall (fly over after TerrainNet ≥ 85 %, or go round through rooms 3–4). The slab above the **hall** has punched through: a 2.6 × 2.6 m hole to floor 1 |
| 1 | Open-plan offices with columns, a store room (NE), a glass meeting room (NW), desks you can drive under (0.74 m) and cabinets. A 2.6 m collapsed bay in the slab above, with its fallen piece lying here. Blown-out balcony opening in the south façade (west) |
| 2 | Offices with the **fire**, a burning desk cluster at (−3.2, −2.8). Hole down to floor 1. Balcony opening (east) |
| 3 | Offices under the roof, **smoke-logged** (the smoke rose from floor 2 [A]). Balcony opening (centre), so it can only be reached from outside |

There is one victim per floor (4 per seed), each placed by the seed among 4–5 candidate spots.

**What the robot is told before the mission [A]:** the building outline, the number of storeys and the storey height,
as a fire crew would know from the street. It is *not* told the openings, the holes, the rooms or the victims.

## What is new in the robot's software

- **Map stack (`map.js`).** There is one v4.0 2.5-D map per storey. Every LiDAR return goes to the storey it belongs
  to, by its height and by which way its surface faces (a ceiling belongs to the storey below it). So looking down a
  hole maps the floor below, and looking up the façade from the yard maps the walls of the upper floors.
  - Returns ≥ 2.6 m above a storey's floor are its **ceiling**, not an obstacle. Without this rule every obstacle
    under a ceiling would read as a wall.
  - New class **DROP** (no floor): the front LiDAR's beam *crossed a slab level without a return* (a hole), or the cell
    is open air outside the outline on an upper storey. The wheels never enter it, and the robot never lands on it.
- **Planner (`planner.js`).** Dijkstra over (storey, cell, ground/air). The robot changes storey only in the air,
  either outside the outline (open air, known in advance) or through a hole it has *seen*. The hole must be wide
  enough for the 1.23 m prop span (0.72 m round the centre). Take-off and landing spots must be 0.68 m clear of
  anything overhead (a table top would catch the props).
- **Physics (`robotsim.js`).** Heights are absolute and slabs hold the robot up. If it drives its centre over a hole,
  it **falls** to the floor below (`R.crash`) and the mission ends. A climb into a ceiling is stopped by a vertical
  bump.
- **Mission (`mission.js`).** The search runs floor by floor from the bottom up. The search on each floor is v4.1's.
  When a floor is done, the robot moves to the next one. If it has no way in yet, it **surveys the façade**: it flies
  up outside, hovers 2.4 m out facing the building and sweeps ±60° so the LiDARs find an opening and map the floor
  through it. A hole the front LiDAR has looked through also leads up or down. The onboard drop check stops the
  wheels before any mapped hole, whether the autopilot or an operator is driving.
- **Fire (`fire.js`).** The fire is on floor 2, floor 3 is smoke-logged, floor 1 gets a little smoke at the collapsed
  bay, and floor 0 none. All numbers are [A], as in v4.1.

## Control room link (`ops-link.js`)

What it sends up: telemetry at 4 Hz, the maps of changed storeys every 2 s (one byte per 0.1 m cell, run-length
encoded), a camera frame every second, the mission log, and victim reports (ID, time, storey, x/z on *our* map, ±,
PersonNet confidence, camera still). What it receives: operator commands, each acknowledged when received, and
teleop keys.

**The radio is modelled** with the v3.1 numbers: the base station is on a 2 m mast at the start point; losses are
free space + COST 231 multi-wall (6.9 dB per wall, 18.3·n^((n+2)/(n+1)−0.46) dB for n floors) + 4 dB slow fading,
and the threshold is −85 dBm. When the link is down:

- telemetry stops;
- commands are not delivered (the operators see "no ack");
- victim reports are stored and sent when the link comes back;
- the robot carries on by itself.

Failsafes [A]:
- driven by hand and the link is down for more than 3 s → back to autonomous;
- paused and the link is down for more than 30 s → it resumes.

## Tests

```powershell
node --test C:\cloud\fyp\4-loop\morphobot-v5.0\tests\core.test.mjs      # 15 tests
node C:\cloud\fyp\4-loop\morphobot-v5.0\tests\headless.mjs 3 2400        # a full mission without rendering
```

The headless run uses stand-in networks: TerrainNet always confirms, and PersonNet fires on a victim within 6 m in
front with a line of sight.

## Getting unstuck (onboard, in this order)

1. Bumper: the touched spot is marked (it grows when hit again). Five bumps in 30 s → give up that goal.
2. Wedged → **back out along its own track** (known to be clear). If that makes no progress in 4 s →
   **lift straight up** (escape by air). A climb into something overhead slides sideways off it.
3. Airborne with nowhere to go, or "land in place" blocked → **fly to the nearest checked landing spot**
   (flat, profiled floor, nothing overhead). Never straight down a hole.
4. Still airborne after 60 s of failed attempts → **forced landing** where it is, logged as a risk (a prop may touch
   debris). Before this rule, a robot pinned between a table top and debris hovered until the battery was empty.
5. Boxed in by its own marks → forget bumper marks, and hot-air marks next to it once the air has cooled.
6. A floor is never written off from mid-air or while the robot is boxed in. A floor written off as "no way in"
   gets one more try when the robot is back at the start.

## Results (13/12/2026, headless, stand-in networks, seeds 1–12, 2400 s limit)

| | |
|---|---|
| Victims found | **40 / 48 (83 %)**: floor 0 10/12 · floor 1 11/12 · floor 2 (fire) 10/12 · floor 3 9/12 |
| All four floors, all four victims | 7 / 12 seeds (2, 3, 4, 5, 7, 9, 12) |
| False positives confirmed | 0 (2 false alarms rejected by the second look) |
| Crashes (fell through a hole) | 0 |
| Back at the start | 9 / 12, typically after 1050–1550 s with 50–70 % battery |
| Run time | ~4 min per mission on this PC, 12 in parallel ~10 min |

The same seed gives the same run (the batch above was run twice with identical results).

**Browser, real networks:** the page loads both networks (TerrainNet fp32, PersonNet int8, WASM) with no console
errors, links to the control room, streams to it, and obeys its commands. Tested by hand: pause/resume, send to a
point, e-stop from a non-controller, a control handover between two operators, and driving by hand. A full mission
with the real networks has **not** been timed yet: about 12,000 analysed frames at ~0.3 s each, roughly an hour.

## Limitations (honest list)

- **Failures in 5 of 12 seeds:**
  - seed 1: flew into the corridor dead end west of the crouch beam and never found the way back out;
  - seeds 6 and 8: missed the floor-0 victim;
  - seed 10: ran out of time on floor 3;
  - seed 11: ended on floor 2.
  These come from the recovery logic, not the sensors. The headless runner (`tests/headless.mjs`) reproduces each
  one.
- The stand-in PersonNet in the headless runs is ideal (fires within 6 m with line of sight). With the real network
  on rendered figures, expect misses and false positives as in v4.1 (seed 3 there: 1 false positive at 96 %).
- The robot knows its own position exactly: no drift model (v3.1 had one; not ported).
- The fire, the smoke spread between floors and the radio model are simple analytic fields. Every number is **[A]**.
- **Not modelled:**
  - stairs (the robot cannot climb them, so they are left out);
  - window sills: openings are full-height balcony doors, because the 2.5-D map cannot represent a sill under an
    open window;
  - wind at the façade (v3.1 had it).
- The 1.6 m fly-over limit under a 2.8 m ceiling is our rule [A]. v4.x used 2.0 m outdoors.
