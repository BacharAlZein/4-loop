# MorphoBot v4.1 — burning building, 3-D search with the trained networks in the loop

v4.0 (earthquake yard) with a new scenario, in the spirit of v3.0's gas fire: a single-storey apartment block
(18 × 11 m inside a fenced yard) with a fire in the corridor. v3.x and v4.0 are untouched.

## Run it

```powershell
npx http-server C:\cloud\fyp\4-loop -p 8765 -c-1
```

Open `http://localhost:8765/morphobot-v4.1/?seed=3`. Keys and camera controls are the same as v4.0
(`../morphobot-v4.0/README.md`).

## The building (`site.js`)

Four rooms along a corridor, two flats and an entrance hall, one main door. Furniture (beds, sofas, tables to drive
or crouch under, a kitchen counter), ceiling debris, a fallen beam across the corridor (0.48 m gap → crouch), and a
burning pile in the corridor between rooms 3 and 4. The door between rooms 3 and 4 is the only way round the fire.
Three victims per seed: one in the west part, one in the middle, one **behind the fire**. The walls (2.8 m) are above
the 2.0 m fly-over limit; the roof is left off for the view.

## The fire (`fire.js`)

Smooth analytic fields that grow with time (not a flow simulation). All numbers are [A].

- **Smoke** thickens and its layer comes down from the ceiling. It hazes the camera frames the networks get, shortens
  the range at which a frame counts as "searched", and makes LiDAR beams drop (no data) or read up to 8 cm long.
- **Heat** is inferred from the barometer (there is **no thermal camera** on the hardware): at the flag level the robot
  marks the ground ahead as no-go, backs off and re-plans. Heat also drains the battery.

The AI roles are those of v4.0: PersonNet finds victims (second look required), TerrainNet gates fly-overs. **Neither
network detects fire.**

## Tests

```powershell
node --test C:\cloud\fyp\4-loop\morphobot-v4.1\tests\core.test.mjs
```

12 tests, all passing. `node tests\headless.mjs <seed>` runs a mission without rendering, with a stand-in for the
networks.

## Results (12/12/2026)

- **Headless, seeds 1–8 (stand-in nets):** 20 / 24 victims. Not every run gets home: some stop inside the building or
  run close to the 900 s limit.
- **Browser, real networks, seed 3 (to 594 s, mission not yet finished):** 2 of 3 real victims confirmed — behind the
  fire (99 %) and room 2 (95 %) — and **1 false positive** confirmed at 96 % near (−4.6, 1.2) in the west flat,
  where there is no person. The second look did not reject it. No console errors.

## Limitations

- The networks were not trained on rendered or smoky images; the false positive above shows it.
- The robot knows its own position exactly (no drift model).
- One floor only: the 2.5-D map cannot do v3.0's five storeys.
- The route home can fail from inside the building, and the search is slower than v4.0 (roughly 300–900 s).
