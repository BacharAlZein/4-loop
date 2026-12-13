# Simulation realism plan: tools, scenarios, recommendations (v3.0 → v3.x / v4.0)

> Written 2026-12-10. Deadline is **15/12/2026**, so section 1 is what fits in 5 days; the rest is for the defence Q&A ("future work") or after.
> Tags follow `PROJECT_KNOWLEDGE.md`: **[A]** = assumption to confirm, **[S]** = taken from a published source (listed at the end).

## 0. What v3.0 already does (from the built `morphobot-sim-v3.0.html`)

- Scenario: **earthquake + gas fire, 5-storey residential block**. Dispatch file says survivors on floors 0–3, gas fire on floor 3.
- Ground floor beam → crouch (V1); stairs collapsed → back out, **fly up the façade, enter by a window**; floor 2 crawl + wheelie (V2); floor 3 fire corridor + closet (V3); oxygen bottle drop; report to base.
- Has: route re-planning with reasons, battery Wh budget on route edges, barometer check on landing, heat reading, smoke %, LiDAR rays, modelled AI confidences.
- **Gap noticed:** the v3.0 source modules (`morph.js`, `world.js`, `perception.js` …) are not in this repo, only the built HTML. Commit the source folder so any teammate can rebuild. (Not found under `~/.claude/skills/teardown/sims` either.)

What v3.0 does **not** model yet, and examiners tend to ask about: sensor noise and failure, wind / prop wash, ground effect during kneel-and-flip take-off, battery voltage sag, comms loss indoors, GNSS loss indoors, the robot being wrong (false positives), and repeatability (does it work 1 time or 95 times out of 100?).

---

## 1. Do before the defence (fits in ~5 days, all inside the current single-HTML teardown sim)

Ranked by value-per-hour. Each one is a small change to `perception.js` / `sim.js` / `morph.js` plus one UI toggle.

| # | Change | Why it makes the sim more believable | Effort |
|---|---|---|---|
| 1 | **"Realism" toggle (`N` key): sensor noise on/off** | One switch that shows the ideal run vs the noisy run side by side. Cheap and very visible. | S |
| 2 | **LiDAR noise + dropout scaled by smoke** | Each beam: range += Gaussian σ (start σ = 0.02 m [S: sim-to-real study]; T-mini Plus datasheet accuracy should replace it [A]); each beam dropped with probability p = p0 + k·smoke. In the fire corridor the scan visibly thins and the robot has to slow down. | S |
| 3 | **GNSS fades indoors → EKF falls back to odometry** | GNSS fix only outdoors / near windows; indoors show "NO FIX · dead reckoning", a growing uncertainty ellipse, and the victim position reported with ± error. Matches the report's EKF design honestly. | S–M |
| 4 | **Battery: voltage sag, not just Wh** | 6S pack, V = OCV(SoC) − I·R_int. Hover current spikes show the voltage dip; a "land now" reserve (e.g. 20 % [A]) forces a decision. Standard Thevenin approach [S: multicopter endurance paper]. Mark R_int and capacity **[A]** until the thrust/battery test (elec-1). | M |
| 5 | **Wind gusts at the façade** | Outdoors only: wind = steady + low-pass-filtered white noise (Dryden-style shaping filter [S]). Drone drifts, controller corrects, landing on the window sill gets a tolerance check. Note: Dryden assumes forward flight; for hover just call it "filtered gust noise". | S–M |
| 6 | **Ground effect at kneel-and-flip take-off / landing** | Thrust gain near the floor (Cheeseman–Bennett: T_IGE/T_OGE = 1 / (1 − (R/4z)²) [S]). Shows the robot hovering with less throttle at 0.2 m, a small "bump" when it clears it. Also mention ATMO's finding that near-ground transformation aerodynamics are hard [S]. | S |
| 7 | **AI false positive / false negative event** | Once per run (seeded), the person detector sees a coat / mannequin at 82 % → robot stops, second look with thermal + CO2 → rejects it. Shows the decision layer is not naive. | S |
| 8 | **Comms loss + store-and-forward** | Signal strength drops per wall/floor crossed; below threshold the report is queued and the robot either continues (autonomy) or returns to a relay point. Victim reports are sent when the link comes back. DARPA SubT teams list this as a main challenge [S]. | M |
| 9 | **Multi-sensor victim confirmation** | Camera person-score + thermal blob + CO2 rise (> 2000 ppm is a RoboCup Rescue threshold [S]) + microphone. A CO2 sensor narrows the area, thermal confirms the spot [S: Sensors 2018 pilot study]. Show a small "evidence bar" per victim. **New hardware** (thermal camera, CO2 sensor, mic): mark as proposed, add to tracker under `elec` if the team agrees. | M |
| 10 | **INSARAG-style report** | Final report uses real USAR victim/structure marking (e.g. "L-1" live, "D-x" deceased, hazards, time) [S: INSARAG Vol III Annex B26]. Makes the output look like something a rescue team actually uses. | S |
| 11 | **Seeded randomness + "Run 100 trials" button** | Same seed = same run (repeatable for the defence video). Batch mode runs the autopilot headless N times with random noise / gusts / victim positions and prints success rate, mean time, mean Wh, failures by cause. Report a Wilson 95 % lower bound like reliability papers do [S]. This is the single strongest "it's an engineering result, not an animation" slide. | M |

S = a few hours, M = about a day.

**Suggested split (4 people, 5 days):** one person on 1–2–7 (perception), one on 3–8 (localization + comms), one on 4–5–6 (flight physics + battery), one on 9–10–11 (victims, report, batch runs). Merge on day 4, record the video on day 5.

---

## 2. New scenarios (pick at most one for the defence; others go in "future work")

All reuse the existing mode tree (drive / crouch / crawl / wheelie / fly) and the decision rules in `PROJECT_KNOWLEDGE.md` §5.

### S1. Flooded street (tracker `sim-4`) — recommended next
- Street with **0.15–0.3 m standing water** [A] over part of the route. The front LiDAR sees a flat specular surface (water returns are weak → high dropout), the camera classifies it as **impassable** → fly.
- Floating debris and a submerged car as obstacles; a **victim on a car roof** → hover, drop a supply (reuse the oxygen-bottle drop code as a life vest / water bottle).
- Wind is stronger over open water (reuse item 5). Battery budget decides "fly the whole stretch or land on a dry island halfway".
- Realism hook: landing rule "only land where LiDAR footprint is flat **and not water**".

### S2. Night / no-light search
- Same building as v3.0 but lights off. RGB person-confidence drops sharply; thermal carries the detection. Directly answers "what if there's no light?" [S: thermal vs RGB in rubble].

### S3. Aftershock during the mission
- Mid-run, a timed aftershock drops new rubble on the planned route → map is wrong → re-plan. Shows the planner reacts to change, not to a scripted map. Very cheap if `world.js` can add a block at runtime.

### S4. Comms-denied basement (DARPA SubT style)
- Basement car park, no GNSS, link only near the ramp. Robot explores, comes back to the ramp to upload. Showcases items 3 + 8.

### S5. Outdoor rubble field / Beirut-port-style blast zone
- Large area, many partially collapsed buildings. Robot does a **quick aerial survey** first (fly high, map), picks the building with the best chance of live victims (INSARAG structural triage idea [S]), then lands and drives in. Local relevance: after the 2020 Beirut blast, drones were used mainly for mapping, not victim search [S] — the morphobot fills that gap. Good story for the defence.

### S6. NIST-style test lanes (validation, not a story)
- A "test bay" with standard lanes modelled on the DHS-NIST-ASTM response-robot test methods (step fields, gaps, inclines, confined spaces) [S]. Each lane gives a pass/fail and a time. Lets you say "we evaluated against standard response-robot test methods" instead of only "our own scenario".

---

## 3. Tools found online (bigger upgrades, mostly post-deadline)

| Tool | What it gives | Fit for us |
|---|---|---|
| **Gazebo (gz) + ROS 2 + PX4 SITL** | Real physics, real flight stack, the same ROS 2 nodes as the Pi 5. Tilt-Ropter (hybrid aerial-ground) used Gazebo SIL/HIL [S]. | Best "real" next step for FYP report credibility; too big for 5 days. Start from PX4's X500 model and add wheel + transform joints [A: no transforming example found]. |
| **aerial-autonomy-stack** (arXiv 2602.07264) | ROS 2 framework, faster-than-real-time, PX4 models for Gazebo Sim [S]. | Template for the flight side. |
| **Rapier (WASM) with three.js** | Real rigid-body physics in the browser, built-in ray-cast vehicle controller with suspension [S]. | Could replace scripted wheel motion inside the teardown sim and still ship as one offline HTML (use the `-compat` build that inlines the WASM). |
| **RotorPy** (Python) / `drydenModelPython` | Quadrotor sim with Dryden wind; reference to port the gust filter to JS [S]. | Use as a reference to check item 5. |
| **ALDUS model / LiDAR degradation framework** (arXiv 2105.04193, 2512.08653) | Physics and phenomenological models for LiDAR in dust/smoke: attenuation, backscatter, dropout, outliers [S]. | Cite these to justify item 2's numbers. |
| **Claude Code MCP servers for ROS/Gazebo**: `ros-mcp-server` (robotmcp), `kvgork/gazebo-mcp`, AgenticROS | Let Claude start/stop/reset Gazebo, read topics, drive the robot from chat [S]. | Only useful once we move to Gazebo. Check license, last commit and ROS 2 distro before installing [A]. |
| **Skills**: "ROS Robotics Engineering", "robotics-code-generator" (skill marketplaces) | ROS 2 package / Gazebo code scaffolding [S]. | Third-party, unverified quality; we already have `teardown`, which is the right tool for the defence visuals. |
| **Monte Carlo + fault injection** (FailBench, CMU reliability work) | Method for item 11: inject noise/bias/dropout at set severities, report success rate with confidence bounds [S]. | Method only, implement ourselves in JS. |

**Recommendation:** stay in the teardown sim for the defence (items 1–11 + S1 or S3). Put "port to Gazebo + PX4 SITL with the same ROS 2 state machine" as the first line of Future Work.

---

## 4. Things to fix or flag while doing this

- Every new number (σ, dropout rates, R_int, wind speeds, CO2 thresholds) gets **[A]** or **[S]** in `PROJECT_KNOWLEDGE.md` and in the sim's info panel. The page already says AI values are modelled; say the same for noise and wind.
- The flight items (4, 5, 6) are only as good as the **thrust test (elec-1)**. Until then, show hover throttle as "assumed 0.55".
- Thermal camera / CO2 / microphone are **new hardware**, not in the FYP1 report or budget. Present them as proposed, or leave item 9 out.
- Don't revive rejected designs (one-leg-at-a-time, skids, omni rollers, N20 at the hip).

---

## Sources

- Tilt-Ropter hybrid aerial-terrestrial vehicle (Gazebo SIL/HIL): https://arxiv.org/pdf/2602.01700
- aerial-autonomy-stack (ROS 2, PX4, Gazebo Sim): https://arxiv.org/pdf/2602.07264
- Duawlfin drive-and-fly drone: https://arxiv.org/html/2505.13836v1
- ATMO paper and Caltech news: https://arxiv.org/html/2503.00609v1 · https://www.caltech.edu/about/news/mid-air-transformation-helps-flying-rolling-robot-to-transition-smoothly · control preprint https://arxiv.org/pdf/2506.14039
- NIST / ASTM response robot test methods: https://www.nist.gov/node/417766 · https://www.nist.gov/document/ground-tests-3-maneuvering-and-mobility-2022a2
- LiDAR in dust/smoke (ALDUS): https://arxiv.org/pdf/2105.04193 · LiDAR degradation framework: https://arxiv.org/pdf/2512.08653 · sim-to-real LiDAR noise σ = 2 cm: https://arxiv.org/pdf/2303.01899
- Multirotor ground/ceiling/wall effects: https://zenodo.org/records/3647908/files/Multirotor%20aerodynamic%20effects%20close%20to%20obstacles-preprint.pdf · https://par.nsf.gov/servlets/purl/10267925
- Battery / endurance models: https://arxiv.org/pdf/2109.04741 · https://pmc.ncbi.nlm.nih.gov/articles/PMC10422487 · https://ntrs.nasa.gov/api/citations/20230012868/downloads/NASA-TM-20230012868.pdf
- Dryden turbulence: https://en.wikipedia.org/wiki/Dryden_Wind_Turbulence_Model · https://github.com/radlab-sketch/drydenModelPython · https://www.mathworks.com/help/uav/ug/simulate-quadcopter-turbulence-CETI-model.html (hover caveat)
- GNSS-denied indoor SAR UAVs: https://arxiv.org/pdf/2502.20326v2 · Hybrid aerial-ground autonomy GPS-denied: https://arxiv.org/pdf/2409.09967 · DARPA SubT comms: https://arxiv.org/pdf/2301.00771v2 · https://arxiv.org/pdf/2110.04390
- Rapier vehicle controller: https://rapier.rs/javascript3d/classes/DynamicRayCastVehicleController.html · three.js RapierPhysics: https://threejs.org/docs/pages/RapierPhysics.html
- Thermal victim detection: https://pmc.ncbi.nlm.nih.gov/articles/PMC8588524
- CO2 + thermal + microphone under rubble: https://pmc.ncbi.nlm.nih.gov/articles/PMC5877370 · RoboCup 2000 ppm threshold: https://warwick.ac.uk/fac/sci/eng/meng/wmr/projects/rescue/sensors/
- INSARAG marking: https://bomberosbogota.gov.co/sites/default/files/documentos/INSARAG%20Guidelines%20Vol%20III%20-%20Annex%20B26%20-%20USAR%20Team%20Marking%20System%20and%20Signalling.pdf
- Beirut 2020 drone mapping: https://eena.org/blog/drone-mapping-in-the-beirut-explosion/ · Surfside robots: https://spectrum.ieee.org/building-collapse-surfside-robots
- Monte Carlo reliability / fault injection: https://www.cs.cmu.edu/~reliability · https://arxiv.org/pdf/2608.05313 · https://arxiv.org/pdf/2604.15890
- ROS/Gazebo MCP servers: https://glama.ai/mcp/servers/@kvgork/gazebo-mcp/blob/dfdabc3c8174fc4e88843d7fc4a5f476823cea65/README.md · https://www.mdskills.ai/mcp-servers/ros-mcp-server · https://awesome.ecosyste.ms/projects/github.com%2Fagenticros%2Fagenticros
