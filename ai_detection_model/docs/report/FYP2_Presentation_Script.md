# FYP2 Defence: Presentation Script for Claude in PowerPoint

Paste everything below the line into Claude in PowerPoint. Images are listed under each slide with their file path in
the repository. Claude in PowerPoint cannot open local files, so it will leave a labelled placeholder: insert each
image yourself afterwards (Insert → Pictures).

Every figure that exists in the repository is named with its path; a placeholder marked **[team]** is a picture only
the team has (a CAD render, simulator screenshots, photos from the references): add it after the deck is built.

Before pasting, fill in the two items marked **[team]**: the BAU course names and codes (slide 32) and, if you want
them, the milestone dates (slide 7). They are not in our reports, so they were not invented here.

The deck follows the official FYP2 outline: Introduction (objectives, literature review), Planning (engineering
techniques and standards, tasks and milestones, budgeting), Design (alternative designs, block diagrams),
Implementation (output, analysis), Conclusion (novelty, future work), use of knowledge from previous courses,
references. At about 40 seconds per slide it runs 22–25 minutes; slides marked *(backup)* can be skipped if time is
short.

---

Create a professional 34-slide presentation for a university final-year-project defence (Beirut Arab University,
Electrical & Computer Engineering). Follow the design rules first, then build the slides exactly as listed. Put the
text under "Notes" into the speaker notes of each slide, not on the slide.

## Design rules

- **Background:** plain white on every slide. No gradients, textures or stock photos.
- **Colours:** titles in dark navy #1F3A5F; body text in near-black #222222; accents in teal #2E7D7A (ground / AI),
  burnt orange #B3541E (aerial / hardware) and grey #5F6B7A (secondary text). Use accents sparingly: one key number
  or one highlight per slide.
- **Fonts:** Calibri (or Aptos). Titles 30–34 pt, bold. Body 18–22 pt. Never below 16 pt, including tables (the
  references slide may use 14 pt).
- **Section label:** above every title (except the title slide), a small 14 pt grey label with the outline section,
  for example "Planning · Budgeting". It tells the jury where we are in the outline.
- **Titles:** each title is a full-sentence key message (for example "The AI search finds 97% of survivors"), left
  aligned, with a thin teal line under it.
- **Layout:** generous margins and at most 5 bullets per slide, each under 12 words. Use two columns (text left,
  figure right) when there is an image. Make images large: at least half the slide.
- **Key numbers:** show as big "stat cards": the number in 40–48 pt navy or teal, with a one-line label in grey under it.
- **Tables:** light grey header row (#D9D9D9), thin grey borders, no zebra stripes, 16–18 pt.
- **Block diagrams:** rounded rectangles with a thin border, teal for AI / software blocks and orange for hardware
  blocks, dark grey arrows, labels inside the boxes at 16 pt or more.
- **Footer on every slide except the title:** left "Multi-Modal Morphobot · FYP2 · BAU ECE", right the slide number,
  10 pt grey.
- **Image placeholders:** a light grey rectangle (#F2F2F2) with the file name in 12 pt grey, at the size the image
  should have.
- **Do not** add clip art, icons with text inside, animations beyond a simple appear, or emojis.

## Slides

### Slide 1: Title
- Title: **AI-Driven 3D-Printable Multi-Modal Robot for Autonomous Terrestrial–Aerial Obstacle Avoidance**
- Subtitle: Final Year Project II: Design, Implementation and Results
- Names: Ahmad Hassan · Ali Yehya · Bachar Al Zein · Mohamad Fakih
- Supervisor: Prof. Ali M. Haidar, Head of Electrical & Computer Engineering Department
- Beirut Arab University · Fall 2026-2027
- Image (right half): `ai_detection_model/docs/report/figures/v16_dashboard_crawl.png` (cropped to the 3-D view of the robot)
- Notes: Good morning. FYP1 designed a robot that drives on the ground and turns into a drone when the ground path is blocked. Today we show how the design changed in FYP2, how we implemented it, and what the results are.

### Slide 2: Outline
- Section label: none
- Two columns, each item a short line, the current section never highlighted:
  - Left: **Introduction** (objectives, literature review) · **Planning** (engineering techniques and standards, tasks and milestones, budgeting) · **Design** (alternative designs, block diagrams)
  - Right: **Implementation** (output, analysis) · **Conclusion** (novelty, future work) · **Use of knowledge from previous courses** · **References**
- Notes: This is the structure of the talk. Implementation and results take most of the time, but we first show what changed in the design since FYP1, because almost every layer was updated.

### Slide 3: In a collapsed building, ground robots get stuck and drones run out of battery
- Section label: Introduction
- Left: three short bullets
  - Rubble, gaps and fallen slabs stop wheeled robots
  - Drones can cross them but fly for minutes, not hours
  - Our robot drives by default and flies only when it must
- Right: two stat cards: "Drive: low energy" (teal) and "Fly: crosses anything" (orange)
- Image (right, under the stat cards): `ai_detection_model/docs/report/figures/v16_dashboard_crawl.png` (cropped to the collapsed-building view)
- Notes: The application in FYP2 is search and rescue after an earthquake or explosion. The robot has to enter a building without a plan, find survivors on several floors and tell the rescue team where they are.

### Slide 4: Seven objectives from FYP1, one added in FYP2
- Section label: Introduction · Objectives
- Table: # | Objective | FYP2 change
  - 1 | Modular 3D-printable chassis | arm-wheel 1.2 CAD from one source
  - 2 | Wheel-to-thruster transformation | new "kneel and flip" leg
  - 3 | AI mode decision layer | survivor detector + traversability map + AI search
  - 4 | Sensor-based safety | two 3-D LiDARs; rules decide, not the camera
  - 5 | Structured control architecture | mission state machine, 8 states
  - 6 | Simulation-based validation | became the main implementation
  - 7 | Cost-effective, scalable design | budget revised to ≈ $4,740
  - **8** | **Autonomous search and rescue (new)** | **find, confirm and report survivors**
- Highlight row 8 in teal.
- Notes: Objectives 1 to 7 are the FYP1 objectives; each one was kept and extended. Objective 8 is new: the robot must enter a collapsed multi-storey building without a floor plan, decide by itself when to drive, crawl, crouch or fly, and hand the rescue team a report in the international INSARAG format.

### Slide 5: Existing multi-modal robots work, but are complex and costly to reproduce
- Section label: Introduction · Literature Review
- Table: System | Contribution | Limitation for us
  - M4 Morphobot [6] | Wheels repurposed as thrusters | Research-grade, complex
  - ATMO [7] | Dynamic ground–air transition | Advanced morphing and control
  - Quadroller [3] | Rolling–flying quadrotor | Limited transformation
  - Hybrid mobility [2] | Drive first, fly when needed | Heavy autonomy stack
- Bottom box (grey): **Gap:** a simple, printable, reproducible robot with a safe, explainable decision to fly
- Two small image placeholders above the table, side by side: **[team]** photo of M4 [6] and photo of ATMO [7], each with "Source: [6]" / "Source: [7]" under it
- Small line: Added in FYP2: Gazebo [13], MobileNetV3/SSD [14, 15], U-Net [16], frontier exploration [18], PX4 [21], ROS 2 [22]
- Notes: The literature shows that combining driving and flying works, M4 and ATMO in particular. But these platforms are research-grade and expensive. Our gap is a printable, modular robot whose decision to fly is simple and safe. In FYP2 we added literature on simulation, lightweight detection and segmentation networks, autonomous exploration and the flight stack.

### Slide 6: We followed proven engineering techniques and ten international standards
- Section label: Planning · Engineering Techniques and Standards
- Left column, "Techniques" (bullets):
  - Simulation first: three levels, each feeding the next
  - Design for additive manufacturing; one-source parametric CAD
  - Train / test split by building; deploy with ONNX → TensorRT
  - "AI proposes, rules decide" safety supervisor
  - Seeded, repeatable trials with 95% confidence intervals
- Right column, "Standards" (table, two columns: Area | Standard):
  - Additive manufacturing | ISO/ASTM 52900, 52910
  - Machine and UAV safety | ISO 12100, ISO 21384-3
  - AI and software | ISO/IEC 23053, IEEE 730
  - Battery and wiring | IEC 62133-2, IPC-A-610
  - Added in FYP2 | IEC 60825-1 (laser), INSARAG 2020
- Notes: The two standards added in FYP2 come from the new design: the 3-D LiDARs emit laser light, so only Class 1 eye-safe units may be used near people, and the robot's report follows the INSARAG guidelines used by international rescue teams. The Wilson interval is how we report every success rate.

### Slide 7: Work was split into four areas, each with an owner
- Section label: Planning · Tasks and Milestones
- Table: Area | Owner | Main tasks
  - AI | Ali Yehya | retrain FYP1 model, survivor detector, traversability net, AI search, live Gazebo missions
  - Simulation | Bachar Al Zein | leg versions v1.0–v1.6, rescue scenario, v3.1 realism, 100-trial batch
  - Electronics | Ahmad Hassan | new board and architecture, revised budget, thrust test plan
  - Design | Mohamad Fakih | arm-wheel 1.2 CAD, project files, print and assembly plan
- Bottom: a milestone line, left to right (teal dots, no dates unless filled in **[team]**):
  M1 FYP1 design → M2 leg frozen (v1.6) → M3 mission simulator, 100/100 → M4 networks trained → M5 100-building benchmark → M6 live missions → M7 report and defence (15 Dec 2026)
- Image placeholder (bottom right, small): **[team]** screenshot of the GitHub task tracker page
- Notes: Tasks were tracked on a shared GitHub tracker with an owner and a status for each item. The milestones follow the three simulation levels: first the mechanism, then the full mission with realism, then Gazebo with the trained networks.

### Slide 8: The revised design costs ≈ $4,740, so we validated everything in simulation first
- Section label: Planning · Budgeting
- Table: Item | FYP1 | FYP2
  - Flight controller | SpeedyBee H7, $90 | Pixhawk 6X, $400
  - LiDAR | 2 × 2-D T-mini Plus, $120 | 2 × 3-D Airy, $2,198
  - Real-time controller | Pico, $20 | ESP32-S3, $20
  - Mission computer, camera | missing | Pi 5 + camera, $155
  - Wheel motors | 2 × N20, $50 | 4 × N20, $100
  - **Total** | **$2,145** | **≈ $4,738**
- Native PowerPoint chart (right, half the slide): stacked bar chart, two bars "FYP1" and "FYP2", in USD by category:
  FYP1: compute and controllers 560 · sensors 155 · actuation 530 · propulsion 460 · structure and power 440 (total 2,145);
  FYP2: compute and controllers 1,000 · sensors 2,258 · actuation 580 · propulsion 460 · structure and power 440 (total 4,738).
  Colour LiDAR-heavy "sensors" in orange, the rest in greys.
- Stat cards (under the chart): "46% of the cost: the two LiDARs" (orange) · "4.2–4.6 kg robot mass" (grey)
- Notes: The new design is more than twice the FYP1 estimate, mostly because two 3-D LiDARs replace the 2-D units. With a 15 to 20 percent contingency it reaches about 5,450 to 5,690 dollars, before shipping. Together with the situation in Lebanon this made a physical build impossible within the project, so we decided to validate every design decision in simulation before spending money.

### Slide 9: Every layer of the design was updated in FYP2
- Section label: Design
- Table (3 columns: Area | FYP1 | FYP2), rows:
  - Leg | 2 servos on one axis | 1 servo per joint, "kneel and flip"
  - Flight controller | SpeedyBee H7 | Pixhawk 6X (PX4)
  - Real-time control | Raspberry Pi Pico | ESP32-S3
  - LiDAR | 2 × 2-D T-mini Plus | 2 × RoboSense Airy 3-D
  - AI | 1 terrain classifier | survivor detector + traversability net + AI search
  - Navigation | GNSS + PID | indoor scan matching, no GNSS, no plan
- Notes: This is Table I.1 of the report. Each change is marked "FYP2 update" in its chapter. The next slides show the alternatives we compared before choosing.

### Slide 10: Six leg designs were simulated; one servo per joint won
- Section label: Design · Alternative Designs
- Table: Version | Idea | Outcome
  - FYP1 | 2 servos on one axis, arm turns 90° | Replaced: wheels scrub on the ground
  - v1.2 | Legs transform one at a time | Rejected: unstable
  - v1.3 | Helicopter skids, wider base | Rejected: base too long
  - v1.4 / v1.5 | Omni-rollers with thrust assist | Rejected in design review
  - – | N20 by belt or from underneath | Rejected in design review
  - **v1.6** | **One servo per joint, kneel and flip** | **Chosen**
- Highlight the v1.6 row in teal.
- Image placeholder (right, half the slide): **[team]** screenshots of the leg versions v1.2, v1.3, v1.5 and v1.6 from the browser 3-D simulator, in a 2 × 2 grid, the v1.6 one framed in teal
- Notes: Each idea was built in our browser 3-D simulator and checked before any CAD. We keep the rejected versions in the report so they are not proposed again. v1.6 adds crouch and crawl modes and two perpendicular LiDARs.

### Slide 11: For sensing and AI we chose the options that measure, not guess
- Section label: Design · Alternative Designs
- Table: Decision | Alternative | Chosen | Why
  - LiDAR | 2-D T-mini Plus | 2 × 3-D Airy | sees overhangs, holes, rubble height
  - Terrain AI | passable / impassable classifier | TravNet map | says where and how high
  - Survivors | none in FYP1 | PersonNet v4 | detects people
  - Search | frontier exploration | AI search | 97% vs 83% found
  - Who decides to fly | camera network | geometric rules | camera cannot trigger alone
- Image (right, narrow column): `ai_detection_model/docs/report/figures/fyp1_transition_flow.png` with the caption "FYP1: the camera's 85% rule triggered the transformation"
- Notes: Every alternative in the left column was implemented and measured against our choice, so these are tested decisions, not preferences. For example, frontier exploration found 83 percent of survivors and our AI search 97 percent, on the same 100 unseen buildings.

### Slide 12: The electronics split thinking, deciding and acting
- Section label: Design · Block Diagrams
- Image (left, large): `ai_detection_model/docs/report/figures/fig_hw_arch.png`
- Right bullets:
  - Jetson Nano: the neural networks
  - Raspberry Pi 5: mission, maps, decisions
  - Pixhawk 6X: flight control (PX4)
  - ESP32-S3: servos and wheel motors
  - 2 Airy LiDARs: full 3-D view up and down
- Notes: The AI only proposes; the rules on the Pi decide; the Pixhawk and the ESP32 execute and keep their own failsafes. The link types are planned and will be confirmed on the bench.

### Slide 13: The AI and mission software: networks propose, the Pi 5 decides
- Section label: Design · Block Diagrams
- Image (full width, large): `ai_detection_model/docs/report/figures/fig_ai_software.png` (sensors → TravNet, PersonNet and scan matching → belief map and opening finder → AI search and mode rules → ESP32-S3 and Pixhawk; the 8 mission states along the bottom)
- No bullets: the diagram is the content.
- Notes: Both LiDAR clouds feed TravNet, which maps where the robot can go, and the scan matcher on the Pi 5, which keeps the position without GNSS. The camera feeds PersonNet. The survivor belief map and the slab-opening finder feed the AI search, which chooses where to look next; the mode rules, not the networks, choose how to move. The state machine confirms a survivor only after three sightings from two viewpoints, then sends the report.

### Slide 14: The "kneel and flip" transformation causes zero wheel scrub
- Section label: Design
- Image (top, full width): `ai_detection_model/docs/report/figures/v16_modes.png`
- Stat cards: "0 mm wheel scrub" · "18–21 kg·cm peak servo load (rating 45)" · "4.9 s drive → air"
- Image placeholder (bottom right, small): **[team]** SolidWorks render of the arm-wheel 1.2 (arm 235 mm, Ø400 mm ring-gear wheel)
- Notes: Each leg now has a hip-pitch servo and a roll servo. The robot kneels onto four short feet, the wheels roll outward and lift 2 cm, then the arms flip to thrusters with nothing touching the ground. The servos never exceed half their rating. The arm is 235 mm long and the 400 mm wheel ring doubles as the propeller guard.

### Slide 15: Measured size and sensor coverage set the rules for when to crawl, crouch or fly
- Section label: Design
- Left table: Measured ahead | Mode
  - Obstacle ≤ 5 cm | Drive
  - Obstacle ≤ 12 cm | Crawl
  - Overhang gap ≥ 0.473 m | Crouch
  - Higher, ≥ 0.8 m clear above | Fly over (halt at 0.85 m)
  - Opening in the slab | Fly up / down (side ≥ 1.19 m)
- Right image: `ai_detection_model/docs/report/figures/sensor_coverage.png`
- Small caption under the image: Two Airy domes; blind band 0.19–0.41 m; the camera sees the floor from 0.61 m
- Image (bottom, full width, short strip): `ai_detection_model/docs/report/figures/v16_envelope.png` (measured envelope per mode, side and plan views)
- Notes: The thresholds come from the real v1.6 robot, measured from its 70 meshes: 0.83 by 0.32 metres on wheels, up to 1.31 metres long kneeling and 1.08 metres wide in flight. The figure shows a design finding: between 0.19 and 0.41 metres the LiDARs see nothing close to the robot, so we propose tilting the lower dome.

### Slide 16: We implemented the robot in three simulation levels
- Section label: Implementation
- Image (top, full width): `ai_detection_model/docs/report/figures/fig_toolchain.png`
- Bullets:
  - Level 1: mechanism and transformation (v1.6, v2.0)
  - Level 2: full rescue mission with realism (v3.1)
  - Level 3: Gazebo with rendered sensors and the trained networks
- Notes: Each level answers a different question: does the mechanism work, does the whole mission work with noise and failures, and does the AI work on sensor data it has never seen.

### Slide 17: Demo: the robot searching a collapsed building by itself
- Section label: Implementation · Output
- Full-slide video placeholder: `ai_detection_model/outputs/search/gz_mission_s137_ai_search_v16phys.mp4` (play about 2 minutes from the start)
- Small caption: Gazebo Harmonic · unseen building · no floor plan · real trained networks · full sensor noise
- Notes: This is a live mission in a building the AI never saw. Top left is the real v1.6 robot, checked against every wall; next to it the robot's camera with the survivor detector; on the right the map the robot builds itself. Every decision here is made by the AI.

### Slide 18: The full rescue mission succeeded in 100 of 100 randomised trials
- Section label: Implementation · Output
- Image (right): `ai_detection_model/outputs/sim_v3_ai/live_ground_shots/page_002.png`
- Stat cards (left): "100 / 100 missions" · "≥ 96.3% (Wilson 95% lower bound)" · "179 s and 12.7 Wh per mission"
- Bullets: LiDAR noise, GNSS loss indoors, battery sag, wind, radio loss, a false alarm in every run
- Notes: This is the v3.1 simulator: a five-storey block after an earthquake and a gas fire. The realism layer adds sensor noise, battery sag, wind gusts and radio loss. The 96.3% is the lower bound of the 95% confidence interval. The building is fixed, so for variety we use Gazebo next.

### Slide 19: In Gazebo, every building is new and the sensors are rendered *(backup)*
- Section label: Implementation · Output
- Bullets:
  - Random 2-storey collapsed building for every seed
  - Rendered camera and two 3-D LiDARs
  - 12,000 samples from 40 buildings; test buildings never seen in training
- Image (right): `ai_detection_model/outputs/search/gz_mission_s137_ai_search_v31_demo_dashboard.png`
- Notes: Gazebo Harmonic gives us the same data the robot would see. The split is by building, so test results are on buildings the networks never saw.

### Slide 20: We retrained the FYP1 classifier, then replaced it
- Section label: Implementation · Output
- Stat cards: "44% → 87% indoor accuracy" · "25% → 2.5% false transformations"
- Image (right): `ai_detection_model/outputs/reliability/terrain_versions.png`
- Bullet: A classifier says "passable or not", but not where, how high, or whether a person is there
- Notes: Tested indoors, the FYP1 model reached only 44% and would transform unnecessarily one frame in four. Retraining fixed that, but rescue needs a map and a person detector, so we moved to two dedicated networks.

### Slide 21: PersonNet v4 finds survivors with 0.4% false alarms
- Section label: Implementation · Output
- Stat cards: "AP50 0.868 (COCO: 0.264)" · "98% recall under 2 m" · "0.4% false-alarm frames"
- Image (right): `ai_detection_model/outputs/person_v4/plots/test_results.png`
- Notes: SSDLite with a MobileNetV3 backbone, the successor of the FYP1 MobileNetV2. It is fine-tuned on rescue scenes and real photos. It sees well only up close, 32% at 4 to 6 m, which is why the search goes back closer to look.

### Slide 22: TravNet maps where the robot can go, 10 times more safely than a height rule
- Section label: Implementation · Output
- Table: Model | mIoU (< 2 m) | Unsafe rate
  - TravNet | 0.70 | 7%
  - Height rule | 0.33 | 68%
- Image (right): `ai_detection_model/docs/report/figures/f_trav.png`
- Bullet: Unchanged under LiDAR noise and smoke (mIoU 0.71)
- Notes: Both LiDAR clouds become an 8 by 8 metre bird's-eye grid, and a 1.2-million-parameter U-Net labels each 10 cm cell free, crouch, blocked or drop. The unsafe rate counts hazards called safer than they are.

### Slide 23: Without GNSS or a floor plan, the robot localises and plans its own search *(backup)*
- Section label: Implementation · Output
- Bullets:
  - Scan matching to its own wall map: 11 cm mean error
  - Finds the building extent and the slab opening from the ceiling scan
  - Belief map: where could a survivor still be?
  - Next best view, verify from 2 viewpoints, decides when to change floor and when to stop
- Notes: Indoors there is no GNSS. The robot corrects its odometry by matching LiDAR scans to the map it builds, and it chooses where to look next by the survivor probability it would reveal per second of travel.

### Slide 24: Over 100 unseen buildings the AI search finds 97% of survivors
- Section label: Implementation · Analysis
- Table: Policy | Success | Survivors found | Success in smoke (recall × 0.4)
  - Frontier | 69% | 83% | 25%
  - Frontier + 360° | 76% | 87% | 46%
  - **AI search** | **90%** | **97%** | **86%**
- Image (right): `ai_detection_model/outputs/search/found_vs_time_v31.png`
- Small caption: Wilson 95% intervals in the report; 0 false reports for every policy
- Notes: Success means everyone found, no false report and no unsafe step. The advantage grows when sensing degrades: in smoke the frontier baseline drops to 25%, the AI search keeps 86%.

### Slide 25: Live closed-loop missions: all survivors found, no false reports
- Section label: Implementation · Analysis
- Stat cards: "9 / 9 survivors" · "0 false reports" · "9–15 cm position error (full noise)"
- Image (right): `ai_detection_model/outputs/search/gz_mission_s137_ai_search_v17_report_card.png`
- Small text box (grey): "Disclosure: the four-building table was run with LiDAR noise only (a configuration fault, found 12/12). Buildings 137 and 136 were repeated with the full noise and the final code: 3/3 and 2/2, 0 false reports, search complete at 391 s and 308 s."
- Notes: Each live mission found the opening, flew up and down by itself, ended the search itself and wrote an INSARAG-style report. We disclose a fault we found ourselves: the motion noise was off in the first four-building runs. With the full noise and the final code, building 137 found 3 of 3 with 9 cm average error and building 136 found 2 of 2 with 15 cm.

### Slide 26: The real robot would need its first flight about one minute into a mission
- Section label: Implementation · Analysis
- Stat cards: "100 / 100 buildings need a fly-over" · "median 61 s to first flight" · "96% of fly-overs: 12–16 cm rubble"
- Image (right): `ai_detection_model/outputs/transitions/transitions_s137.png`
- Bullet: Final runs: the live LiDAR rules caught every fly-over (7 of 7 in building 137, 5 of 5 in 136) and 28 of 33 / 17 of 17 crawls; the physical check catches the rest at contact
- Notes: We applied the real v1.6 rules to every AI path. Almost every flight is for rubble just above the 12 cm crawl limit, so raising the crawl limit to about 16 cm would remove most flights. That is a concrete design change found in simulation. The live monitor reads sparse LiDAR rings and underestimates heights by about 5 cm, so in the first recording it called 7 of the 10 fly-overs early and the real robot's contact check found the other 3. A height within the 2 cm LiDAR noise of the crawl limit is now crawled instead of flown over, and in the final runs the rules called every fly-over in time.

### Slide 27: The real v1.6 robot in Gazebo: measured, and checked against every wall
- Section label: Implementation · Analysis
- Image (left, large): `ai_detection_model/docs/report/figures/v16_live.png` (the real robot in the live mission)
- Small table (envelope, measured from the 70 meshes): Drive 0.83 × 0.32 × 0.54 m · Crawl 1.00 × 0.74 × 0.46 m · Crouch 1.25 × 0.32 × 0.42 m · Air 0.83 × 1.08 × 0.32 m
- Bullets:
  - Every frame checked with 13,600 surface points against the building (1.5 cm tolerance)
  - No transformation over the floor opening; flights keep 10 cm from everything
  - Final missions (buildings 137 and 136, 6,901 + 5,006 frames): 0 collisions, 0 over the opening, 0 step-rule breaks
  - Same result replaying the earlier recorded missions; never left behind
  - Natural search: no 360° spins, no short shuffles; search complete in 391 s instead of 527 s (building 137)
- Notes: In the first version the real robot only copied the AI robot's path, so it could transform over the opening and fly through walls: the AI body is 0.40 by 0.30 m, the real robot up to 1.31 by 1.08 m. Now the real robot is its own executor. It follows the AI robot's path but checks every move first with the measured size of each mode. When there is no room it backs out, turns, re-plants its feet, flies clear of a wall or finds a clear take-off spot, and it never touches a wall. The AI robot underneath still moves kinematically; the check uses the building geometry, which the AI never sees.

### Slide 28: What simulation cannot prove yet
- Section label: Implementation · Analysis
- Bullets:
  - Thrust-to-weight: 4.2–4.6 kg needs ≈ 1.1 kgf per motor; not measured
  - Gazebo motion is kinematic; no flight dynamics there
  - Sensor values are assumptions until datasheet and bench checks
  - Networks need fine-tuning on real data (cross-simulator test: AP50 0.73)
  - LiDAR blind band 0.2–0.4 m: tilt the lower dome 10–15°
- Notes: We are explicit about the gap to reality. The first hardware task is the thrust test.

### Slide 29: FYP2 met its objectives in simulation
- Section label: Conclusion
- Table: Objective | Evidence | Status (use teal for "Validated")
  - Transformation | 0 mm scrub, servos at < 50% of rating | Validated
  - AI decision layer | AP50 0.868; unsafe rate 7% | Validated
  - Safety | rules decide; 9 / 9 fly-overs caught | Validated
  - Simulation validation | 100 / 100 trials; 100-building benchmark | Done
  - Search and rescue | 97% found, 0 false reports | Validated
  - Cost | ≈ $4,740 | Above FYP1 estimate
- Notes: Summarise in one sentence: the design works in simulation, and we know exactly what to test first on hardware.

### Slide 30: What is new in our work
- Section label: Conclusion · Novelty
- Five short bullets, each starting with a bold key phrase:
  - **One printable body**: wheels become thrusters by "kneel and flip", 0 mm scrub
  - **AI proposes, rules decide**: no transformation from the camera alone
  - **Autonomous multi-floor search**: no GNSS, no floor plan, finds the opening itself
  - **Real robot checked against the building**: every frame, measured size
  - **Honest numbers**: unseen buildings, sample sizes and 95% intervals
- Image (right, half the slide): `ai_detection_model/docs/report/figures/v16_seq.png` (the real robot in the live mission: crawl, kneel, flip, fly)
- Notes: Multi-modal robots exist, but ours combines a low-cost printable transformation with an explainable decision layer and a complete search-and-rescue mission, validated on buildings the AI never saw.

### Slide 31: Next: build, test thrust, then fly
- Section label: Conclusion · Future Work
- Numbered timeline (left to right, teal to orange):
  1. Procure and print parts
  2. Thrust test
  3. Bench bring-up (Jetson TensorRT, Airy, ESP32, MAVLink)
  4. Ground modes, then transformation without propellers
  5. Tethered hover
  6. Full mission on a mock collapsed structure
- Small line under it: Design changes found in simulation: crawl limit towards 16 cm, tilt the lower LiDAR, retrain the AI for the real robot size
- Notes: The order is chosen for safety: nothing flies before the thrust test, and the transformation is tested without propellers first.

### Slide 32: We used knowledge from our previous courses in every layer
- Section label: Use of Knowledge from Previous Courses
- Table: Course **[team: add the exact BAU course name and code]** | Where we used it
  - Control systems | PID loops, flight stabilisation, mode state machine
  - Microprocessors / embedded systems | ESP32-S3 servo executor, Pixhawk, serial links
  - Electronics and power | ESCs, 6S LiPo, power distribution, battery sag model
  - Signals, probability and statistics | LiDAR noise, scan matching, Wilson intervals
  - Programming, algorithms and AI / machine learning | Python simulators, path search, neural network training
  - Engineering drawing / CAD | SolidWorks arm design, 3-D printing constraints
- Notes: Replace the left column with the course names and codes from our study plan. Each of us can point to the layer that used their courses most.

### Slide 33: References
- Section label: References
- IEEE style, 14 pt, two columns:
  - [2] D. D. Fan et al., "Autonomous Hybrid Ground/Aerial Mobility in Unknown Environments," arXiv:2009.05631, 2020.
  - [3] J. R. Page and P. E. I. Pounds, "The Quadroller: Modeling of a UAV/UGV Hybrid Quadrotor," IROS, 2014.
  - [6] E. Sihite et al., "Multi-Modal Mobility Morphobot (M4) with Appendage Repurposing for Locomotion Plasticity Enhancement," Nature Communications, 2023.
  - [7] I. Mandralis et al., "ATMO: An Aerially Transforming Morphobot for Dynamic Ground-Aerial Transition," Communications Engineering, 2025.
  - [13] N. Koenig and A. Howard, "Design and Use Paradigms for Gazebo, an Open-Source Multi-Robot Simulator," IROS, 2004.
  - [14] A. Howard et al., "Searching for MobileNetV3," ICCV, 2019.
  - [15] W. Liu et al., "SSD: Single Shot MultiBox Detector," ECCV, 2016.
  - [16] O. Ronneberger et al., "U-Net: Convolutional Networks for Biomedical Image Segmentation," MICCAI, 2015.
  - [18] B. Yamauchi, "A Frontier-Based Approach for Autonomous Exploration," CIRA, 1997.
  - [20] INSARAG, INSARAG Guidelines 2020, Vol. III, UN OCHA, 2020.
  - [21] L. Meier et al., "PX4: A Node-Based Multithreaded Open Source Robotics Framework," ICRA, 2015.
  - [23] E. B. Wilson, "Probable Inference, the Law of Succession, and Statistical Inference," JASA, 1927.
- Small line at the bottom: Full list: 29 references in the FYP2 report, Chapter VII.
- Notes: These are the references cited on the slides; the numbering matches the report.

### Slide 34: Thank you. Questions?
- Section label: none
- Centre, large: **Thank you. Questions?**
- Under it, small: the live simulation and the full report are available for the jury
- Notes: Thank you. We are happy to answer questions and to show the live simulation.
