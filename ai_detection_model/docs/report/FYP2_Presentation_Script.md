# FYP2 Defence: Presentation Script for Claude in PowerPoint (v3, 14/12/2026)

Paste everything below the line into Claude in PowerPoint.

**What changed since v2:**
- **Design reveal:** slide 11 opens the Design section with our robot, rendered from its own 70 meshes.
- **Our robot vs M4:** slide 13 compares our design with the team's FreeCAD reconstruction of M4. It is honest about what we share with M4 and what is ours.
- **Final results:** all results are now the final runs of 14/12. Building 137 has 0 unsafe steps, and the new ridge scenario 1137 shows a same-floor fly-over. The benchmark is 90% / 96%, with 0 unsafe steps.
- **New slides and fixes:** slide 8 (tasks and milestones) was missing and is added. The novelty slide now cites M4 for the "lift the wheels before turning them" principle.

**Before pasting:**
- **Images.** Each image is listed under its slide with its path in the repository. Claude in PowerPoint cannot open
  local files, so it leaves a labelled grey placeholder. Insert each image afterwards (Insert → Pictures).
- **New figures (14/12):**
  - `figures/design_hero.png` and `figures/design_modes_render.png`: our v1.6 robot, drawn from the same 70 meshes
    the Gazebo physics check uses. Script: `tools/fig_design_render.py`.
  - `figures/m4_reference_transform.png` and `figures/m4_reference_modes.png`: renders of the team's FreeCAD
    reconstruction of M4 [6], taken from the team's CAD report. They show M4, not our robot, and every caption must say so.
- **Team items.** A placeholder marked **[team]** is something only the team has:
  - pictures: the ATMO photo, the leg-version screenshots, a tracker screenshot, and the SolidWorks arm render if you have one;
  - the BAU course names and codes (slide 43);
  - the milestone dates (slide 8).

  They are not in our reports, so they were not invented here.
- **Videos.** The two final videos are on Ali's PC only (not in git, too large). Both are about 3 min, 1080p:
  - `outputs/search/gz_mission_s137_ai_search_v18d.mp4`: building 137.
  - `outputs/search/gz_mission_s1137_ai_search_v18c.mp4`: the ridge scenario.

  Cut the clips for slide 32 from them.
- **Diagrams.** Most diagrams are drawn natively by Claude in PowerPoint (flowcharts, block diagrams, tables), so they
  stay editable. Every number in them comes from the FYP2 report and the result files.

**Length.** The deck follows the official FYP2 outline:
- Introduction: objectives, literature review.
- Planning: engineering techniques and standards, tasks and milestones, budgeting.
- Design: alternative designs, block diagrams.
- Implementation: output, analysis.
- Conclusion: novelty, future work.
- Use of knowledge from previous courses.
- References.

There are 45 slides. The 5 marked *(backup)* can be skipped, which leaves 40 slides, about 26 minutes at 40 s each. If you need to cut further, slides 28 and 37 can go to backup too.

---

Create a professional 45-slide presentation for a university final-year-project defence (Beirut Arab University,
Electrical & Computer Engineering). Follow the design rules first, then build the slides exactly as listed. Put the
text under "Notes" into the speaker notes of each slide, not on the slide. Slides marked *(backup)* get a small grey
"Backup" tag in the top right corner.

## Design rules

- **Style:** minimal and calm. One idea per slide, lots of white space, one strong figure or one strong number.
- **Background:** plain white on every slide. No gradients, textures or stock photos.
- **Colours:** titles in dark navy #1F3A5F; body text in near-black #222222. Accents: teal #2E7D7A for AI, software
  and ground; burnt orange #B3541E for hardware, mechanics and flight; grey #5F6B7A for secondary text. Use one
  accent highlight per slide at most.
- **Fonts:** Calibri (or Aptos). Titles 30–34 pt bold, body 18–22 pt, never below 16 pt (the references slide may
  use 14 pt).
- **Section label:** above every title (except the title slide and the hero slides), a 14 pt grey label naming the
  outline section, for example "Design · Block Diagrams".
- **Titles:** each title is a full-sentence key message, left aligned, with a thin teal line under it.
- **Bullets:** at most 5 per slide, each under 12 words, each starting with a **bold key phrase** followed by a short
  explanation, for example "**Kneel and flip:** wheels lift before the arms turn".
- **Layout:** generous margins. Two columns (text left, figure right) when there is an image. Images at least half
  the slide.
- **Hero slides (slides 11 and 32):**
  - one figure across the full width;
  - the title centred above it, 36 pt navy;
  - no section label;
  - at most one row of stat cards under the figure.
- **Stat cards:** the number in 40–48 pt (navy, teal or orange) with a one-line grey label under it, in a light
  rounded box (#F5F7F8, no border). Up to 4 per slide, in one row.
- **Tables:** light grey header row (#D9D9D9), thin grey borders, no zebra stripes, 16–18 pt, the key row in bold
  teal.
- **Flowcharts and block diagrams (drawn natively):**
  - rounded rectangles for steps; diamonds for decisions (Yes / No labels on the arrows); pill shapes for start / end;
  - teal outline and light teal fill (#E6F2F1) for AI / software; orange outline and light orange fill (#F8EBE4) for
    hardware / mechanics; grey for data;
  - dark grey arrows, labels inside the shapes at 16 pt or more;
  - flow left to right or top to bottom, never crossing arrows.
- **Charts (native PowerPoint):** flat colours, no 3-D, no gridlines except light grey horizontal ones, data labels
  on the bars.
- **Footer on every slide except the title:** left "Multi-Modal Morphobot · FYP2 · BAU ECE", right the slide number,
  10 pt grey.
- **Image placeholders:** light grey rectangle (#F2F2F2) with the file name in 12 pt grey, at the image's size.
- **Captions:** every image of another team's robot carries its source in the caption ("Source: [6]").
- **Do not** add clip art, emojis, icons with text in them, or animations beyond a simple appear.

## Slides

### Slide 1: Title
- Title: **AI-Driven 3D-Printable Multi-Modal Robot for Autonomous Terrestrial–Aerial Obstacle Avoidance**
- Subtitle: Final Year Project II: Design, Implementation and Results
- Names: Ahmad Hassan · Ali Yehya · Bachar Al Zein · Mohamad Fakih
- Supervisor: Prof. Ali M. Haidar, Head of Electrical & Computer Engineering Department
- Beirut Arab University · Fall 2026-2027
- Image (right half): `ai_detection_model/docs/report/figures/v16_live.png` (our robot flying in a live mission)
- Notes: Good morning. In FYP1 we designed a robot that drives on the ground and turns into a drone when the ground path is blocked. Today we show what changed in FYP2, how we implemented it, and the results: a robot that searches a collapsed building by itself.

### Slide 2: Outline
- Section label: none
- Two columns, each item one short line:
  - Left: **Introduction** (objectives, literature review) · **Planning** (techniques and standards, tasks and milestones, budgeting) · **Design** (alternative designs, block diagrams)
  - Right: **Implementation** (output, analysis) · **Conclusion** (novelty, future work) · **Use of knowledge from previous courses** · **References**
- Notes: Implementation and results take most of the time. First we show the design, because almost every layer changed since FYP1: the leg, the electronics, the sensors and the AI.

### Slide 3: After an earthquake, ground robots get stuck and drones run out of battery
- Section label: Introduction
- Left, three bullets:
  - **Ground robots:** stopped by rubble, gaps and fallen slabs
  - **Drones:** cross anything, but fly minutes, not hours
  - **Rescuers:** need survivor locations fast, without entering
- Right: two stat cards: "Drive: low energy" (teal) · "Fly: crosses anything" (orange)
- Image (right, under the cards): `ai_detection_model/docs/report/figures/v16_dashboard_crawl.png` (cropped to the 3-D view of the collapsed building)
- Notes: The application in FYP2 is search and rescue in a collapsed building. Inside there is no GPS and no floor plan, and every minute counts. A robot that drives by default and flies only when it must gets the best of both.

### Slide 4: Our answer: one printable robot that drives, crawls, crouches and flies, and searches by itself
- Section label: Introduction
- Three columns, each a rounded box with a coloured header and 3 short lines:
  - **Mechanical (orange): "Kneel and flip"** · wheels become thrusters · 0 mm wheel scrub · 5 modes
  - **AI (teal): "Networks see, rules decide"** · PersonNet finds people · TravNet maps where to go · rules choose the mode
  - **Autonomy (navy): "No GPS, no plan"** · own map and position · finds the floor opening · INSARAG report
- Bottom strip, one line in teal: On 100 buildings the AI never saw: 96% of survivors found, 0 false reports, 0 unsafe steps
- Notes: These are the three parts of the project, and the rest of the talk follows them. The mechanics let one body drive and fly, the AI sees survivors and safe ground, and the autonomy turns this into a complete rescue mission.

### Slide 5: Seven objectives from FYP1, one added in FYP2
- Section label: Introduction · Objectives
- Table: # | Objective | FYP2 result
  - 1 | Modular 3D-printable chassis | arm-wheel 1.2 CAD from one parametric source
  - 2 | Wheel-to-thruster transformation | new "kneel and flip" leg, 0 mm scrub
  - 3 | AI mode decision layer | survivor detector + traversability map + AI search
  - 4 | Sensor-based safety | two 3-D LiDARs; geometric rules decide
  - 5 | Structured control architecture | mission state machine, three computers
  - 6 | Simulation-based validation | three simulation levels, 100-building benchmark
  - 7 | Cost-effective, scalable design | revised budget ≈ $4,740
  - **8** | **Autonomous search and rescue (new)** | **find, confirm and report survivors**
- Highlight row 8 in teal.
- Notes: Objectives 1 to 7 come from FYP1; each was kept and extended. Objective 8 is new: enter a collapsed multi-storey building without a plan, decide alone when to drive, crawl, crouch or fly, and give the rescue team a report in the international INSARAG format.

### Slide 6: Existing multi-modal robots work, but are complex and costly to reproduce
- Section label: Introduction · Literature Review
- Two image placeholders above the table:
  - left: `ai_detection_model/docs/report/figures/m4_reference_modes.png`, caption "M4 [6]: team FreeCAD reconstruction from the published figures"
  - right: **[team]** photo of ATMO, caption "Source: [7]"
- Table: System | Contribution | Limitation for us
  - M4 Morphobot [6] | wheels repurposed as thrusters, 8 modes | carbon-fibre research platform, complex
  - ATMO [7] | dynamic ground–air transition | advanced morphing and control
  - Quadroller [3] | rolling–flying quadrotor | limited transformation
  - Hybrid mobility [2] | drive first, fly when needed | heavy autonomy stack
- Bottom box (light grey): **Gap:** a printable, reproducible robot with an explainable decision to fly and a complete rescue mission
- Small line: Added in FYP2: Gazebo [13], MobileNetV3 / SSD [14, 15], U-Net [16], frontier exploration [18], INSARAG [20], PX4 [21]
- Notes: M4 and ATMO prove that one body can drive and fly. To learn from M4 in detail, our team rebuilt it in FreeCAD from the published paper: its kinematics, its eight modes and its transformation. That study shaped our design review, and we compare the two designs in the Design section. Both robots are research platforms; our gap is a printable, modular robot whose decision to fly is simple, safe and explainable, plus the full search mission around it.

### Slide 7: We followed proven engineering techniques and ten international standards
- Section label: Planning · Engineering Techniques and Standards
- Left column, "Techniques":
  - **Simulation first:** three levels, each feeding the next
  - **One-source CAD:** one script generates macro, STEP and preview
  - **Split by building:** test buildings never seen in training
  - **AI proposes, rules decide:** a safety supervisor over the networks
  - **Honest statistics:** seeded trials, Wilson 95% intervals
- Right column, table "Area | Standard":
  - Additive manufacturing | ISO/ASTM 52900, 52910
  - Machine and UAV safety | ISO 12100, ISO 21384-3
  - AI and software | ISO/IEC 23053, IEEE 730
  - Battery and wiring | IEC 62133-2, IPC-A-610
  - Added in FYP2 | IEC 60825-1 (laser), INSARAG 2020
- Notes: The two standards added in FYP2 follow from the new design: 3-D LiDARs emit laser light, so only Class 1 eye-safe units may be used near people, and the mission report follows the INSARAG guidelines used by international rescue teams.

### Slide 8: Four work areas, tracked live by the whole team
- Section label: Planning · Tasks and Milestones
- Top: native horizontal timeline, six milestones, teal to orange, each with a date line **[team: dates]**:
  1. FYP1 defended
  2. Leg redesign v1.2 → v1.6
  3. Arm-wheel CAD
  4. Simulation levels 1–3
  5. AI models and search
  6. Final missions, report and defence
- Bottom: four small boxes, one per work area of the tracker: **AI model** · **Simulation** · **Electric components** · **Design**
- Image placeholder (right): **[team]** screenshot of the team tracker (bacharalzein.github.io/4-loop/tracker)
- Notes: We split the work into four areas with one owner per task, and kept a shared online tracker with a countdown to the deadline. Every teammate updated it from their own work, so we always knew what was done and what was blocking.

### Slide 9: The revised design costs ≈ $4,740, so every decision was validated in simulation first
- Section label: Planning · Budgeting
- Left table: Item | FYP1 | FYP2
  - Flight controller | SpeedyBee H7, $90 | Pixhawk 6X, $400
  - LiDAR | 2 × 2-D T-mini Plus, $120 | 2 × 3-D Airy, $2,198
  - Real-time controller | Pico, $20 | ESP32-S3, $20
  - Mission computer + camera | missing | Pi 5 + camera, $155
  - Wheel motors | 2 × N20, $50 | 4 × N20, $100
  - **Total** | **$2,145** | **≈ $4,738**
- Right: native stacked bar chart, two bars "FYP1" and "FYP2", USD by category:
  FYP1: compute and controllers 560 · sensors 155 · actuation 530 · propulsion 460 · structure and power 440 (total 2,145);
  FYP2: compute and controllers 1,000 · sensors 2,258 · actuation 580 · propulsion 460 · structure and power 440 (total 4,738).
  "Sensors" in orange, the rest in greys.
- Stat cards under the chart: "46% of the cost: two 3-D LiDARs" (orange) · "4.2–4.6 kg robot mass" (grey)
- Notes: The design costs more than twice the FYP1 estimate, mostly because two 3-D LiDARs replace the 2-D units. With a 15–20% contingency it reaches about $5,450–5,690 before shipping. With the situation in Lebanon a physical build was not possible within the project, so we validated every design decision in simulation before spending money.

### Slide 10: Every layer of the design was upgraded in FYP2
- Section label: Design
- Table: Layer | FYP1 | FYP2
  - Leg | 2 servos on one axis | 1 servo per joint, "kneel and flip"
  - Flight controller | SpeedyBee H7 | Pixhawk 6X (PX4)
  - Real-time control | Raspberry Pi Pico | ESP32-S3
  - LiDAR | 2 × 2-D T-mini Plus | 2 × RoboSense Airy 3-D
  - AI | 1 terrain classifier (85% rule) | survivor detector + traversability net + AI search
  - Navigation | GNSS + PID | indoor scan matching, no GNSS, no floor plan
- Notes: This is Table I.1 of the report; every change is marked "FYP2 update" in its chapter. Next, the robot itself.

### Slide 11: Meet Morphobot v1.6: one body that drives, crawls, crouches and flies *(hero)*
- No section label (hero slide).
- Image (full width): `ai_detection_model/docs/report/figures/design_hero.png` (drive on the left, flight on the right)
- One row of stat cards under it:
  - "Ø400 mm" wheel = propeller guard (orange)
  - "8 servos" one per joint, all legs together (orange)
  - "5 modes" drive · crawl · crouch · kneel · fly (navy)
  - "4.2–4.6 kg" printed PETG / CF-PLA (grey)
- Notes: This is our robot. On the left it is a four-wheel rover; on the right the same four wheels are the guards of four 14-inch propellers. Nothing is added for flight: every wheel is also a thruster. These pictures are drawn from the same 70 parts that our Gazebo simulation checks against every wall, so what you see is exactly what we tested.

### Slide 12: Six leg designs were simulated before any CAD; one servo per joint won
- Section label: Design · Alternative Designs
- Left table: Version | Idea | Outcome
  - FYP1 | 2 servos on one axis, arm turns 90° | replaced: wheels scrub the ground
  - v1.2 | legs transform one at a time | rejected: unstable
  - v1.3 | helicopter skids, wider base | rejected: base too long
  - v1.4 / v1.5 | omni-rollers with thrust assist | rejected in design review
  - – | N20 by belt or from underneath | rejected in design review
  - **v1.6** | **one servo per joint, kneel and flip** | **chosen**
- Highlight the v1.6 row in teal.
- Image placeholder (right, half the slide): **[team]** screenshots of leg versions v1.2, v1.3, v1.5 and v1.6 from the browser 3-D simulator, 2 × 2 grid, v1.6 framed in teal
- Notes: Each idea was built and animated in our browser simulator before any CAD. We keep the rejected versions in the report so they are not proposed again. The FYP1 leg turned the arm on the ground, which drags the wheels; v1.6 removes that completely.

### Slide 13: Same core idea as M4, built our way: printable parts and an autonomous search brain
- Section label: Design · Alternative Designs
- Two images side by side at the top, same height:
  - left: `ai_detection_model/docs/report/figures/m4_reference_transform.png`, caption "M4 [6]: team FreeCAD reconstruction"
  - right: `ai_detection_model/docs/report/figures/design_modes_render.png`, caption "Ours: v1.6 with arm-wheel 1.2"
- Table under them: | M4 [6] | Ours
  - Wheel = prop guard | Ø250 mm shroud, rim gear, 25D gear-motor | Ø400 mm ring, 150-tooth rim gear, N20, 10 : 1
  - Joints per leg | frontal at the chassis, then sagittal | hip pitch at the chassis, then roll
  - Transformation | swing ±60°, onto skids, then turn | kneel 90°, onto 4 feet, then flip
  - Size and mass | 0.70 × 0.35 × 0.35 m, ≈ 6 kg | 0.83 × 0.32 × 0.54 m, 4.2–4.6 kg
  - Build | carbon-fibre plate, Onyx prints | PETG / CF-PLA prints, ≈ $4,740
  - **Autonomy** | **energy-based ground / air path planning** | **multi-floor survivor search, no GPS or plan**
- Highlight the last row in bold teal.
- Notes: We studied M4 closely: our team rebuilt it in FreeCAD from the paper. Both robots share one idea: the wheel rim is also the propeller guard and is driven through a rim gear, and the wheels are lifted off the ground before they turn into rotors. We say this openly. Our implementation differs: the joint order is reversed, with the hip pitch at the chassis and the roll outboard; the robot kneels a full 90° onto four short feet; the wheels are larger, for 14-inch propellers; and every structural part is printed. The biggest difference is the last row: M4 plans an energy-efficient path to a known goal, while our robot searches an unknown building for survivors by itself.

### Slide 14: The arm-wheel: one printed part carries the wheel, the motor and the propeller
- Section label: Design · Mechanical
- Left: native exploded-stack diagram, top to bottom, orange boxes joined by thin lines, each with a one-line label:
  - **14″ 3-blade propeller** (Ø356 mm)
  - **MAD 5010 370KV motor** on the fixed axle stem
  - **Ø400 mm ring wheel** = tyre + propeller guard
  - **150-tooth internal rim gear** ← **N20 + 15-tooth pinion** (10 : 1)
  - **6808 bearing** (40 × 52 × 7 mm) on a hollow stem
  - **Main arm** 235 mm, printed PETG
- Right, stat cards (2 × 2):
  - "235 mm" arm length (final)
  - "10 : 1" rim-gear drive, N20 → wheel
  - "≈ 209 g" printed arm (solid PETG)
  - "Ø400 mm" wheel and prop guard
- Image placeholder (bottom right): **[team]** SolidWorks render of arm-wheel 1.2 (if none, use a crop of the left wheel of `figures/design_hero.png`)
- Notes: The wheel works like a fidget spinner: only the ring spins, on a bearing around a fixed hollow stem. The motor and propeller sit on top of the stem, coaxial with the wheel, so the ring doubles as the propeller guard. The rim itself is the gear: an N20 motor on the arm drives it directly through a 15-tooth pinion. At 200 mm the wheel hit the horn plate, so 235 mm is final. One script generates the SolidWorks macro, the STEP file and the preview, so the numbers cannot drift apart.

### Slide 15: "Kneel and flip": the wheels become thrusters without touching the ground
- Section label: Design · Mechanical
- Top: native horizontal flowchart, 5 orange rounded boxes with arrows:
  **Drive** (wheels down) → **Kneel** (legs swing out, body onto 4 feet) → **Lift** (wheels 2 cm off the ground) → **Flip** (roll servos turn arms 90°) → **Fly** (props level, take off)
- Under each box, a small grey line: "skid steer" · "wheels roll outward" · "nothing touches" · "0 mm scrub" · "quad X"
- Image (middle, full width): `ai_detection_model/docs/report/figures/v16_fly.png` (kneel, flip, airborne, over the beam, in Gazebo)
- Stat cards (bottom row): "0 mm wheel scrub" · "18–21 kg·cm peak servo load (rating 45)" · "4.9 s drive → air"
- Notes: Each leg has two servos, one per joint. The hip servo swings the leg; the roll servo turns the arm between wheel and thruster. In FYP1 the arm turned while the wheel was on the ground, so the wheel was dragged. Now the robot first kneels onto four short feet, the wheels roll outward and lift 2 cm, and only then do the arms flip, with nothing touching. M4 uses the same principle of lifting before turning; our version does it with one servo per joint and printed parts. Landing is the same in reverse. The servos never exceed half their rating.

### Slide 16: Five modes, each with a measured size, so every move can be checked
- Section label: Design · Mechanical
- Top: image (full width): `ai_detection_model/docs/report/figures/design_modes_render.png`
- Bottom: table: Mode | When | Size L × W × top (m)
  - Drive | flat ground, steps ≤ 5 cm | 0.83 × 0.32 × 0.54
  - Crawl (inchworm) | rubble ≤ 12 cm | 1.00 × 0.74 × 0.46
  - Crouch | low overhang | 1.25 × 0.32 × 0.42
  - Kneel | transformation | 1.31 × 0.32 × 0.42
  - Fly (quad X) | higher obstacles, floor openings | 0.83 × 1.08 × 0.32
- Caption: Measured from the 70 meshes of the v1.6 model (full envelopes: `figures/v16_envelope.png`)
- Notes: The sizes are measured from the exported model, not estimated. They drive the safety checks in the simulation: every frame, the robot's surface is tested against the building in the shape it has at that moment. Crouching lowers the top to 42 cm so the robot can pass under a fallen slab; crawling locks the wheels and walks the legs over rubble up to 12 cm.

### Slide 17: For sensing and AI we chose the options that measure, not guess
- Section label: Design · Alternative Designs
- Table: Decision | Alternative | Chosen | Why
  - LiDAR | 2-D T-mini Plus | 2 × 3-D Airy | sees overhangs, holes, rubble height
  - Terrain AI | passable / impassable classifier | TravNet map | where, how high, which mode
  - Survivors | none in FYP1 | PersonNet v4 | finds people, AP50 0.868
  - Search | frontier exploration | AI search | 96% vs 83% found
  - Who triggers a flight | camera network (85%) | geometric rules | camera cannot trigger alone
- Image (right, narrow): `ai_detection_model/docs/report/figures/fyp1_transition_flow.png`, caption "FYP1: the camera's 85% rule triggered the flight"
- Notes: Every alternative on the left was implemented and measured against our choice, so these are tested decisions. For example, on the same 100 unseen buildings frontier exploration found 83% of survivors and our AI search 96%.

### Slide 18: The electronics split thinking, deciding and acting across three computers
- Section label: Design · Block Diagrams
- Image (left, large): `ai_detection_model/docs/report/figures/fig_hw_arch.png`
- Right, bullets:
  - **Jetson Nano:** the two neural networks
  - **Raspberry Pi 5:** maps, position, search, mode rules
  - **Pixhawk 6X (PX4):** take-off, flight, landing
  - **ESP32-S3:** 8 servos and 4 wheel motors
  - **2 × Airy + camera:** full 3-D view up and down
- Notes: The networks only propose; the rules on the Pi decide; the Pixhawk and the ESP32 execute and keep their own failsafes. So a network error can never directly fly the robot. Power comes from one 6S 22.2 V LiPo through four 60 A ESCs. The link types are planned and will be confirmed on the bench.

### Slide 19: Two 3-D LiDAR domes see the whole room, up and down *(backup)*
- Section label: Design · Block Diagrams
- Left image: `ai_detection_model/docs/report/figures/sensor_coverage.png`
- Right bullets:
  - **Upper dome:** ceiling, walls, the opening to the next floor
  - **Lower dome:** floor, rubble, holes, drops
  - **Camera:** 96° field of view, sees the floor from 0.61 m
  - **Finding:** blind band 0.19–0.41 m close to the robot
  - **Fix proposed:** tilt the lower dome 10–15°
- Notes: In simulation each Airy covers 360 by 90 degrees with 32 rings, 0.1 to 30 m, at 10 Hz. One looks up and one looks down. The simulation showed a design finding: close to the robot, between 0.19 and 0.41 m height, neither dome sees anything, so we propose tilting the lower one.

### Slide 20: The AI pipeline: two networks see, the Pi 5 decides, the controllers act
- Section label: Design · Block Diagrams
- Image (full width, large): `ai_detection_model/docs/report/figures/fig_ai_software.png`
- No bullets: the diagram is the content.
- Notes: Read it left to right. Both LiDAR clouds go to TravNet, which maps where the robot can go, and to scan matching on the Pi, which keeps the position without GPS. The camera goes to PersonNet. The survivor belief map and the slab-opening finder feed the AI search, which decides where to look next. The mode rules, not the networks, decide how to move: drive, crawl, crouch or fly. The mission states run along the bottom.

### Slide 21: PersonNet v4 finds survivors: a light detector built for a Jetson
- Section label: Design · AI Models
- Top: native left-to-right architecture diagram, teal boxes:
  **Camera frame** 640 × 360 → **Resize 320** → **MobileNetV3 backbone** (feature extractor) → **SSDLite heads** (boxes + scores) → **Gate 0.5** → **+ LiDAR range** (3-D position)
- Bottom left, bullets:
  - **Trained on:** Gazebo rescue scenes + real Penn-Fudan photos
  - **Augmented for rescue:** dim light, haze, blur, partial burial
  - **Successor of FYP1's MobileNetV2:** same family, now a detector
- Bottom right, stat cards: "AP50 0.868" (teal) · "97% precision" · "46 ms per frame (CPU)"
- Notes: SSDLite with a MobileNetV3 backbone is a detector designed for small devices, the direct successor of the MobileNetV2 we used in FYP1. It outputs a box and a score for each person. We fine-tuned it on rescue scenes from Gazebo and on real photos, with augmentations for darkness, dust and partly buried people. Each box is combined with the LiDAR range to give the person's position on the map.

### Slide 22: TravNet turns two LiDAR clouds into a map of where the robot can go
- Section label: Design · AI Models
- Top: native left-to-right diagram:
  **2 LiDAR clouds** (grey) → **Bird's-eye grid** 8 × 8 m, 10 cm cells, 12 channels (grey) → **U-Net encoder** 32 → 64 → 128 (teal) → **Decoder + skip connections** (teal) → **Map, 4 classes per cell** (teal)
- Under the last box, four small coloured squares with labels: free · crouch · blocked · drop
- Bottom left, bullets:
  - **12 input channels:** point counts in 8 height bands, highest point, overhang clearance, range, free-space beams
  - **1.2 M parameters:** a few milliseconds on a Jetson
  - **Labels from geometry:** cells no beam reached are not graded
- Bottom right image: `ai_detection_model/docs/report/figures/f_trav.png`
- Notes: Instead of the FYP1 answer "passable or not" for the whole image, TravNet answers for every 10 cm cell around the robot: free, crouch, blocked or drop. The input is a bird's-eye grid built from both domes; the channels count points in height bands that match the robot's modes: rubble, crouch zone, ceiling. A small U-Net labels every cell. Cells that no beam could see are never graded, so the network is not trained to guess.

### Slide 23: Without GPS or a floor plan, the robot builds its own map and finds the way up
- Section label: Design · AI Logic
- Left: native vertical flowchart (teal):
  **New LiDAR scan** → **Match walls to own map** (try poses ± 0.4 m, ± 6°) → diamond **Good fit, not at window edge?** → Yes: **Correct position** / No: **Keep odometry** → **Add scan to map**
- Right: native vertical flowchart (navy):
  **Upper dome sees ceiling** → **Cell under a ceiling = inside the building** → **Beams pass the ceiling height = opening** → diamond **Robot-sized and enclosed?** → Yes: **Opening found** (within 0.1 m on real scans)
- Notes: Indoors there is no GPS. Left: the robot corrects its odometry by matching each scan to the wall map it has built; a match at the edge of the search window is rejected, because that is almost always the wrong wall. Right: the upper dome looks at the ceiling. Where there is ceiling, the robot is inside the building; where the beams go past the ceiling height, there is a hole to the next floor. So the robot finds the search area and the way up by itself.

### Slide 24: The AI search decides where to look next, when to change floor and when to stop
- Section label: Design · AI Logic
- Native flowchart, top to bottom, teal:
  - pill **Sense** (LiDAR + camera)
  - box **Update survivor belief map** (where could someone still be?)
  - diamond **Unconfirmed detection?** → Yes: box **VERIFY the nearest one from a new angle** (1.5–3.5 m away) → back to Sense
  - No → box **Score candidate viewpoints:** survivors expected + unknown area ÷ (travel + stop + turn time)
  - diamond **Other floor worth more per second?** → Yes: box **FLY through the opening** → back to Sense
  - No → diamond **More than 10% of the belief left?** → Yes: box **GO to best viewpoint** → back to Sense / No: pill **SEARCH COMPLETE → INSARAG report**
- Side box (grey, right): **Confirm a survivor:** 3 sightings · 2 viewpoints ≥ 0.5 m apart · mean score ≥ 0.8 · inside the building
- Side box (grey, right, under it): **Floor-change rules:** a flight is scored by distance like any view · a third flight must be 3× better · never to a floor already searched · upstairs, the opening is never planned over
- Notes: This is the brain of the mission. The belief map starts at "everyone could be anywhere"; every camera frame lowers the belief where the robot has looked, by how well the detector sees at that distance. Each decision first checks the nearest doubtful detection from a second angle, then picks the viewpoint that reveals the most per second, including the time to stop and turn. It flies to the other floor when that floor promises more, but not back and forth: a third flight must be three times better, and a floor that is already searched is never revisited. It stops by itself when less than 10% of the belief is left. A single false alarm can never trigger a report.

### Slide 25: Networks propose, rules decide: the mode is chosen by measured geometry
- Section label: Design · AI Logic
- Left: native decision flowchart (diamonds teal, mode boxes orange), scanning the path 2 m ahead:
  - diamond **Obstacle ≤ 5 cm?** → Yes: **DRIVE**
  - No → diamond **≤ 12 cm (+ 2 cm LiDAR noise)?** → Yes: **CRAWL**
  - No → diamond **Low overhang, gap ≥ 0.473 m?** → Yes: **CROUCH**
  - No → diamond **≥ 0.8 m clear above?** → Yes: **HALT at 0.85 m → KNEEL, FLIP, FLY OVER**
  - No → **BLOCKED: re-plan**
- Right, bullets:
  - **Camera can't trigger a flight** on its own
  - **Noise band:** 12–14 cm is crawled, not flown
  - **Stay in a mode:** keep crawling 1.5 m after a contact
  - **No flip-flop:** never back to a mode left within 0.5 m
  - **Physical check:** contact ahead → stop, pick the mode that fits
- Notes: This is the safety layer. The thresholds come from the real robot's sizes and the team's realism simulator. The FYP1 rule flew whenever the camera was 85% sure; now a flight needs measured height and measured clearance. Two stability rules came from watching our own videos: once the robot starts crawling over rubble it keeps crawling for 1.5 m, and it never switches back to a mode it left in the last half metre. Turns on the spot are checked too, so a doorway does not cause a change of mode. The result is calm, predictable motion.

### Slide 26: One mission, seven states, all decided on board *(backup)*
- Section label: Design · AI Logic
- Native horizontal state strip (rounded boxes, arrows), teal except the flight state in orange:
  **ENTER** → **LOOK** → **GO** → **VERIFY** → **CONFIRM** → **FLY OVER / FLOOR FLIGHT** → **DONE (report)**
- Under each state, a grey line: "operator places it at the door" · "LiDAR + camera scan" · "best viewpoint" · "second angle" · "3 sightings, 2 views" · "rules + Pixhawk" · "INSARAG report"
- Bottom: two stat cards: "0 human inputs after the door" (teal) · "1 report per survivor: floor, distance, time" (navy)
- Notes: Only the start is manual: an operator puts the robot just inside the door. From there every state change is decided on board. The final report gives each survivor's floor, distance from the entry with its uncertainty, and the time found.

### Slide 27: We implemented the robot in three simulation levels
- Section label: Implementation
- Image (top, full width): `ai_detection_model/docs/report/figures/fig_toolchain.png`
- Three columns under it, one per level:
  - **Level 1, mechanism:** browser 3-D sim v1.x–v2.0 · transformation, loads, scrub
  - **Level 2, mission + realism:** v3.1 · noise, battery, wind, radio loss, 100 trials
  - **Level 3, Gazebo:** rendered sensors · trained networks · real robot physics
- Notes: Each level answers a different question: does the mechanism work; does the whole mission work with noise and failures; and does the AI work on sensor data it has never seen, with the real robot's size checked against every wall.

### Slide 28: Level 2: the full rescue mission succeeded in 100 of 100 randomised trials
- Section label: Implementation · Output
- Left stat cards (vertical): "100 / 100 missions" · "≥ 96.3% (Wilson 95% lower bound)" · "179 s and 12.7 Wh per mission"
- Bullet line: noise, GNSS loss indoors, battery sag, wind, radio loss, a false alarm in every run
- Image (right): `ai_detection_model/outputs/sim_v3_ai/live_ground_shots/page_002.png`
- Notes: This is the v3.1 simulator: a five-storey block after an earthquake and a fire. The realism layer adds sensor noise, battery sag, wind gusts and radio loss, and plants one false alarm in every run, which was rejected every time. Its noise values are reused in Gazebo. The building is fixed, so for variety we go to Gazebo.

### Slide 29: Level 3: every Gazebo building is new, and the sensors are rendered *(backup)*
- Section label: Implementation · Output
- Bullets:
  - **Random building per seed:** layout, opening, rubble, lights
  - **Random survivors:** 2–4, any posture, 40% partly buried
  - **12,000 samples** from 40 buildings, auto-labelled
  - **Split by building:** 32 train · 4 validation · 4 test
  - **100 more unseen buildings** for the search benchmark
- Image (right): `ai_detection_model/outputs/search/gz_mission_s136_ai_search_v17_dashboard.png`
- Notes: Gazebo Harmonic renders the same data the robot would get: camera images and two 3-D LiDAR clouds with noise. Nobody places the survivors by hand, and the networks are always tested on buildings they never saw.

### Slide 30: We retrained the FYP1 classifier, then replaced it with two dedicated networks *(backup)*
- Section label: Implementation · Output
- Stat cards: "44% → 87% indoor accuracy" · "25% → 2.5% false transformations"
- Image (right): `ai_detection_model/outputs/reliability/terrain_versions.png`
- Bullet: **Limit of a classifier:** says "passable or not", not where, how high, or whether a person is there
- Notes: Tested indoors, the FYP1 model reached only 44% and would transform for nothing one frame in four. Retraining fixed that, but rescue needs a map and a person detector, so we moved to PersonNet and TravNet.

### Slide 31: Both networks beat their baselines by a wide margin on unseen buildings
- Section label: Implementation · Output
- Two halves, each with a mini table:
  - Left, **PersonNet v4** (1,200 test frames): Model | AP50 → v4 **0.868** · COCO pre-trained 0.264 · our v3 0.202
    - Under it: recall 98% under 2 m · 81% at 2–4 m · 60% when partly buried · false-alarm frames 0.4%
  - Right, **TravNet** (1,200 test scans): Model | mIoU < 2 m | Unsafe rate → TravNet **0.70 | 7%** · height rule 0.33 | 68%
    - Under it: with LiDAR noise and smoke: mIoU 0.71, unchanged
- Images (small, under each half): `ai_detection_model/outputs/person_v4/plots/test_results.png` · `ai_detection_model/docs/report/figures/f_trav.png`
- Notes: PersonNet is 3 times better than the general-purpose COCO detector on rescue scenes and almost never raises a false alarm. It sees well up close and weakly beyond 4 m, which is why the search goes closer to verify. TravNet is ten times safer than a hand-written height rule: the unsafe rate counts hazards called safer than they are. Neither changes when we add the realistic noise and smoke.

### Slide 32: Demo: the robot searches an unseen building by itself *(hero)*
- No section label (hero slide).
- One full-width video placeholder with three chapters, or three clips side by side, from the two final videos (local files, Ali's PC):
  - Clip 1, about 45 s, `gz_mission_s137_ai_search_v18d.mp4`: entering, first survivor confirmed at 7 s, short crawls over rubble
  - Clip 2, about 45 s, same video: the AI decides "more survivors expected upstairs per second", kneel and flip, flies up through the opening, lands, survivor 3 on floor 1 at 141 s
  - Clip 3, about 30 s, `gz_mission_s1137_ai_search_v18c.mp4`: the LiDAR sees a 15 cm ridge, too high to crawl, and the robot flies over it on the same floor at 39 s
- Caption line: Gazebo Harmonic · no floor plan · trained networks · full sensor and motion noise · every frame checked for collisions
- Notes: This is a live mission. In the follow view you see our v1.6 robot, checked against every wall; next to it the robot's camera with the survivor detector, and on the right the map it builds. Every decision you see is made by the AI and the rules. In the first video all three survivors are found in under two and a half minutes. The last clip is a second scenario we built on purpose: the same building with a 15 cm rubble ridge across the ground floor, to show a fly-over on the same floor.

### Slide 33: Final live missions: every survivor found, no false report, no unsafe step, no collision
- Section label: Implementation · Analysis
- Top row, stat cards: "6 / 6 survivors" (teal) · "0 false reports" · "0 unsafe steps" · "0 collisions of the real robot" (orange)
- Table: Building | Found | Survivors at | Search complete | Position error mean / max | Real robot
  - 137 | 3/3 | 7 · 110 · 141 s | 283 s | 9 / 17 cm | 4 crawls, 1 floor flight
  - 1137 (137 + 15 cm ridge) | 3/3 | 9 · 48 · 120 s | 234 s | 11 / 27 cm | ridge fly-over, 4 crawls, 1 floor flight
- Image (right): `ai_detection_model/outputs/search/gz_mission_s137_ai_search_v18d_report_card.png`
- Small grey line: 1137 is a test scenario we added (building 137 + a ridge), not one of the 100 benchmark buildings · natural-motion run, building 136: 2 / 2 found
- Notes: These are the final runs with the full sensor and motion noise and the final code. In each mission the robot found the opening, flew up on its own decision, searched both floors, ended the search by itself and wrote the report. Its position, without GPS, stayed within 9 to 11 centimetres on average. We say clearly that the ridge building is our own test scenario, added to show a same-floor fly-over.

### Slide 34: Over 100 unseen buildings, the AI search finds 96% of survivors with 0 unsafe steps
- Section label: Implementation · Analysis
- Left table: Policy | Success | Survivors found | Success in smoke (recall × 0.4)
  - Frontier exploration | 69% | 83% | 25%
  - Frontier + 360° scans | 76% | 87% | 46%
  - AI search (first version) | 90% | 97% | 86%
  - **AI search, final (videos)** | **90% [83–94]** | **96%** | **84% [76–90]**
- Right image: `ai_detection_model/outputs/search/found_vs_time_v31.png`
- Caption: success = everyone found, no false report, no unsafe step · Wilson 95% intervals · 0 false reports for every policy · final version: 0 unsafe steps in all 200 runs
- Notes: The classic frontier baseline finds 83% of survivors; the AI search 96%, on the same buildings. The gap is largest in smoke: frontier success collapses to 25%, the AI search keeps 84%, because it goes back to look again from closer. The final version, used in the videos, trades one percent of survivors for a smoother, safer search: no unsafe step in any of the 200 runs, where the first version had 5 to 7.

### Slide 35: Building 137 got calmer in three steps: faster, fewer mode changes, no unsafe step
- Section label: Implementation · Analysis
- Table: Building 137 | First physics run | Natural motion | **Final**
  - Search complete | 527 s | 391 s | **283 s**
  - Stance changes (crawl, crouch, hop) | 38 | 32 | **4**
  - Back-offs | 5 | 6 | **1**
  - Floor flights | 2 | 2 | **1**
  - Unsafe steps | 1 | 1 | **0**
  - Position error, mean | 23 cm | 9 cm | **9 cm**
- Highlight the Final column in bold teal.
- Right, stat cards: "3.1 → 2.0 floor changes per mission (100 buildings)" (navy) · "5–7 → 0 unsafe steps (100 buildings)" (teal)
- Small grey line: Price: survivors found 97% → 96%; smoke success 86% → 84%
- Notes: Our first videos worked but looked awkward: tiny shuffles, repeated checks, flying up and down, and the robot switching mode back and forth on rubble. We fixed the causes one by one: charge the search for the real time of stopping and turning, check the nearest doubt first, stop flying back and forth between floors, and keep a mode once chosen. The same building is now searched in 283 seconds instead of 527, with 4 mode changes instead of 38. We report the price honestly: one percent fewer survivors found over the 100 buildings.

### Slide 36: Our real v1.6 robot follows the AI and is checked against every wall, every frame
- Section label: Implementation · Analysis
- Left image (large): `ai_detection_model/docs/report/figures/v16_seq.png` (crawl, kneel, flip, fly in a live mission)
- Right, native mini flowchart (orange): **AI path** → **Simulate the next move** (13,600 surface points vs. building) → diamond **Fits?** → Yes: **Execute** / No: **back off, turn, change mode or hop** → back
- Stat cards (bottom): "5,667 frames checked (final runs)" · "0 collisions" · "0 frames over the opening" · "0 step-rule breaks"
- Notes: The AI plans with its own robot model; our v1.6 robot, with its measured shape in each mode, follows that path as a separate executor. Before every move it simulates the move frame by frame against the building: 13,600 points on its surface. If the move does not fit, it backs off, turns, changes mode, or hops over with 10 cm clearance. Across both final missions, 5,667 frames, it never touched a wall, never transformed over the opening and never broke the step rule.

### Slide 37: The LiDAR rules call fly-overs before contact, with no false alarm
- Section label: Implementation · Analysis
- Stat cards: "1 / 1 ridge fly-over called in time (1137)" (orange) · "12 / 12 in the natural-motion runs (137, 136)" (navy) · "0 false fly-overs" (teal)
- Image (right): `ai_detection_model/outputs/transitions/transitions_s137.png`
- Bullets:
  - **Before the noise band:** 7 of 10 fly-overs called in time
  - **After:** every fly-over called before contact
  - **Every building needs flight:** 100 / 100, first after ≈ 61 s
  - **Design finding:** 96% of fly-overs are 12–16 cm rubble
- Notes: We compare the live decisions from the LiDAR with the true geometry along the path. In the first recording the rules called 7 of 10 fly-overs early and the physical check caught the rest at contact. With the noise band every fly-over was called in time, including the 15 cm ridge in the final run. The analysis also gives a concrete design change: almost every flight is for rubble just above the 12 cm crawl limit, so raising the crawl limit to about 16 cm would remove most flights and save battery.

### Slide 38: Replaying recorded missions confirms the robot is never left behind *(backup)*
- Section label: Implementation · Analysis
- Table: Run | Frames | Collisions | Over opening | Rule breaks | Unresolved
  - Live 137 (final) | 2,918 | 0 | 0 | 0 | 0
  - Live 1137 (final) | 2,749 | 0 | 0 | 0 | 0
  - Live 137 (natural motion) | 6,901 | 0 | 0 | 0 | 0
  - Live 136 (natural motion) | 5,006 | 0 | 0 | 0 | 0
  - Replay 1 (earlier mission) | 10,101 | 0 | 0 | 0 | 0
  - Replay 2 (earlier mission) | 8,070 | 0 | 0 | 0 | 0
- Notes: A recorded mission can be replayed through the real-robot executor in minutes instead of a 20-minute Gazebo run. We used this to test every change before recording; every run gives the same zeros.

### Slide 39: What simulation cannot prove yet
- Section label: Implementation · Analysis
- Bullets:
  - **Thrust:** 4.2–4.6 kg needs ≈ 1.1 kgf per motor; not measured
  - **Rim drive:** N20 torque likely under 1 kg·cm; to test
  - **Flight dynamics:** Gazebo motion is kinematic, flights are scripted
  - **Sensor values:** assumptions until datasheets and bench tests
  - **Real data:** networks need fine-tuning (other simulator: AP50 0.73)
- Notes: We are explicit about the gap to reality. The first hardware task is the thrust test, because nothing should fly before it. The N20 gear-motors that drive the wheel rims are small; M4 drives the same kind of rim gear with a larger 25 mm gear-motor, which is our fallback. On a different simulator the detector dropped to AP50 0.73, so real images will be needed.

### Slide 40: FYP2 met its objectives in simulation
- Section label: Conclusion
- Table: Objective | Evidence | Status (teal "Validated")
  - Transformation | 0 mm scrub, servos < 50% of rating | Validated
  - AI decision layer | AP50 0.868; TravNet 10× safer than rules | Validated
  - Safety | rules decide; fly-overs called in time; 0 collisions | Validated
  - Simulation validation | 100 / 100 trials; 100-building benchmark | Done
  - Search and rescue | 96% found; 6 / 6 live; 0 false; 0 unsafe | Validated
  - Cost | ≈ $4,740 | above FYP1 estimate
- Notes: In one sentence: the design works in simulation on buildings it never saw, and we know exactly what to test first on hardware.

### Slide 41: What is new in our work
- Section label: Conclusion · Novelty
- Left, five bullets:
  - **Printable kneel-and-flip leg:** M4's lift-then-turn idea [6], one servo per joint
  - **Networks see, rules decide:** no flight from the camera alone
  - **Multi-floor search without GPS or plan:** finds the opening itself
  - **Real robot checked against the building:** every frame, measured shape
  - **Honest numbers:** unseen buildings, intervals, disclosed scenarios
- Image (right, half the slide): `ai_detection_model/docs/report/figures/design_hero.png`
- Notes: Multi-modal robots exist, and we credit M4 for the idea of lifting the wheels before turning them into rotors. What is new is the combination: a printable leg with one servo per joint, an explainable decision layer where networks never fly the robot alone, and a complete search-and-rescue mission across floors, validated on buildings the AI never saw.

### Slide 42: Next: build, test thrust, then fly
- Section label: Conclusion · Future Work
- Native numbered timeline, left to right, colour from teal to orange:
  1. Procure and print the parts
  2. Thrust test, rim-drive torque test
  3. Bench bring-up: Jetson TensorRT, Airy, ESP32, MAVLink
  4. Ground modes, then transformation without propellers
  5. Tethered hover
  6. Full mission on a mock collapsed structure
- Small line under it: **Design changes from simulation:** crawl limit towards 16 cm · tilt the lower LiDAR 10–15° · 25 mm gear-motor if the N20 is too weak · weigh each flight by its energy, as M4's planner does [6]
- Notes: The order is chosen for safety: nothing flies before the thrust test, and the transformation is tested without propellers first.

### Slide 43: We used knowledge from our previous courses in every layer
- Section label: Use of Knowledge from Previous Courses
- Table: Course **[team: add the exact BAU course name and code]** | Where we used it
  - Control systems | PID loops, flight stabilisation, mode state machine
  - Microprocessors / embedded systems | ESP32-S3 servo control, Pixhawk, serial links
  - Electronics and power | ESCs, 6S LiPo, power distribution, battery sag model
  - Signals, probability and statistics | LiDAR noise, scan matching, belief map, Wilson intervals
  - Programming, algorithms and AI / machine learning | simulators, path planning, network training
  - Engineering drawing / CAD | SolidWorks arm design, FreeCAD study of M4, 3-D printing constraints
- Notes: Replace the left column with the course names and codes from our study plan. Each of us can point to the layer that used their courses most.

### Slide 44: References
- Section label: References
- IEEE style, 14 pt, two columns:
  - [2] D. D. Fan et al., "Autonomous Hybrid Ground/Aerial Mobility in Unknown Environments," arXiv:2009.05631, 2020.
  - [3] J. R. Page and P. E. I. Pounds, "The Quadroller: Modeling of a UAV/UGV Hybrid Quadrotor," IROS, 2014.
  - [6] E. Sihite et al., "Multi-Modal Mobility Morphobot (M4) with Appendage Repurposing for Locomotion Plasticity Enhancement," Nature Communications, vol. 14, 3323, 2023.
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

### Slide 45: Thank you. Questions?
- Section label: none
- Centre, large: **Thank you. Questions?**
- Under it, small image: `ai_detection_model/docs/report/figures/design_modes_render.png`
- Under it, small: the live simulation, the videos and the full report are available for the jury
- Notes: Thank you. We are happy to answer questions and to show the live simulation.
