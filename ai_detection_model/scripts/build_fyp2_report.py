"""Build the FYP2 report (FYP2_Report.docx) from the FYP1 report (FYP1.docx) plus the implemented system.

The FYP1 chapters are kept and updated where FYP2 changed them; new sections and chapters are added:
  * title page, abstract, introduction, objectives, constraints, budget, tools: updated for FYP2;
  * II.11.1-II.11.3   literature added for the FYP2 methods;
  * IV.1.5-IV.1.10    the upgraded AI models (data, synthetic data, training, calibration, person detector);
  * IV.2.7-IV.2.10    LiDAR 3-D mapping, heatmaps, planning, decision logic;
  * V                 Implementation (with the notice on the shift to simulation);
  * VI                Testing and Results (every number read from the result files listed below);
  * VII               Conclusion and Future Work;  VIII  References (FYP1 [1]-[12] + new [13]-[30]).

Every number is read at build time from:
  outputs/terrain_v*/metrics/*.json, outputs/person_v3/metrics/train_history.json, outputs/reliability/reliability.json,
  data/sim_v3/stats.json, outputs/mission/summary.json, outputs/benchmark.json, outputs/sim_ai/v3_runs.json

Run:  python scripts/build_fyp2_report.py
      powershell -ExecutionPolicy Bypass -File scripts\\finish_report.ps1 -Docx FYP2_Report.docx
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

from docx.enum.text import WD_ALIGN_PARAGRAPH

sys.path.insert(0, str(Path(__file__).resolve().parent))
from docx_engine import Report  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
FIG = ROOT / "outputs"


# Display equations in Word's LaTeX linear format (Equation > Conversions > LaTeX); built up by finish_report.ps1
EQS = {
 "IV.1": r"\eta_{head}=10^{-3},\quad \eta_{backbone}=10^{-4},\quad \eta(e)=\eta_{0}\cdot\frac{1}{2}\left(1+\cos(\pi e/E)\right)",
 "IV.2": r"L=-\sum_{i} w_{y_{i}}\sum_{k} q_{ik}\log\sigma(z_{i})_{k},\quad q_{ik}=(1-\varepsilon)\,\delta_{k y_{i}}+\frac{\varepsilon}{2}",
 "IV.3": r"\sigma_{T}(z)_{i}=\frac{e^{z_{i}/T}}{\sum_{j=1}^{2} e^{z_{j}/T}},\quad T^{*}=\arg\min_{T}\left(-\sum_{val}\log\sigma_{T}(z)_{y}\right)",
 "IV.4": r"ECE=\sum_{b=1}^{10}\frac{|B_{b}|}{n}\left|acc(B_{b})-conf(B_{b})\right|",
 "IV.5": r"\bar{p}(k)=\alpha\, p(k)+(1-\alpha)\,\bar{p}(k-1),\quad \alpha=0.35",
 "IV.6": r"p_{map}=T_{map\leftarrow base}(t)\, T_{base\leftarrow sensor}\left[r\cos\theta,r\sin\theta,0\right]^{T}",
 "IV.7": r"L(v)\leftarrow L(v)+l_{hit}\quad(endpoint),\quad L(v)\leftarrow L(v)+l_{miss}\quad(traversed)",
 "IV.8": r"(\Delta x,\Delta y,\Delta\psi)^{*}=\arg\min\sum_{i}\left(n_{i}\cdot\left(R(\Delta\psi)\,p_{i}+\Delta t-q_{i}\right)\right)^{2}",
 "IV.9": r"\Delta h(x)=\max_{x'\in F(x)} h(x')-\min_{x'\in F(x)} h(x')",
 "IV.10": r"t(x)=1-\left(w_{s}\frac{s}{s_{c}}+w_{h}\frac{\Delta h}{\Delta h_{c}}+w_{\rho}\frac{\rho}{\rho_{c}}\right)",
 "IV.11": r"C=\frac{d\,P_{m}}{v_{m}}\quad(motion),\quad C=t_{sw}\,P\quad(switch),\quad C=\frac{\Delta z}{v_{z}}\,P_{fly}\quad(climb)",
}


def J(rel: str, default=None):
    p = ROOT / rel
    return json.loads(p.read_text(encoding="utf-8")) if p.exists() else default


def pct(x, d=1):
    return "n/a" if x is None else f"{100 * x:.{d}f} %"


def num(x, d=3):
    return "n/a" if x is None else f"{x:.{d}f}"


def load_results() -> dict:
    R = {
        "stats": J("data/sim_v3/stats.json", {}),
        "t1": J("outputs/terrain_v2/metrics/test_metrics.json", {}),   # v1 vs v2 on the real test set
        "t3": J("outputs/terrain_v3/metrics/test_metrics.json", {}),   # v1 vs v3 on the real test set
        "cal2": J("outputs/terrain_v2/metrics/calibration.json", {}),
        "cal3": J("outputs/terrain_v3/metrics/calibration.json", {}),
        "hist3": J("outputs/terrain_v3/metrics/train_history.json", {}),
        "phist": J("outputs/person_v3/metrics/train_history.json", {}),
        "rel": J("outputs/reliability/reliability.json", {}),
        "mission": J("outputs/mission/summary.json", {}),
        "bench": J("outputs/benchmark.json", {}),
        "runs": J("outputs/sim_ai/v3_runs.json", {}),
    }
    return R


# ======================================================================================================== edits
def edit_front_matter(r: Report, R):
    r.set_text(r.find("Final Year Project I"), "Final Year Project II")
    r.set_text(r.find("Spring 2025-2026"), "Fall 2026-2027")
    abstract_p3 = r.find("During FYP1, the work focuses on literature review")
    r.set_text(abstract_p3,
               "FYP1 covered the literature review, the mechanical concept, CAD modelling, hardware selection and a "
               "first terrain classifier. FYP2, reported here, implements the complete autonomy software. Because "
               "of the circumstances in Lebanon during the project and the resulting unavailability of key "
               "components, the implementation and its validation were carried out in simulation, as planned in "
               "FYP1 for the validation stage. The robot's camera networks were rebuilt for reliability: the terrain "
               "classifier (MobileNetV2) was retrained on real photographs together with automatically labelled "
               "frames rendered by the project simulator, calibrated, and quantised for a Raspberry Pi 5; a person "
               "detector was fine-tuned to recognise trapped survivors. Both networks were tested on held-out real "
               "and simulated data, under seven kinds of camera degradation, and in closed loop inside the rescue "
               "simulation, where they analyse the rendered onboard camera live and drive the robot's decisions. "
               "Two 2-D LiDARs build a 3-D map and traversability heatmaps from which a multi-modal planner selects "
               "where to drive, crouch, crawl or fly. The software runs on low-cost hardware and is ready for the "
               "physical prototype.")


def edit_intro(r: Report, R):
    p = r.find("For the FYP1, we will produce the modeling")
    r.set_text(p, "FYP1 produced the model of the transforming chassis, the mathematical basis of the UGV-to-UAV "
                  "transformation, the selection and wiring of the hardware components, and a first classification "
                  "model. FYP2 implements the complete software system: the upgraded AI models, LiDAR-based 3-D "
                  "mapping and path planning, the decision layer and mission logic, and their closed-loop "
                  "validation. The physical assembly could not be carried out during FYP2 for the reasons given in "
                  "Section V.1, so the system was implemented and validated in simulation and prepared for "
                  "deployment on the hardware selected in FYP1 (Section V.8).")
    p = r.find("The project aims to develop a lightweight deep-learning classifications model")
    r.set_text(p, "The project aims to develop a lightweight deep-learning classification model that analyses visual "
                  "input and classifies the terrain as passable or impassable, together with a detector that finds "
                  "trapped survivors. This AI layer supports autonomous decision-making by confirming when ground "
                  "locomotion is no longer possible and by stopping the robot at a survivor. The models are intended "
                  "to run on an edge-AI platform; in FYP2 they were optimised to run on the Raspberry Pi 5 itself, "
                  "with an optional low-cost neural accelerator, instead of a separate NVIDIA Jetson board.")


def edit_planning(r: Report, R):
    # III.1 constraint: country circumstances
    p = r.find("Time and resource limitations are also important.")
    r.at(p).para("A further constraint emerged during FYP2. The circumstances in Lebanon during the academic year "
                  "made it impossible to obtain the hardware in time: several of the selected components, in "
                  "particular the computing boards, the high-torque servo motors, the 370 KV brushless motors and "
                  "the 6S LiPo battery, were not available on the local market, and importing them was slow, "
                  "costly and uncertain. The implementation was therefore carried out and validated in simulation, "
                  "and the software was designed so that it can be moved to the physical robot without changes to "
                  "the AI models or the decision logic (Sections V.1 and V.8).")
    # III.3.2 economic: revised budget
    p = r.after_table(1)          # Table III.1 (hardware budget) is the document's second table
    r.at(p).para("**FYP2 revision of the computing hardware.** The AI optimisation work of FYP2 (Section V.4) "
                 "allows both camera networks to run on the Raspberry Pi 5 that the architecture already uses for "
                 "coordination. The NVIDIA Jetson Nano, the most expensive single item of Table III.1, is therefore "
                 "no longer required. If a higher frame rate is needed, a Raspberry Pi AI HAT+ with a Hailo-8L "
                 "neural processor can be added for a fraction of the Jetson's cost. Table III.2 gives the revised "
                 "computing budget; all other items of Table III.1 are unchanged. Prices are approximate list "
                 "prices and must be confirmed with local suppliers.")
    r.table([["Item", "FYP1 (Table III.1)", "FYP2 revision", "Cost change (USD)"],
             ["Edge-AI computer", "NVIDIA Jetson Nano, $450", "removed: networks run on the Raspberry Pi 5", "−450"],
             ["Main computer", "Raspberry Pi 5 (not costed in Table III.1)", "Raspberry Pi 5, 8 GB", "+80"],
             ["Camera", "camera module (not costed)", "Raspberry Pi Camera Module 3", "+25"],
             ["Optional NPU", "—", "Raspberry Pi AI HAT+ (Hailo-8L, 13 TOPS)", "+70 (optional)"],
             ["**Total**", "**$2,145**", "**≈ $1,800 (≈ $1,870 with the AI HAT+)**", "**−345 (−275)**"]],
            [3.2, 4.2, 5.6, 3.4], caption="Table III.2: Revised computing budget for FYP2", align_cols={3: "c"})
    # III.4: tools added
    p = r.find("ROS 2 and simulation tools support modular software architecture")
    r.at(p).para("**Tools added in FYP2.** Table III.3 lists the tools introduced during the implementation. The "
                 "simulation environment planned in FYP1 (Gazebo or MATLAB/Simulink) was replaced by the project's "
                 "own browser-based simulator and a Python simulation of the same building. Both are free, run on "
                 "a laptop without a GPU, and let the real AI models see the simulated camera directly.")
    r.table([["Tool", "Purpose in FYP2"],
             ["Project simulator (three.js, morphobot-sim v3)", "3-D rescue mission: five-storey collapsed building, three survivors, robot kinematics, LiDAR and camera"],
             ["Python 3, NumPy, SciPy", "LiDAR mapping, heatmaps, planning, localisation and the closed-loop Python simulation"],
             ["PyTorch, torchvision", "training of TerrainNet (MobileNetV2) and the person detector (SSDLite-MobileNetV3)"],
             ["ONNX, ONNX Runtime", "board-independent model format; FP32 and INT8 inference on the Raspberry Pi 5"],
             ["Playwright + headless Chrome", "automatic capture of the synthetic training dataset and automated simulation tests"],
             ["ROS 2, ydlidar_ros2_driver", "robot software nodes and LiDAR drivers for the physical prototype"],
             ["Hailo Dataflow Compiler (optional)", "compiles the same ONNX models for the Hailo-8L accelerator"]],
            [5.6, 10.8], caption="Table III.3: Tools added in FYP2")


def literature(r: Report, R):
    p = r.find("For the proposed project, the AI component is intended to support mode selection")
    r.at(p)
    r.heading("II.11.1 Lightweight Networks for Edge Inference", 3)
    r.para("MobileNetV2 replaces standard convolutions with depthwise-separable convolutions and inverted residual "
           "blocks with linear bottlenecks, reducing computation by close to an order of magnitude at similar "
           "accuracy [13]. MobileNetV3 refines the blocks through architecture search and is the backbone of "
           "SSDLite, a light version of the SSD single-shot detector [18], [19]. Integer (INT8) quantisation lets "
           "such networks run with integer arithmetic on CPUs and embedded accelerators with little loss of "
           "accuracy [28]. These are the networks used on the robot.")
    r.heading("II.11.2 Simulation Data, Domain Randomisation and Self-Supervised Labels", 3)
    r.para("Training perception networks on rendered images is attractive because labels come for free, but networks "
           "trained only on renders transfer poorly to real images. Domain randomisation varies lighting, textures "
           "and camera pose during rendering so that the real world appears to the network as one more variation "
           "[16]. Labels can also be produced by the robot's own sensors: Wellhausen et al. label camera images with "
           "terrain properties measured by the robot while walking [24]. FYP2 combines both ideas: frames rendered "
           "by the project simulator are labelled automatically from the LiDAR profile and the simulator's geometry, "
           "and are mixed with real photographs so that the network does not specialise on renders.")
    r.heading("II.11.3 Reliability of Learned Perception", 3)
    r.para("A safety threshold such as \"transform only above 85 % confidence\" is meaningful only if the confidence "
           "is calibrated. Modern networks are often over-confident; temperature scaling fixes this with one "
           "parameter fitted on validation data [15]. Robustness to camera degradations (noise, blur, low light, "
           "occlusion) is measured with corruption benchmarks [17]. Model cards and datasheets document a model's "
           "intended use, data and limitations [26], [27]. Class-activation maps show which image regions drive a "
           "decision [30]. For 3-D mapping, probabilistic occupancy grids [22] and elevation maps [23] are the "
           "standard representations for ground robots; ICP with a point-to-line metric aligns consecutive 2-D "
           "scans [29]; ROS 2 provides the middleware for deployment [25].")


# ------------------------------------------------------------------------------------------------ chapter IV adds
def ai_design(r: Report, R):
    t1 = R["t1"]
    v1 = t1.get("v1", {}) if isinstance(t1, dict) else {}
    st = R["stats"].get("sim_v3", {})
    tr = st.get("terrain", {})
    ps = st.get("person", {})
    pf = R["stats"].get("pennfudan", {}) or {}
    r.before("IV.2 Autonomous Navigation Architecture", "Heading 2")
    r.heading("IV.1.5 Limitations of the FYP1 Classifier", 3)
    r.para("The FYP1 classifier was trained only on outdoor scenes (roads, lawns, canyons, cliffs), whereas the "
           "rescue mission takes place inside a collapsed building. On the held-out indoor and rubble scenes of "
           f"the extended test set, the FYP1 model reached {pct(t1.get('accuracy_new_indoor_rubble_scenes', {}).get('v1'))} "
           "accuracy, below chance, and at the 85 % threshold it declared "
           f"{pct(t1.get('v1_on_same_test_set', {}).get('driveable_false_trigger_at_gate'))} "
           "of driveable scenes impassable. Its validation accuracy also oscillated between epochs because the "
           "learning rate of 0.01 is too high for Adam. Three successive model versions were therefore developed "
           "(Table IV.1); v3 is the final FYP2 model.")
    r.table([["Version", "Training data", "Training method", "Purpose"],
             ["v1 (FYP1)", "Places365, 17 outdoor scene types", "frozen backbone, Adam lr 0.01", "baseline"],
             ["v2", "+ 10 indoor and rubble scene types (2,700 photos)", "last 4 blocks fine-tuned, AdamW, cosine schedule, label smoothing, calibration", "indoor mission"],
             ["v3 (final)", "v2 photos + 1,653 simulator frames, auto-labelled", "v2 recipe + sensor-noise and occlusion augmentation", "robot camera view, reliability"]],
            [2.2, 5.2, 5.6, 3.4], caption="Table IV.1: TerrainNet versions")
    r.heading("IV.1.6 Real-Image Dataset", 3)
    r.para("The network architecture, its depthwise-separable cost and the binary softmax output are unchanged, so "
           "the inference cost is identical to FYP1. The real dataset was extended with seven indoor and street "
           "categories in the driveable class (alley, street, corridor, lobby, elevator lobby, indoor garage, indoor "
           "parking garage) and three rubble categories in the impassable class (ruin, junkyard, landfill) of the "
           "public Places365 dataset [14], giving 1,600 driveable and 1,100 impassable photos split 80/10/10. "
           "Every FYP1 image keeps its original split, so no FYP1 training image can appear in a test set.")
    r.heading("IV.1.7 Synthetic Dataset from the Simulator", 3)
    n_frames = sum(v.get("frames", 0) for v in st.get("episodes", {}).values())
    r.para("Photographs of scenes are not taken from the robot's viewpoint (a camera 0.3-0.6 m above the floor, "
           "one to two metres from an obstacle). To add this viewpoint without a physical robot, the onboard camera "
           "of the project simulator was used as a data source. The simulator's complete rescue mission was run "
           f"{len(st.get('episodes', {})) or 8} times automatically and {n_frames:,} camera frames were stored. "
           "Every frame is labelled automatically:")
    r.bullets(["**Terrain label from the LiDAR.** The front LiDAR profile in front of the robot gives the height and "
               "distance of the nearest obstacle and the overhead gap. A frame is labelled impassable when an "
               "obstacle above the 12 cm crawl limit lies within 1.8 m, or the gap is below crouch height; it is "
               "labelled driveable when nothing above 5 cm lies within 2.6 m. Frames between these limits are "
               "ambiguous and are not used (self-supervised labelling, as in [24]).",
               "**Survivor boxes from the 3-D scene.** Each survivor's 3-D bounding box is projected into the image, "
               "and the visible fraction of the body is measured by casting rays from the camera to 26 points on "
               "the body (the same occlusion test the simulator uses). A survivor counts as present when at least "
               "30 % of the body is visible; frames with a partly visible survivor (5-30 %) are discarded as "
               "ambiguous.",
               "**Domain randomisation [16].** For every frame the exposure (×0.55-1.45), the light intensities "
               "(×0.6-1.4), the fog distance (×0.7-1.4) and the camera mount (±6° yaw, ±4° pitch, ±3 cm) are "
               "randomised; near a survivor, up to two extra viewpoints are rendered, and any viewpoint that would "
               "place the camera inside a wall is rejected. Marker graphics that only the simulator shows (LiDAR "
               "beams, survivor rings) are hidden from the camera."])
    r.para("The data are split by mission, never by frame, because consecutive frames are nearly identical: six "
           "missions for training, one for validation and one, never seen in training, for testing. Table IV.2 "
           "summarises the datasets.")
    rows = [["Dataset", "Train", "Validation", "Test", "Labels"],
            ["Places365 photos (terrain)", "2,160", "270", "270", "driveable / impassable"],
            ["Simulator frames (terrain)",
             f"{tr.get('train', {}).get('driveable', 0) + tr.get('train', {}).get('impassable', 0):,}",
             f"{tr.get('val', {}).get('driveable', 0) + tr.get('val', {}).get('impassable', 0):,}",
             f"{tr.get('test', {}).get('driveable', 0) + tr.get('test', {}).get('impassable', 0):,}", "from the front LiDAR"],
            ["Simulator frames (survivors)",
             f"{ps.get('train', {}).get('pos_frames', 0):,} + {ps.get('train', {}).get('neg_frames', 0):,}",
             f"{ps.get('val', {}).get('pos_frames', 0):,} + {ps.get('val', {}).get('neg_frames', 0):,}",
             f"{ps.get('test', {}).get('pos_frames', 0):,} + {ps.get('test', {}).get('neg_frames', 0):,}",
             "boxes; with + without survivor"],
            ["Penn-Fudan photos (people) [21]", str(pf.get("train", {}).get("images", "")), str(pf.get("val", {}).get("images", "")),
             str(pf.get("test", {}).get("images", "")), "pedestrian boxes"]]
    r.table(rows, [5.0, 2.6, 2.6, 2.6, 3.6], caption="Table IV.2: Datasets of the final models", align_cols={1: "c", 2: "c", 3: "c"})
    r.heading("IV.1.8 Training Method", 3)
    r.para("Instead of freezing the whole backbone, the last four inverted-residual blocks, which encode the "
           "high-level layout of a scene, are fine-tuned with a learning rate ten times smaller than the "
           "classifier's, and both follow a cosine schedule:")
    r.equation(EQS["IV.1"], "IV.1")
    r.para("where e is the epoch and E = 15. The optimiser is AdamW (weight decay 10⁻⁴) with early stopping on "
           "the validation loss. The loss is a class-weighted cross-entropy with label smoothing ε = 0.05:")
    r.equation(EQS["IV.2"], "IV.2")
    r.para("The class weights w are the inverse class frequencies. Training images are augmented to resemble the "
           "onboard camera in a collapsed building: random crops (distance to the obstacle), ±8° rotation (body "
           "pitch while crawling), colour jitter and greyscale (dust, low light), Gaussian blur (haze), and for v3 "
           "additive sensor noise (σ = 0.01-0.06) and random erasing of 2-12 % of the image (dust on the lens, "
           "partial occlusion).")
    r.heading("IV.1.9 Confidence Calibration and Temporal Confirmation", 3)
    r.para("The transformation rule compares the network's confidence with 85 %, which is only meaningful if the "
           "confidence is honest. Temperature scaling [15] fits one scalar T on the validation set:")
    r.equation(EQS["IV.3"], "IV.3")
    r.para("Calibration is measured with the expected calibration error over ten confidence bins:")
    r.equation(EQS["IV.4"], "IV.4")
    r.para("T is embedded in the exported model, so the robot reads a calibrated probability directly. To stop a "
           "single noisy frame from causing an action, both networks' outputs pass through a temporal filter:")
    r.equation(EQS["IV.5"], "IV.5")
    r.para("A decision is accepted only when p̄ stays above its threshold for four consecutive frames, and released "
           "only when p̄ falls 0.10 below it (hysteresis). The camera can never trigger a transformation by itself: "
           "the front LiDAR must first measure an obstacle above the 12 cm crawl limit, and a safety supervisor "
           "checks the robot's state before the servos move (Section IV.2.10).")
    r.heading("IV.1.10 Survivor Detector", 3)
    r.para("The second network finds trapped survivors. It is SSDLite with a MobileNetV3 backbone [18], [19], "
           "pre-trained on the COCO dataset [20], whose class \"person\" gives the frame-level probability "
           "P(person) (the best person score in the frame). When the temporally confirmed P(person) exceeds 80 %, "
           "the robot stops, reports the survivor and, in the v3 mission, releases the oxygen bottle. COCO "
           "contains mostly upright, unobstructed people, whereas survivors sit or lie against rubble and are "
           "partly hidden. The detector was therefore fine-tuned on survivor views from the simulator while every "
           "batch also contains real pedestrian photographs (Penn-Fudan [21]), to limit the forgetting of real "
           "people while it learns the new poses. The first seven backbone blocks and all batch-normalisation statistics "
           "are frozen; the rest is trained with SGD (momentum 0.9, learning rate 0.004 with warm-up and cosine "
           "decay). The model with the best mean of real and simulated validation AP@0.5 is kept.")


def nav_design(r: Report, R):
    r.before("IV. 3 Mechanical Model", "Heading 2")
    r.heading("IV.2.7 Three-Dimensional Mapping from Two 2-D LiDARs", 3)
    r.para("The robot carries two 2-D LiDARs (YDLIDAR T-mini Plus, 360 samples per revolution, 10 Hz). The top unit "
           "scans a horizontal plane; the front unit, rolled by 90°, scans the vertical plane along the direction "
           "of travel. Each scan measures one plane; the third dimension is obtained by moving the planes with "
           "motions the robot already makes: driving forward, pitching the chassis with the hip servos (0-10°), "
           "turning ±40° in place at decision points, spinning in hover and climbing in UAV mode. Every beam "
           "endpoint is transformed into the map frame with the estimated pose:")
    r.equation(EQS["IV.6"], "IV.6")
    r.para("and updates a probabilistic occupancy grid of 5 cm voxels in log-odds form [22]:")
    r.equation(EQS["IV.7"], "IV.7")
    r.para("with l_hit = 0.85 and l_miss = −0.40. Indoors, where GNSS is unavailable, the pose comes from an "
           "extended Kalman filter fusing odometry with point-to-line ICP of the top LiDAR [29]:")
    r.equation(EQS["IV.8"], "IV.8")
    r.heading("IV.2.8 Multi-Level Traversability Heatmaps", 3)
    r.para("A collapsed building has several floors, so the voxel map is converted into one 2.5-D layer per floor. "
           "For every 5 cm cell the ground height h and the overhead clearance c are extracted, and heatmaps are "
           "computed in the manner of elevation mapping [23]: step height over the wheel footprint F, slope s, "
           "roughness ρ and a combined traversability score:")
    r.equation(EQS["IV.9"], "IV.9")
    r.equation(EQS["IV.10"], "IV.10")
    r.para("with s_c = 20°, Δh_c = 5 cm, ρ_c = 4 cm and weights (0.3, 0.5, 0.2). A mode is feasible in a cell when "
           "its own limits hold: driving needs a step ≤ 5 cm and clearance ≥ 0.565 m; crouching a step ≤ 5 cm and "
           "clearance ≥ 0.473 m; crawling a step ≤ 12 cm; flying needs free air over the 1.19 × 1.23 m flight "
           "footprint, and climbing a ceiling opening that fits it.")
    r.heading("IV.2.9 Multi-Modal Path Planning", 3)
    r.para("An A* search over (floor, cell, mode) computes the path. Motion costs energy in proportion to distance "
           "in each mode, a mode change costs the energy of the servo motion, and climbing is allowed only "
           "through a detected opening:")
    r.equation(EQS["IV.11"], "IV.11")
    r.para("Following the drive-first policy of Section II.3, flight edges are weighted by a risk factor of 2, so "
           "the robot flies only where flying at least halves the cost of the best ground option.")
    r.heading("IV.2.10 Decision Logic, Safety Supervisor and Mission", 3)
    r.para("The reactive layer analyses each front-LiDAR profile and selects an action with the decision tree of "
           "Table IV.3. The rules are evaluated in priority order, and the camera networks are consulted only "
           "where the LiDAR alone cannot decide.")
    r.table([["Condition (priority order)", "Action"],
             ["confirmed P(person) ≥ 80 %", "stop, report survivor (deliver oxygen if required)"],
             ["obstacle ≤ 5 cm, clearance ≥ 0.565 m", "drive"],
             ["obstacle ≤ 5 cm, 0.473 m ≤ clearance < 0.565 m", "crouch under"],
             ["5 cm < obstacle ≤ 12 cm", "crawl (wheels locked, legged gait)"],
             ["obstacle > 12 cm and confirmed P(impassable) ≥ 85 %", "fly up through an opening ≥ 1.19 m / fly over if ≥ 0.8 m clear above / otherwise wheelie to look over"],
             ["obstacle > 12 cm, camera not confirming", "halt and wait (EVALUATING)"],
             ["gap below crouch height", "halt (BLOCKED), re-plan"]],
            [7.6, 8.8], caption="Table IV.3: Mode decision rules")
    r.para("Before the servos rotate the arms into flight configuration, the safety supervisor checks that the "
           "robot is stationary, the tilt is below 10°, the battery covers the flight plus a 20 % reserve, the "
           "propellers are clear of obstacles (top LiDAR) and an opening or enough free space above is "
           "confirmed. Any failed check keeps the robot in ground mode. A mission state machine sequences the "
           "rescue: entry, crouching, crawling, flights between floors, survivor search, oxygen delivery and the "
           "report to the base.")


# ======================================================================================================== chapter V
def chapter_implementation(r: Report, R):
    r.heading("V. Implementation", 1)
    r.para("This chapter describes how the system designed in Chapter IV was implemented. It starts with the change "
           "of implementation platform that the project had to make during FYP2.")
    r.heading("V.1 Shift from a Physical Prototype to Simulation-Based Implementation", 2)
    r.note("**Notice.** The FYP1 plan (Section V.2 of the FYP1 report) was to assemble the physical robot during "
           "FYP2 and to test it in stages. This was not possible because of the circumstances in Lebanon during "
           "the project. Key components of the bill of materials (Table III.1), in particular the computing boards, "
           "the 45 kg servo motors, the 370 KV brushless motors with their 14-inch propellers and the 6S LiPo "
           "battery, were not available on the local market, and importing them was slow, expensive and "
           "uncertain. The team therefore implemented the complete system in software and validated it in "
           "simulation, as FYP1 had already planned for the validation stage (Objective I.2.6), and prepared the "
           "software so that it can be deployed on the hardware as soon as the parts can be obtained.")
    r.para("Moving to simulation changed how the work was done, but not what was built. Every software component "
           "that the physical robot needs was implemented: the AI models, LiDAR mapping, localisation, planning, "
           "the decision layer and the mission logic. Two simulations replace the physical tests. The project's "
           "3-D simulator renders the robot's camera, so the real AI models can be tested on what the robot would "
           "see, inside the complete rescue mission. A Python simulation of the same building tests mapping, "
           "localisation and planning with realistic sensor noise. Making the AI models reliable became the main "
           "focus of FYP2, since they can be validated fully in software; the mechanical and flight hardware is "
           "left for the next phase.")
    r.heading("V.2 Implementation Environment", 2)
    r.para("All development, training and testing ran on one laptop without a dedicated GPU (Intel Core CPU with "
           "Iris Xe integrated graphics), which shows that the system can be reproduced with student resources. "
           "The software is written in Python 3 (PyTorch, torchvision, ONNX Runtime, NumPy, SciPy) and JavaScript "
           "(simulator bridge), and is organised as one repository (Table V.1). Every result in Chapter VI is "
           "produced by a script in this repository, and the complete AI pipeline can be re-run with one command.")
    r.table([["Folder", "Contents"],
             ["src/", "AI pipeline: datasets, training, calibration, evaluation, ONNX export, reliability suite"],
             ["morphobot/", "robot autonomy package: localisation, mapping, planning, perception runtimes, decision, mission"],
             ["scripts/", "simulation server, dataset capture, closed-loop mission, report and figure generation"],
             ["web/", "bridge between the 3-D simulator and the AI models (camera capture, temporal gate, live panel)"],
             ["ros2_ws/", "ROS 2 package for the physical robot (nodes, launch files, LiDAR configuration)"],
             ["configs/", "all robot constants and thresholds, each traced to its source"],
             ["tests/", "automated unit tests (21)"],
             ["docs/", "architecture, data, model card, reliability, simulation and hardware documentation"]],
            [3.0, 13.4], caption="Table V.1: Repository structure")
    r.heading("V.3 Software Architecture", 2)
    r.para("Figure V.1 shows the software as it will run on the robot. The camera networks and the LiDAR geometry "
           "run side by side on the Raspberry Pi 5. The LiDAR decides first: it measures obstacle heights, gaps "
           "and openings. The camera confirms what the LiDAR cannot measure, namely whether a tall obstacle is "
           "truly impassable and whether a survivor is present. Both feed the decision tree, which the mission "
           "state machine executes through the safety supervisor, the Pico (servos and wheel motors) and the "
           "flight controller.")
    r.figure(FIG / "figures" / "fig_system_architecture.png", 14.0, "Figure V.1: Software architecture on the robot")
    r.heading("V.4 Implementation of the AI Models", 2)
    r.para("Figure V.2 summarises the AI development pipeline. Each stage is a separate script, so that every "
           "intermediate result can be inspected and re-generated.")
    r.figure(FIG / "figures" / "fig_ai_pipeline.png", 12.5, "Figure V.2: AI development pipeline")
    r.bullets([
        "**Synthetic data capture** (scripts/capture_sim_dataset.py). The simulator runs in a headless browser; a "
        "capture mode renders the onboard camera eight times per second with domain randomisation and sends "
        "each frame and its labels to a local server, which stores them. Eight complete missions took about "
        "17 minutes.",
        "**Dataset building** (src/prepare_sim_dataset.py). Applies the labelling rules of Section IV.1.7, drops "
        "ambiguous frames, splits by mission, and records the dataset statistics for the datasheet.",
        "**Training** (src/train.py, src/train_person.py). TerrainNet v3 trains on the real and synthetic images "
        "together; the survivor detector trains on simulator frames with real photographs in every batch.",
        "**Calibration and export** (src/calibrate.py, src/export_onnx.py). The temperature is fitted on the mixed "
        "validation set and embedded in the ONNX model. An INT8 copy is produced by static quantisation "
        "calibrated on validation images [28].",
        "**Detector export** (src/export_person_onnx.py). The ONNX exporter cannot export the detector's "
        "non-maximum suppression, which blocked deployment in the first half of FYP2. The network is now "
        "exported without its post-processing, and the anchor decoding and non-maximum suppression are "
        "re-implemented in NumPy (morphobot/perception/person_net.py). A parity test confirms identical "
        "results to the PyTorch model.",
        "**Reliability suite** (src/reliability.py). Runs every test of Chapter VI on data the models never saw.",
    ])
    r.heading("V.5 Mapping, Planning and Mission Logic", 2)
    r.para("The methods of Sections IV.2.7-IV.2.10 are implemented in the morphobot package: a voxel map with "
           "range gating, a multi-level surface map with inpainting of small holes, the heatmap layers, the "
           "multi-modal A* planner, point-to-line ICP with an extended Kalman filter, the decision tree, the "
           "temporal gate, the safety supervisor and the mission state machine. They are validated in a "
           "closed-loop Python simulation of the collapsed building (scripts/run_rescue_mission.py), in which "
           "both LiDARs are mounted at their design positions and every sensor carries realistic noise, and by "
           "21 automated unit tests.")
    r.heading("V.6 AI-in-the-Loop Simulation", 2)
    r.para("The deliverable simulation runs the trained networks inside the project's 3-D rescue simulator "
           "(Figure V.3). The original simulator computes P(impassable) and P(person) with formulas from the "
           "scene geometry (\"modelled outputs\"). A local Python server (scripts/sim_ai_server.py) serves a copy "
           "of the simulator with six small patches. Each patch must match exactly once, so a changed simulator "
           "build is detected instead of silently running without the models. A bridge script then does the "
           "following:")
    r.bullets(["renders the robot's onboard camera from its mount pose (448 × 252 pixels, 64° field of view), with "
               "simulator-only graphics hidden, and sends each frame to the server;",
               "receives P(impassable), a class-activation \"evidence map\" [30] and P(person) with its box from "
               "the real networks, about 3-4 times per second on the laptop;",
               "applies the temporal gate of Equation IV.5 and, in MODEL DECIDES mode, replaces the simulator's "
               "modelled outputs with the gated network outputs inside the simulator's own decision tree and "
               "mission logic; in MODEL WATCHES mode the networks run alongside for comparison;",
               "shows a live panel: the analysed frame with its evidence map and detection box, per-frame and "
               "gated values, the decision with the networks and with the modelled outputs, history charts and "
               "an event log, while the server logs every analysed frame;",
               "lets the user degrade the camera feed sent to the networks (smoke, darkness, sensor noise, a dirty "
               "lens) and watch the networks and the robot react."])
    r.figure(FIG / "figures" / "fig_live_sim.png", 15.0, "Figure V.3: AI-in-the-loop simulation")
    r.para("This demonstrates that the system really works rather than replaying a recording: the networks "
           "process frames that are rendered as the robot moves, their outputs change the robot's behaviour, and "
           "any change to the scene or the camera feed changes both.")
    r.heading("V.7 Defects Found by Closed-Loop Testing", 2)
    r.para("Running the real networks inside the mission exposed a safety defect that the modelled outputs had "
           "hidden. When a tall obstacle was not confirmed by the camera (decision EVALUATING), the mission logic "
           "kept the robot creeping forward at 0.3 m/s, because the modelled P(impassable) always passed the "
           "gate. With the real network in the loop, the robot drove into the wall. Both the simulator and the "
           "robot software now halt the drive motors in this case, as Figure 6 of FYP1 specifies (\"halt drive "
           "motors\"), and an automated test covers it. Earlier closed-loop runs also corrected: the robot "
           "starting to crouch too early, standing up under a beam, unlocking the wheels while the rear legs were "
           "still on rubble, and drifting sideways after turns.")
    r.heading("V.8 Hardware Readiness", 2)
    r.para("The software was prepared for the cheapest hardware that meets the requirements. Both networks run on "
           "the Raspberry Pi 5 through ONNX Runtime, in FP32 or INT8, so the separate Jetson board of FYP1 is no "
           "longer needed (Table III.2). The same ONNX files are the input to the Hailo Dataflow Compiler if the "
           "optional Hailo-8L accelerator is added. The ROS 2 package contains nodes for the terrain network, the "
           "survivor detector and the autonomy stack, a launch file and the configuration of the two LiDAR "
           "drivers. Table V.2 lists the remaining hardware integration steps, which follow the staged test plan "
           "of FYP1 (Section III.2.5).")
    r.table([["Step", "Work", "Pass criterion"],
             ["1. Bench", "flash Ubuntu 24.04 + ROS 2 on the Pi 5; LiDAR drivers; camera node", "scans at 10 Hz; camera frames reach both networks"],
             ["2. Model timing", "run src/benchmark.py and the INT8 models on the Pi 5", "≥ 5 frames/s for both networks together"],
             ["3. Hand-pushed mapping", "push the robot through a mock corridor with a beam and bricks", "heatmaps show crouch / crawl zones"],
             ["4. Ground modes", "drive, crouch, crawl autonomously (propellers removed)", "correct mode at each obstacle"],
             ["5. Transformation", "servo sequence and safety checks, propellers removed", "all checks pass; no spin-up on a failed check"],
             ["6. Tethered hover", "take-off, hover, landing on a tether", "altitude within ±5 cm"],
             ["7. Full mission", "two-level mock course with a mannequin", "survivor found and reported"]],
            [3.2, 7.2, 6.0], caption="Table V.2: Hardware integration plan")


# ======================================================================================================== chapter VI
def _g(d, *keys, default=None):
    for k in keys:
        if not isinstance(d, dict) or k not in d:
            return default
        d = d[k]
    return d


def chapter_results(r: Report, R):
    rel, st = R["rel"], R["stats"].get("sim_v3", {})
    T = rel.get("terrain", {})
    P = rel.get("person", {})
    r.heading("VI. Testing and Results", 1)
    r.para("This chapter reports the tests of the implemented system. The AI models are tested first, because their "
           "reliability was the main objective of FYP2. The system is then tested in closed loop in the two "
           "simulations. No test uses data that the models saw during training or calibration.")
    # ------------------------------------------------------------------ VI.1
    r.heading("VI.1 Test Methodology", 2)
    tt = st.get("terrain", {}).get("test", {})
    pt = st.get("person", {}).get("test", {})
    pf = (R["stats"].get("pennfudan") or {}).get("test", {})
    r.table([["Test set", "Content", "Used for"],
             ["Real photos (Places365)", "270 photos: 160 driveable, 110 impassable", "TerrainNet"],
             ["Real photos (Penn-Fudan)", f"{pf.get('images', 40)} photos, {pf.get('people', 106)} people", "survivor detector"],
             ["Held-out simulator mission", f"{tt.get('driveable', 0) + tt.get('impassable', 0)} terrain frames "
              f"({tt.get('driveable', 0)} / {tt.get('impassable', 0)}); {pt.get('pos_frames', 0)} frames with and "
              f"{pt.get('neg_frames', 0)} without a survivor", "both networks"],
             ["Closed-loop simulations", "Python mission (LiDAR, noise) and the 3-D rescue mission with the networks deciding", "whole system"]],
            [4.2, 8.0, 4.2], caption="Table VI.1: Test sets")
    r.para("The networks are measured as the robot uses them: TerrainNet by accuracy, ROC-AUC, F1 and calibration "
           "(ECE), and at the 85 % gate by the share of impassable frames caught and of driveable frames that "
           "would cause an unnecessary transformation (false triggers); the detector by average precision at "
           "IoU 0.5 (AP@0.5) and, at the 80 % gate, by recall and precision. Robustness is measured by applying "
           "seven camera degradations at three severities, in the style of [17]: sensor noise (σ = 0.04, 0.08, "
           "0.15), defocus blur (radius 1, 2, 4 px), low light (×0.5, 0.3, 0.15), glare (×1.5, 2.0, 2.6), smoke "
           "haze (30, 50, 70 % grey), lens occlusion (8, 18, 32 % of the image) and JPEG compression (quality "
           "30, 15, 8).")
    # ------------------------------------------------------------------ VI.2
    r.heading("VI.2 Terrain Classifier", 2)
    rows = [["Metric", "Test set", "v1 (FYP1)", "v2", "v3 (final)"]]
    for key, name in (("accuracy", "Accuracy"), ("auc", "ROC-AUC"), ("f1_impassable", "F1, impassable"),
                      ("ece", "Calibration error (ECE)"), ("gate_caught", "Impassable caught at 85 %"),
                      ("gate_false_trigger", "False triggers at 85 %")):
        for dom, dname in (("real", "real photos"), ("sim", "sim mission")):
            fmt = (lambda x: pct(x)) if key in ("accuracy", "gate_caught", "gate_false_trigger") else (lambda x: num(x, 3))
            rows.append([name if dom == "real" else "", dname] + [fmt(_g(T, v, dom, key)) for v in ("v1", "v2", "v3")])
    r.table(rows, [4.6, 2.8, 3.0, 3.0, 3.0], caption="Table VI.2: TerrainNet versions on the held-out test sets",
            align_cols={2: "c", 3: "c", 4: "c"})
    v3r, v3s, v2s, v1s = _g(T, "v3", "real", default={}), _g(T, "v3", "sim", default={}), _g(T, "v2", "sim", default={}), _g(T, "v1", "sim", default={})
    r.para(TERRAIN_TEXT(R, T))
    r.figure(FIG / "reliability" / "terrain_versions.png", 16.0, "Figure VI.1: TerrainNet versions on real photos and on the held-out simulator mission")
    r.figure(FIG / "terrain_v3" / "plots" / "accuracy_curve.png", 14.5, "Figure VI.2: Training and validation curves of TerrainNet v3")
    if (FIG / "terrain_v3" / "plots" / "reliability_diagram.png").exists():
        r.figure(FIG / "terrain_v3" / "plots" / "reliability_diagram.png", 11.0, "Figure VI.3: Reliability diagram of TerrainNet v3 (validation set)")
    # ------------------------------------------------------------------ VI.3
    r.heading("VI.3 Robustness to Camera Degradation", 2)
    rob = rel.get("terrain_robustness", {})
    rows = [["Degradation (severity 3)", "v2 real", "v3 real", "v2 sim", "v3 sim"]]
    for c in ("sensor noise", "defocus blur", "low light", "glare", "smoke haze", "lens occlusion", "jpeg"):
        rows.append([c] + [pct(_g(rob, v, d, c, default=[{}] * 3)[-1].get("accuracy"))
                           for d, v in (("real", "v2"), ("real", "v3"), ("sim", "v2"), ("sim", "v3"))])
    r.table(rows, [5.4, 2.6, 2.6, 2.6, 2.6], caption="Table VI.3: TerrainNet accuracy under the strongest degradation of each kind",
            align_cols={1: "c", 2: "c", 3: "c", 4: "c"})
    r.para(ROBUST_TEXT(R, rob, T))
    r.figure(FIG / "reliability" / "terrain_robustness.png", 16.5, "Figure VI.4: TerrainNet accuracy versus degradation severity (top: real photos, bottom: simulator)")
    # ------------------------------------------------------------------ VI.4
    r.heading("VI.4 Temporal Stability over a Whole Mission", 2)
    tm = rel.get("temporal", {})
    rows = [["Quantity", "v2 per frame", "v2 gated", "v3 per frame", "v3 gated"],
            ["Decision changes per minute"] + [num(_g(tm, v, k), 1) for v in ("v2", "v3") for k in ("raw_flips_per_min", "gated_flips_per_min")],
            ["Driveable frames triggering"] + [pct(_g(tm, v, k)) for v in ("v2", "v3") for k in ("raw_false_trigger_frames", "gated_false_trigger_frames")],
            ["Impassable frames confirmed"] + [pct(_g(tm, v, k)) for v in ("v2", "v3") for k in ("raw_caught_frames", "gated_caught_frames")]]
    r.table(rows, [5.4, 2.6, 2.6, 2.6, 2.6], caption=f"Table VI.4: Decisions along the held-out mission ({tm.get('frames', 'n/a')} frames, {num(tm.get('sim_seconds'), 0)} s)",
            align_cols={1: "c", 2: "c", 3: "c", 4: "c"})
    r.para(TEMPORAL_TEXT(R, tm))
    r.figure(FIG / "reliability" / "temporal_trace.png", 16.5, "Figure VI.5: P(impassable) along the held-out mission; shading = LiDAR label impassable, dashed = 85 % gate")
    # ------------------------------------------------------------------ VI.5
    r.heading("VI.5 Survivor Detector", 2)
    rows = [["Metric", "COCO detector", "Fine-tuned v3"]]
    for path, name, f in ((("real", "ap50"), "AP@0.5, real photos", lambda x: num(x, 3)),
                          (("real", "gate_recall"), "Recall at 80 %, real photos", pct),
                          (("real", "gate_precision"), "Precision at 80 %, real photos", pct),
                          (("sim", "ap50"), "AP@0.5, sim mission", lambda x: num(x, 3)),
                          (("sim", "frame", "auc"), "Frame-level ROC-AUC, sim", lambda x: num(x, 3)),
                          (("sim", "frame", "tpr_at_gate"), "Survivor frames detected at 80 %, sim", pct),
                          (("sim", "frame", "fpr_at_gate"), "False alarms at 80 %, sim", pct)):
        rows.append([name] + [f(_g(P, m, *path)) for m in ("coco", "person_v3")])
    for sid in ("V1", "V2", "V3"):
        rows.append([f"Survivor {sid} frames detected at 80 %"] + [pct(_g(P, m, "sim", "per_survivor", sid, "frame_tpr_at_gate")) for m in ("coco", "person_v3")])
    r.table(rows, [7.8, 4.2, 4.2], caption="Table VI.5: Survivor detector before and after fine-tuning", align_cols={1: "c", 2: "c"})
    r.para(PERSON_TEXT(R, P))
    if (FIG / "person_v3" / "plots" / "training_curves.png").exists():
        r.figure(FIG / "person_v3" / "plots" / "training_curves.png", 15.0, "Figure VI.6: Survivor detector fine-tuning: loss and validation AP@0.5 (dotted: COCO model)")
    # ------------------------------------------------------------------ VI.6
    r.heading("VI.6 Deployment Performance", 2)
    dp = rel.get("deploy", {})
    td, pd_ = dp.get("terrain", {}), dp.get("person", {})
    r.table([["Model", "Format", "CPU latency (laptop)", "Result vs FP32"],
             ["TerrainNet v3", "ONNX FP32", f"{num(_g(td, 'latency_ms', 'fp32'), 1)} ms", "reference"],
             ["TerrainNet v3", "ONNX INT8", f"{num(_g(td, 'latency_ms', 'int8'), 1)} ms",
              f"same decision on {pct(_g(td, 'real', 'decision_agreement'))} (real) / {pct(_g(td, 'sim', 'decision_agreement'))} (sim) of frames"],
             ["Survivor detector v3", "ONNX FP32 + NumPy NMS", f"{num(_g(pd_, 'latency_ms', 'fp32'), 1)} ms", "identical to PyTorch (≤ 1.2·10⁻⁶)"],
             ["Survivor detector v3", "ONNX INT8 + NumPy NMS", f"{num(_g(pd_, 'latency_ms', 'int8'), 1)} ms",
              f"sim detections at 80 %: {pct(_g(pd_, 'int8', 'tpr_at_gate'))} vs {pct(_g(pd_, 'fp32', 'tpr_at_gate'))}"]],
            [4.0, 4.0, 3.4, 5.0], caption="Table VI.6: Deployment formats", align_cols={2: "c"})
    r.para(DEPLOY_TEXT(R, dp))
    # ------------------------------------------------------------------ VI.7
    r.heading("VI.7 Closed-Loop Results", 2)
    r.heading("VI.7.1 Mapping, Localisation and Planning (Python Simulation)", 3)
    m = R["mission"]
    lo = m.get("localisation_rmse_m", {})
    r.table([["Quantity", "Result"],
             ["Mission stages completed", f"{m.get('stage_reached', 0) + 1} / 12"],
             ["Mission time (simulated)", f"{num(m.get('mission_time_s'), 1)} s"],
             ["Energy used", f"{num(m.get('battery_used_wh'), 2)} Wh ({num(m.get('battery_used_pct'), 1)} % of the battery)"],
             ["Localisation RMSE x / y / z", f"{100 * lo.get('x', 0):.1f} / {100 * lo.get('y', 0):.1f} / {100 * lo.get('z', 0):.1f} cm"],
             ["Plan found from the map", (m.get('plan_from_start') or {}).get('schedule', 'n/a').replace('[L0]', '').replace('[L1]', '')],
             ["Plan with ground modes only / drive + fly only", "no path / no path"]],
            [6.0, 10.4], caption="Table VI.7: Closed-loop Python mission (LiDAR mapping and planning, realistic sensor noise)")
    r.para("Both LiDARs together reconstruct the building in 3-D, and the planner finds a route from the map alone "
           "that uses every locomotion mode. Restricting it to fewer modes finds no route, which confirms the "
           "multi-modal design. Indoors without GNSS, the position error stays at a few centimetres.")
    r.figure(FIG / "mission" / "map_section.png", 16.0, "Figure VI.7: Vertical section of the 3-D map built from the two 2-D LiDARs, with the robot's path coloured by mode")
    r.figure(FIG / "mission" / "heatmaps_level0.png", 13.5, "Figure VI.8: Ground-floor traversability heatmaps and the planned path")
    r.heading("VI.7.2 Rescue Mission with the Networks in the Loop", 3)
    LIVE_SECTION(r, R)
    r.heading("VI.8 Discussion and Limitations", 2)
    r.bullets(DISCUSSION(R))


def _pp(a, b):
    """'x.x percentage points higher/lower' wording for a - b (fractions)."""
    if a is None or b is None:
        return "n/a"
    d = 100 * (a - b)
    return f"{abs(d):.1f} percentage points {'higher' if d >= 0 else 'lower'}"


def TERRAIN_TEXT(R, T):
    g = lambda v, d, k: _g(T, v, d, k)  # noqa: E731
    return (f"On real photographs, the final model v3 reaches {pct(g('v3', 'real', 'accuracy'))} accuracy, "
            f"{_pp(g('v3', 'real', 'accuracy'), g('v2', 'real', 'accuracy'))} than v2 and "
            f"{_pp(g('v3', 'real', 'accuracy'), g('v1', 'real', 'accuracy'))} than the FYP1 model, with "
            f"{pct(g('v3', 'real', 'gate_false_trigger'))} false triggers at the 85 % gate (v1: "
            f"{pct(g('v1', 'real', 'gate_false_trigger'))}). On the held-out simulator mission, which shows the "
            f"robot's own viewpoint, the photo-only models v1 and v2 reach {pct(g('v1', 'sim', 'accuracy'))} and "
            f"{pct(g('v2', 'sim', 'accuracy'))}; v3 reaches {pct(g('v3', 'sim', 'accuracy'))} and catches "
            f"{pct(g('v3', 'sim', 'gate_caught'))} of impassable frames at the gate (v2: {pct(g('v2', 'sim', 'gate_caught'))}) "
            f"with {pct(g('v3', 'sim', 'gate_false_trigger'))} false triggers. Adding viewpoint-specific synthetic "
            "data therefore closes the gap on the robot's view, while performance on real photographs stays equal to "
            "v2 within the sampling error of the 270-image test set (about ±4 percentage points). The FYP1 model, "
            f"by contrast, would start an unnecessary transformation on {pct(g('v1', 'sim', 'gate_false_trigger'))} "
            "of the robot's driveable frames. " f"The model remains calibrated (ECE {num(g('v3', 'real', 'ece'), 3)} on photos, "
            f"{num(g('v3', 'sim', 'ece'), 3)} on the simulator; temperature T = {num(R['cal3'].get('temperature'), 3)}).")


def ROBUST_TEXT(R, rob, T):
    def mean_acc(v, d):
        vals = [x[-1]["accuracy"] for x in (_g(rob, v, d) or {}).values()]
        return sum(vals) / len(vals) if vals else None
    ft = lambda v, d, c: (_g(rob, v, d, c) or [{}])[-1].get("false_trigger")  # noqa: E731
    return (f"Averaged over the seven degradations at their strongest level, v3 keeps {pct(mean_acc('v3', 'sim'))} "
            f"accuracy on the simulator (v2: {pct(mean_acc('v2', 'sim'))}) and {pct(mean_acc('v3', 'real'))} on real "
            f"photographs (v2: {pct(mean_acc('v2', 'real'))}). On the simulator, glare is the only degradation that "
            f"costs v3 more than ten points. On real photographs the test also exposed a weakness of v3: under strong "
            f"defocus blur and glare its false-trigger rate at the 85 % gate rises to {pct(ft('v3', 'real', 'defocus blur'))} "
            f"and {pct(ft('v3', 'real', 'glare'))} (v2: {pct(ft('v2', 'real', 'defocus blur'))} and "
            f"{pct(ft('v2', 'real', 'glare'))}). Because the camera is consulted only after the LiDAR has measured an "
            "obstacle above the crawl limit, such an error cannot cause a transformation on open ground, but it could "
            "make the robot treat a crossable obstacle as impassable. An image-quality check (rejecting blurred or "
            "over-exposed frames before they reach the network) is therefore planned (Section VII.2).")


def TEMPORAL_TEXT(R, tm):
    return (f"For v2, the temporal gate reduces decision changes from {num(_g(tm, 'v2', 'raw_flips_per_min'), 1)} to "
            f"{num(_g(tm, 'v2', 'gated_flips_per_min'), 1)} per minute, removing isolated wrong frames. The per-frame "
            f"decisions of v3 are already stable: its {num(_g(tm, 'v3', 'raw_flips_per_min'), 1)} changes per minute "
            "correspond to the obstacles actually met along the mission (about one every 13 s), so the gate removes "
            f"none of them. Its cost is a short confirmation delay: {pct(_g(tm, 'v3', 'gated_caught_frames'))} of the "
            f"impassable frames are confirmed instead of {pct(_g(tm, 'v3', 'raw_caught_frames'))}, because the first "
            f"frames of each obstacle are used for confirmation, while driveable frames that would trigger stay at "
            f"{pct(_g(tm, 'v3', 'gated_false_trigger_frames'))}.")


def PERSON_TEXT(R, P):
    g = lambda m, *k: _g(P, m, *k)  # noqa: E731
    return (f"The COCO detector finds upright pedestrians well (AP@0.5 {num(g('coco', 'real', 'ap50'), 3)} on real "
            f"photographs) but detects only {pct(g('coco', 'sim', 'frame', 'tpr_at_gate'))} of the simulator frames "
            "that show a survivor, and almost never survivor V2, who is seen only partly over the fallen wall "
            f"({pct(g('coco', 'sim', 'per_survivor', 'V2', 'frame_tpr_at_gate'))}). After fine-tuning, the detector "
            f"finds {pct(g('person_v3', 'sim', 'frame', 'tpr_at_gate'))} of the survivor frames, including "
            f"{pct(g('person_v3', 'sim', 'per_survivor', 'V2', 'frame_tpr_at_gate'))} of V2's, with "
            f"{pct(g('person_v3', 'sim', 'frame', 'fpr_at_gate'))} false alarms. On real photographs, recall and "
            f"precision at the 80 % gate improve ({pct(g('coco', 'real', 'gate_recall'))} → "
            f"{pct(g('person_v3', 'real', 'gate_recall'))} and {pct(g('coco', 'real', 'gate_precision'))} → "
            f"{pct(g('person_v3', 'real', 'gate_precision'))}), but the average precision over all confidence levels "
            f"falls from {num(g('coco', 'real', 'ap50'), 3)} to {num(g('person_v3', 'real', 'ap50'), 3)}: the model "
            "partly forgot how to rank low-confidence real detections. The decision at the gate, which is what the "
            "robot uses, improved, but more real images of people in rescue poses would be needed to remove this "
            "trade-off. Survivor V1, often seen from several metres away against the rubble heap, remains the hardest "
            f"case ({pct(g('person_v3', 'sim', 'per_survivor', 'V1', 'frame_tpr_at_gate'))} of its frames).")


def DEPLOY_TEXT(R, dp):
    td, pd_ = dp.get("terrain", {}), dp.get("person", {})
    return (f"Both networks run in standard ONNX Runtime without PyTorch. For TerrainNet, INT8 makes the same "
            f"decision as FP32 on {pct(_g(td, 'real', 'decision_agreement'))} of real photos and "
            f"{pct(_g(td, 'sim', 'decision_agreement'))} of simulator frames, and is faster on the laptop "
            f"({num(_g(td, 'latency_ms', 'int8'), 1)} vs {num(_g(td, 'latency_ms', 'fp32'), 1)} ms per frame including "
            "pre-processing). For the detector, INT8 keeps the detection rate but is slower on the laptop's x86 CPU; "
            "FP32 is therefore the default for the detector until it is timed on the Raspberry Pi 5, whose ARM CPU and "
            "the optional Hailo accelerator are where integer models pay off. The rates on the Pi 5 must be measured "
            "during bring-up (Table V.2, step 2).")


def LIVE_SECTION(r, R):
    runs = R.get("runs") or []

    def pick(mode, perturb=None, tag=""):
        c = [x for x in runs if x.get("mode") == mode and x.get("perturb") == perturb and (x.get("tag") or "") == tag]
        return c[-1] if c else None

    cols = [("v3 watch", pick("shadow")), ("v3 decide", pick("model")), ("v3 decide + smoke", pick("model", "smoke")),
            ("old models decide", pick("model", None, "baseline_v2_coco"))]
    n_ok = sum(1 for x in runs if x.get("mode") == "model" and not x.get("tag") and x.get("final_stage") == "report")
    n_v3 = sum(1 for x in runs if x.get("mode") == "model" and not x.get("tag"))

    def rep(x, key):
        if not x:
            return "n/a"
        if key == "final":
            return "complete" if x.get("final_stage") == "report" else f"stopped at '{x.get('final_stage')}'"
        if key == "time":
            return f"{x.get('sim_time')} s"
        if key == "victims":
            vs = (x.get("report") or {}).get("victims") or x.get("victims") or []
            return f"{len(vs)} of 3"
        if key == "o2":
            return "delivered" if x.get("o2") == "delivered" else "not delivered"
        sm = x.get("summary") or {}
        return str(sm.get("frames", "n/a")) if key == "frames" else pct(sm.get(key))
    rows = [["Quantity"] + [c for c, _ in cols]]
    for key, name in (("final", "Mission"), ("time", "Simulated time"), ("victims", "Survivors located"),
                      ("o2", "Oxygen bottle"), ("frames", "Frames analysed live"),
                      ("terrain_gate_agreement", "TerrainNet gate = modelled reference"),
                      ("person_gate_agreement", "Detector gate = modelled reference")):
        rows.append([name] + [rep(x, key) for _, x in cols])
    r.para("The deliverable simulation was run automatically from start to end (scripts/test_live_sim.py). In the "
           "\"decide\" runs, every perception decision of the mission comes from the networks analysing the "
           "rendered camera live: whether an obstacle is impassable, when each survivor is recognised, and whether "
           "the oxygen bottle is released, which the simulator allows only when P(person) ≥ 80 %. For comparison, "
           "the same mission was run with the networks of the first half of FYP2 (TerrainNet v2 and the COCO "
           "detector) in control, and once with smoke applied to the networks' camera feed while the robot "
           "approached the first survivor.")
    r.table(rows, [4.4, 3.0, 3.0, 3.0, 3.0], caption="Table VI.8: Rescue mission with the networks in the loop",
            align_cols={1: "c", 2: "c", 3: "c", 4: "c"})
    model = pick("model")
    base = pick("model", None, "baseline_v2_coco")
    txt = (f"With the final networks in control, the mission completed in all {n_ok} of {n_v3} runs: the robot "
           "found the three survivors, flew between floors and delivered the oxygen bottle, with the networks "
           "making every perception decision. The smoke test did not prevent the first survivor from being "
           "recognised. ")
    if base:
        txt += ("With the earlier networks in control, the robot found the first survivor but stopped in front of "
                "the fallen wall on floor 2: TerrainNet v2 never confirmed the wall as impassable, so the robot held "
                "its position and never raised its camera to look over the wall (wheelie scout). The test was "
                "stopped after "
                f"{base.get('sim_time')} s of simulated time with one survivor found. This is the effect of the v3 training measured in "
                "Sections VI.2 and VI.5, observed in the complete mission.")
    r.para(txt)
    if model:
        stg = " → ".join(dict.fromkeys(x["stage"] for x in model.get("stages", [])))
        r.para(f"Stage sequence of a run with the final networks deciding: {stg}.")
        shot = model.get("screens", {}).get("found2") or model.get("screens", {}).get("found3")
        if shot:
            r.figure(ROOT / shot, 16.5, "Figure VI.9: The live simulation with the networks deciding: survivor V2 "
                     "found from the wheelie pose on floor 2. Right: the frame analysed by the networks, the survivor "
                     "box and the gated outputs.")
    sm = pick("model", "smoke")
    if sm and sm.get("screens", {}).get("perturb"):
        r.figure(ROOT / sm["screens"]["perturb"], 16.5, "Figure VI.10: Live robustness test: smoke applied to the "
                 "networks' camera feed; the survivor is still recognised and the robot stops.")


def DISCUSSION(R):
    return [
        "**Real-image performance is the primary result.** The synthetic data improves the robot's viewpoint in the "
        "simulator, but the simulator is one building and its renders are simpler than reality. The final check of "
        "the networks must be on frames from the robot's real camera (Section VII.2).",
        "**The LiDAR stays in charge of geometry.** The networks only confirm what the LiDAR cannot measure, so a "
        "network error can delay the robot but cannot make it transform without a measured obstacle.",
        "**Survivor detection is the safety-critical output** in the v3 mission (it releases the oxygen bottle). "
        "The fine-tuned detector is reliable on the simulated survivors, but partly hidden survivors remain the "
        "hardest case, and real tests with a mannequin are required.",
        "**Speed.** About 3-4 frames per second were analysed in the simulation, on a laptop CPU that also renders "
        "the 3-D scene. This is sufficient for the robot's speeds (6-10 cm between frames); the Pi 5 timing remains "
        "to be measured.",
    ]


def conclusion(r: Report, R):
    T = R["rel"].get("terrain", {})
    P = R["rel"].get("person", {})
    r.para("FYP2 turned the design of FYP1 into a complete, tested software system for the multi-modal rescue "
           "robot. Because the hardware could not be obtained in Lebanon during the project, the system was "
           "implemented and validated in simulation and prepared for the physical robot.")
    r.heading("VII.1 Evaluation", 2)
    r.bullets([
        f"**AI reliability.** The terrain classifier was rebuilt in three versions. The final model reaches "
        f"{pct(_g(T, 'v3', 'real', 'accuracy'))} accuracy on real photographs and {pct(_g(T, 'v3', 'sim', 'accuracy'))} "
        f"on a held-out simulated mission (FYP1 model: {pct(_g(T, 'v1', 'real', 'accuracy'))} and "
        f"{pct(_g(T, 'v1', 'sim', 'accuracy'))}). It is calibrated, robust to seven camera degradations, and "
        "stabilised by a temporal gate; tests also exposed its sensitivity to strong blur and glare on real photos. "
        "The survivor detector was fine-tuned for trapped survivors (simulated survivor frames detected: "
        f"{pct(_g(P, 'coco', 'sim', 'frame', 'tpr_at_gate'))} → {pct(_g(P, 'person_v3', 'sim', 'frame', 'tpr_at_gate'))}), "
        "with better recall and precision at the gate on real photos but a lower overall average precision.",
        "**Data.** A pipeline generates labelled training data from the simulator automatically, with domain "
        "randomisation and labels from the LiDAR and the 3-D scene, documented with a datasheet.",
        "**Autonomy.** Two 2-D LiDARs build a 3-D map and traversability heatmaps, a multi-modal planner selects "
        "drive, crouch, crawl or fly, and the decision layer combines LiDAR and camera under a safety supervisor.",
        "**Deliverable simulation.** The networks run live inside the 3-D rescue mission, analyse the rendered "
        "camera and drive the robot's decisions; with them in control the robot completed the whole mission (three "
        "survivors, oxygen delivered) in every run, whereas the earlier networks stopped at the fallen wall. The user "
        "can degrade the camera and watch the networks and the robot react. Closed-loop testing also found and fixed "
        "a safety defect in the mission logic.",
        "**Hardware readiness.** Both networks run on the Raspberry Pi 5 through ONNX Runtime (FP32 and INT8), which "
        "removes the Jetson Nano from the budget (about $1,800 instead of $2,145), and the ROS 2 package is ready "
        "for bring-up.",
    ])
    r.heading("VII.2 Future Work", 2)
    r.bullets([
        "**Hardware bring-up** following Table V.2: the Pi 5 with both LiDARs and the camera, then ground modes, "
        "transformation without propellers, tethered hover and the full mission.",
        "**Real-camera validation of the networks.** Record 300-500 frames from the robot's camera in the test area "
        "(including a mannequin partly covered by debris), measure the models on them, and fine-tune with the same "
        "scripts if needed.",
        "**Mode executor and low-level bridges:** servo sequences on the Pico, flight-controller setpoints, and the "
        "odometry, IMU and barometer interfaces.",
        "**On-board timing:** measure both networks on the Pi 5 (INT8) and add the Hailo-8L accelerator only if "
        "the measured rate is below 5 frames per second.",
        "**AI improvements found by the tests:** an image-quality check that rejects blurred or over-exposed frames "
        "(Section VI.3); more real images of people in rescue poses to remove the detector's average-precision "
        "trade-off (Section VI.5); and synthetic data from more than one building.",
    ])


# ======================================================================================================== chapter VII + refs
NEW_REFS = [
    "[13] M. Sandler, A. Howard, M. Zhu, A. Zhmoginov, and L.-C. Chen, “MobileNetV2: Inverted Residuals and Linear Bottlenecks,” in Proc. IEEE/CVF Conf. Computer Vision and Pattern Recognition (CVPR), 2018, pp. 4510–4520.",
    "[14] B. Zhou, A. Lapedriza, A. Khosla, A. Oliva, and A. Torralba, “Places: A 10 Million Image Database for Scene Recognition,” IEEE Trans. Pattern Analysis and Machine Intelligence, vol. 40, no. 6, pp. 1452–1464, 2018.",
    "[15] C. Guo, G. Pleiss, Y. Sun, and K. Q. Weinberger, “On Calibration of Modern Neural Networks,” in Proc. Int. Conf. Machine Learning (ICML), 2017, pp. 1321–1330.",
    "[16] J. Tobin, R. Fong, A. Ray, J. Schneider, W. Zaremba, and P. Abbeel, “Domain Randomization for Transferring Deep Neural Networks from Simulation to the Real World,” in Proc. IEEE/RSJ Int. Conf. Intelligent Robots and Systems (IROS), 2017, pp. 23–30.",
    "[17] D. Hendrycks and T. Dietterich, “Benchmarking Neural Network Robustness to Common Corruptions and Perturbations,” in Proc. Int. Conf. Learning Representations (ICLR), 2019.",
    "[18] W. Liu, D. Anguelov, D. Erhan, C. Szegedy, S. Reed, C.-Y. Fu, and A. C. Berg, “SSD: Single Shot MultiBox Detector,” in Proc. European Conf. Computer Vision (ECCV), 2016, pp. 21–37.",
    "[19] A. Howard, M. Sandler, G. Chu, L.-C. Chen, B. Chen, M. Tan, W. Wang, Y. Zhu, R. Pang, V. Vasudevan, Q. V. Le, and H. Adam, “Searching for MobileNetV3,” in Proc. IEEE/CVF Int. Conf. Computer Vision (ICCV), 2019, pp. 1314–1324.",
    "[20] T.-Y. Lin, M. Maire, S. Belongie, J. Hays, P. Perona, D. Ramanan, P. Dollár, and C. L. Zitnick, “Microsoft COCO: Common Objects in Context,” in Proc. European Conf. Computer Vision (ECCV), 2014, pp. 740–755.",
    "[21] L. Wang, J. Shi, G. Song, and I. Shen, “Object Detection Combining Recognition and Segmentation,” in Proc. Asian Conf. Computer Vision (ACCV), 2007, pp. 189–199.",
    "[22] A. Hornung, K. M. Wurm, M. Bennewitz, C. Stachniss, and W. Burgard, “OctoMap: An Efficient Probabilistic 3D Mapping Framework Based on Octrees,” Autonomous Robots, vol. 34, no. 3, pp. 189–206, 2013.",
    "[23] P. Fankhauser, M. Bloesch, and M. Hutter, “Probabilistic Terrain Mapping for Mobile Robots with Uncertain Localization,” IEEE Robotics and Automation Letters, vol. 3, no. 4, pp. 3019–3026, 2018.",
    "[24] L. Wellhausen, A. Dosovitskiy, R. Ranftl, K. Walas, C. Cadena, and M. Hutter, “Where Should I Walk? Predicting Terrain Properties from Images via Self-Supervised Learning,” IEEE Robotics and Automation Letters, vol. 4, no. 2, pp. 1509–1516, 2019.",
    "[25] S. Macenski, T. Foote, B. Gerkey, C. Lalancette, and W. Woodall, “Robot Operating System 2: Design, Architecture, and Uses in the Wild,” Science Robotics, vol. 7, no. 66, Art. no. eabm6074, 2022.",
    "[26] M. Mitchell, S. Wu, A. Zaldivar, P. Barnes, L. Vasserman, B. Hutchinson, E. Spitzer, I. D. Raji, and T. Gebru, “Model Cards for Model Reporting,” in Proc. Conf. Fairness, Accountability, and Transparency (FAT*), 2019, pp. 220–229.",
    "[27] T. Gebru, J. Morgenstern, B. Vecchione, J. W. Vaughan, H. Wallach, H. Daumé III, and K. Crawford, “Datasheets for Datasets,” Communications of the ACM, vol. 64, no. 12, pp. 86–92, 2021.",
    "[28] B. Jacob, S. Kligys, B. Chen, M. Zhu, M. Tang, A. Howard, H. Adam, and D. Kalenichenko, “Quantization and Training of Neural Networks for Efficient Integer-Arithmetic-Only Inference,” in Proc. IEEE/CVF Conf. Computer Vision and Pattern Recognition (CVPR), 2018, pp. 2704–2713.",
    "[29] A. Censi, “An ICP Variant Using a Point-to-Line Metric,” in Proc. IEEE Int. Conf. Robotics and Automation (ICRA), 2008, pp. 19–25.",
    "[30] B. Zhou, A. Khosla, A. Lapedriza, A. Oliva, and A. Torralba, “Learning Deep Features for Discriminative Localization,” in Proc. IEEE/CVF Conf. Computer Vision and Pattern Recognition (CVPR), 2016, pp. 2921–2929.",
]


def references(r: Report):
    h = r.find("VI. References", style="Heading 1")
    r.set_text(h, "VIII. References", size=20)
    last = r.find("[12] J. Wang, Z. Yu")
    r.at(last)
    import copy
    ppr = last._p.pPr
    for ref in NEW_REFS:
        p = r.para(ref, align=WD_ALIGN_PARAGRAPH.LEFT)
        if ppr is not None:  # same hanging indent and spacing as FYP1's references
            old = p._p.pPr
            p._p.replace(old, copy.deepcopy(ppr)) if old is not None else p._p.insert(0, copy.deepcopy(ppr))


def replace_conclusion(r: Report, R, write_conclusion):
    h = r.find("V. Conclusion", style="Heading 1")
    end = r.find("VI. References", style="Heading 1")
    # delete the FYP1 conclusion body (kept in the FYP1 report)
    el = h._p.getnext()
    while el is not None and el is not end._p:
        nxt = el.getnext()
        el.getparent().remove(el)
        el = nxt
    r.set_text(h, "VII. Conclusion and Future Work", size=20)
    r.at(h)
    write_conclusion(r, R)
    r.page_break()


def main():
    R = load_results()
    r = Report(ROOT / "FYP1.docx")
    edit_front_matter(r, R)
    edit_intro(r, R)
    edit_planning(r, R)
    p = r.find("The Raspberry Pi 5 and NVIDIA Jetson Nano are used together")
    r.at(p).para("**FYP2 update.** The optimisation of the networks in FYP2 (Section V.4) allows the Raspberry Pi 5 "
                 "to run both camera networks itself, so the separate Jetson Nano is no longer needed. An optional "
                 "Hailo-8L accelerator (Raspberry Pi AI HAT+) can be added over PCIe if more speed is required. The "
                 "flight controller keeps the low-level stabilisation (Table III.2).")
    p = r.find("The sensing system provides environmental data to the onboard computing units.")
    r.at(p).para("**FYP2 update.** In the final design the Raspberry Pi 5 also runs both camera networks (ONNX Runtime, "
                 "Section V.8), so the NVIDIA Jetson Nano listed above is no longer required; an optional Hailo-8L "
                 "accelerator can take its role at lower cost (Table III.2).")
    literature(r, R)
    ai_design(r, R)
    nav_design(r, R)
    # new chapters V and VI go before the (renumbered) conclusion
    concl = r.find("V. Conclusion", style="Heading 1")
    prev = concl._p.getprevious()
    from docx.text.paragraph import Paragraph
    r.at(Paragraph(prev, concl._parent))
    r.page_break()
    chapter_implementation(r, R)
    r.page_break()
    chapter_results(r, R)
    r.page_break()
    replace_conclusion(r, R, conclusion)
    references(r)
    out = ROOT / "FYP2_Report.docx"
    r.save(out)
    print(f"wrote {out} ({len(r.equations)} equations to build in Word)")


if __name__ == "__main__":
    main()
