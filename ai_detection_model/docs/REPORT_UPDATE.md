# Report update: text for the FYP2 report

Drop-in sections that upgrade Chapter IV of the FYP1 report (*AI-Driven 3D-Printable Multi-Modal Robot for Autonomous
Terrestrial–Aerial Obstacle Avoidance*) to the FYP2 design shown in `morphobot-sim-v2.0.html`. Equation, figure and
table numbers continue from the FYP1 report (last: Equation 21, Figure 8, Table 6). Every number is produced by a
script in this repository; the source file is given in brackets so it can be re-checked.

**Suggested placement**

| New section | Insert after FYP1 section |
|---|---|
| IV.1.5 – IV.1.9 (upgraded AI model) | IV.1.4 Autonomous Transition Logic |
| IV.2.7 – IV.2.11 (LiDAR 3-D mapping, heatmaps, planning, decision, validation) | IV.2.6 Flight Control |
| Figure 6 replacement text | IV.1.4 |
| Table 3 / Table 5 rows | III.4 |

---

## IV.1.5 Limitations of the FYP1 Classifier

The FYP1 MobileNetV2 classifier was trained only on outdoor scenes (roads, lawns, canyons, cliffs). The FYP2 mission
takes place inside a collapsed building, a domain the model had never seen. On 100 held-out indoor and rubble images
(corridors, lobbies, garages, ruins, debris), the FYP1 model reached 44 % accuracy, below chance. At the 85 %
transformation threshold it falsely declared 25 % of driveable scenes impassable, which would have caused one
unnecessary transformation in every four frames. Its training curve also oscillated between 70 % and 91 % validation
accuracy, because the learning rate of 0.01 is too high for the Adam optimizer.
[`outputs/terrain_v2/metrics/test_metrics.json`]

## IV.1.6 Dataset Expansion and Fine-Tuning

The network architecture, its depthwise-separable cost (Equations 3–8) and the binary softmax output (Equation 9) are
kept unchanged, so the inference cost on the edge device is identical to FYP1. The dataset was extended with seven
indoor and street categories in the driveable class (alley, street, corridor, lobby, elevator lobby, indoor garage,
indoor parking garage) and three rubble categories in the impassable class (ruin, junkyard, landfill). This gives
1 600 driveable and 1 100 impassable images. Images of the FYP1 dataset keep their original split, so no FYP1
training image appears in the new test set.

Instead of freezing the whole backbone, the last four inverted-residual blocks, which encode high-level scene layout,
are fine-tuned with a learning rate ten times smaller than that of the classifier head:

**Equation 22 — Parameter-group learning rates**

  η_head = 10⁻³,  η_backbone = 10⁻⁴,  η(e) = η₀ · ½ (1 + cos(π e / E))

where *e* is the epoch and *E* = 15. The optimiser is AdamW (weight decay 10⁻⁴), with early stopping on validation
loss. The loss is a class-weighted cross-entropy with label smoothing ε = 0.05:

**Equation 23 — Label-smoothed, class-weighted cross-entropy**

  L = − Σᵢ w_{yᵢ} Σ_k q_{ik} log σ(z_i)_k,  q_{ik} = (1 − ε)·1[k = yᵢ] + ε/2

with class weights w = (0.84, 1.23) set by inverse class frequency. Training augmentation models the onboard camera in
a collapsed building: random resized crops (distance to the obstacle), ±8° rotation (body pitch while crawling),
colour jitter and greyscale (low light, dust), and Gaussian blur (dust haze).

## IV.1.7 Confidence Calibration

The transformation rule compares the network's confidence with 85 %. That rule only works if the confidence is
honest: among frames reported at 85 %, about 85 % should really be impassable. Temperature scaling fits one scalar
*T* on the validation set:

**Equation 24 — Calibrated softmax**

  σ_T(z)_i = e^{z_i / T} / Σ_{j=1}^{2} e^{z_j / T},  T* = argmin_T − Σ_{val} log σ_T(z)_{y}

**Equation 25 — Expected Calibration Error**

  ECE = Σ_{b=1}^{10} (|B_b| / n) · | acc(B_b) − conf(B_b) |

The fitted temperature is T = 1.06; label smoothing had already left the model nearly calibrated (test ECE 0.049).
*T* is embedded in the exported model, which outputs the calibrated probability directly.
[`outputs/terrain_v2/metrics/calibration.json`, Figure 10]

## IV.1.8 Results of the Upgraded Model

**Table 7 — FYP1 vs. upgraded classifier on the same test set (270 images)**

| Metric | FYP1 model | Upgraded model |
|---|---|---|
| Accuracy, all scenes | 71.5 % | 86.3 % |
| Accuracy, indoor and rubble scenes | 44.0 % | 87.0 % |
| Accuracy, FYP1 outdoor scenes | 87.6 % | 85.9 % |
| ROC-AUC | 0.798 | 0.939 |
| F1 (driveable / impassable) | 0.730 / 0.698 | 0.885 / 0.829 |
| False transformations at the 85 % threshold | 25.0 % | 2.5 % |
| Precision at the 85 % threshold | — | 94.7 % |
| Inference latency (CPU, ONNX Runtime) | 2.3 ms | 2.1 ms |

[`outputs/terrain_v2/metrics/test_metrics.json`, `outputs/benchmark.json`; Figures 9 and 11]

The upgraded model reduces unnecessary transformations tenfold at the same computational cost. It is slightly lower
on the original outdoor scenes (three images out of 170), which is within the sampling error of the test set.

## IV.1.9 Victim Detection and Temporal Confirmation

A second network, SSD-MobileNet (COCO-pretrained), detects people. Its "person" score is the frame-level probability
P(person). When the score exceeds 80 %, the robot stops, holds its position and reports the victim's location and
floor. No new training data is needed, because the COCO "person" class transfers directly. On the Jetson Nano this
network runs through NVIDIA's TensorRT-optimised jetson-inference library.

To stop a single noisy frame from triggering an action, both network outputs pass through a temporal filter:

**Equation 26 — Exponentially smoothed confidence**

  p̄(k) = α p(k) + (1 − α) p̄(k − 1),  α = 0.35

The decision is accepted only when p̄ stays above the threshold for four consecutive frames, and it is released only
when p̄ falls 0.10 below the threshold (hysteresis). At 15 frames per second this adds 0.27 s of latency.

**Updated transition logic (replaces the Figure 6 description).** The camera network no longer triggers the
transformation by itself. The front LiDAR must first measure an obstacle taller than the 12 cm crawl limit; only then
is the temporally confirmed P(impassable) compared with 85 %. Before the servos move, a safety supervisor verifies
that the robot is stationary, tilt is below 10°, the battery covers the flight plus a 20 % reserve, the propellers
clear the surroundings (top LiDAR), and an opening or enough clear space above is confirmed. Any failed check holds
the robot in ground mode and is logged.

---

## IV.2.7 Three-Dimensional Environment Reconstruction from Two 2-D LiDARs

The robot carries two 2-D LiDARs (YDLIDAR T-mini Plus, 360 samples per revolution, 10 Hz, 12 m). The top unit scans a
horizontal plane and the front unit, rolled by 90°, scans the vertical plane along the direction of travel. Each scan
measures a single plane. The third dimension is obtained by moving the planes, using only the robot's existing
degrees of freedom: driving forward (push-broom), pitching the chassis with the hip servos ("body nod", 0–10°),
turning in place at decision points (±40°), spinning 360° in hover, and climbing in UAV mode. Each beam endpoint is
transformed into the map frame with the estimated robot pose:

**Equation 27 — Scan assembly**

  p_map = T_map←base(t) · T_base←sensor · [ r cos θ,  r sin θ,  0 ]ᵀ

where *r* and *θ* are the measured range and beam angle. The points update a probabilistic occupancy grid of 5 cm
voxels:

**Equation 28 — Log-odds occupancy update**

  L(v) ← clamp( L(v) + l_hit ) for the voxel containing an endpoint,
  L(v) ← clamp( L(v) + l_miss ) for every voxel crossed by the beam,

with l_hit = 0.85, l_miss = −0.40. A voxel is occupied when L > 0.6 and free when L < −0.3. Indoors, where GNSS is
unavailable, the pose comes from an Extended Kalman Filter that fuses wheel or leg odometry with point-to-line scan
matching of the top LiDAR:

**Equation 29 — Point-to-line registration**

  (Δx, Δy, Δψ)* = argmin Σᵢ ( nᵢ · ( R(Δψ) pᵢ + Δt − qᵢ ) )²

where qᵢ is the closest point of the reference scan and nᵢ its surface normal. Height comes from LiDAR altimetry: the
lowest floor returns of the front scan on the ground, and its downward beam fused with the barometer in flight.

## IV.2.8 Multi-Level Traversability Heatmaps

Because a collapsed building has several floors, the voxel map is converted into a multi-level surface map: one 2.5-D
layer per floor, at the floor heights given by barometric floor counting (3.0 m per floor). For every 5 cm cell, the
ground height *h* and the overhead clearance *c* (distance from the ground to the first structure above) are extracted.
The following heatmap layers are then computed:

**Equation 30 — Step height over the wheel footprint F**

  Δh(x) = max_{x′∈F(x)} h(x′) − min_{x′∈F(x)} h(x′)

**Equation 31 — Slope and roughness**

  s(x) = arctan ‖∇h(x)‖,  ρ(x) = std_{x′∈W(x)} h(x′)

**Equation 32 — Traversability score**

  t(x) = 1 − ( w_s s/s_c + w_h Δh/Δh_c + w_ρ ρ/ρ_c ),  t = 0 if any ratio exceeds 1

with s_c = 20°, Δh_c = 5 cm, ρ_c = 4 cm and weights (0.3, 0.5, 0.2). Each locomotion mode is feasible in a cell when
its own limits hold:

| Mode | Step Δh | Clearance c | Other |
|---|---|---|---|
| Drive | ≤ 5 cm | ≥ 0.535 + 0.03 m | slope ≤ 20° |
| Crouch | ≤ 5 cm | ≥ 0.443 + 0.03 m | slope ≤ 20° |
| Crawl | ≤ 12 cm | ≥ 0.535 + 0.03 m | — |
| Fly | — | free air 0.35–1.05 m above the surface over the 1.19 × 1.23 m flight footprint | climbing needs an opening in the ceiling |

[Figures 12–13: `outputs/mission/heatmaps_level0.png`, `heatmaps_level1.png`]

## IV.2.9 Multi-Modal Path Planning

The path is computed by an A* search whose state is (floor, cell, mode). Moving within a mode costs energy
proportional to distance; changing mode costs the energy of the servo motion; climbing to the next floor is allowed
only through a detected opening:

**Equation 33 — Edge cost**

  C = d · P_m / v_m  (motion in mode m),  C = t_switch · P  (mode change),  C = Δz / v_z · P_fly  (climb)

The powers and speeds come from the robot's battery model (drive 90 J/m, crouch 125 J/m, crawl 3 170 J/m, fly
1 530 J/m). Following the drive-first policy of Section II.3, flight edges are weighted by a risk factor of 2, so the
robot flies only where flying at least halves the cost of the best ground option.

On the map built during the simulated mission, the planner finds: drive 4.5 m → crouch 0.9 m under the fallen beam →
drive 0.8 m → crawl 1.7 m over the blocks → drive 1.1 m → fly up through the ceiling opening → fly 4.9 m → land and
drive 0.5 m. The estimated energy is 19 kJ (5.2 Wh, 4.7 % of the battery). Restricting the planner to ground modes, or
to driving and flying only, yields no path. This shows that every locomotion mode of the robot is needed.
[`outputs/mission/summary.json`, Figure 14]

## IV.2.10 Updated Decision Logic and Mission State Machine

The reactive layer analyses each front-LiDAR profile for the nearest obstacle (height and distance), the lowest
overhead structure, ceiling openings and the free space above the obstacle. It selects a mode with the decision tree
of Table 8, using the temporally confirmed network outputs of Section IV.1.9.

**Table 8 — Mode decision rules**

| Condition (in priority order) | Action |
|---|---|
| P(person) ≥ 80 % | stop, hold, report victim |
| obstacle ≤ 5 cm, clearance ≥ 0.565 m | drive |
| obstacle ≤ 5 cm, 0.473 ≤ clearance < 0.565 m | crouch under |
| 5 cm < obstacle ≤ 12 cm | crawl (wheels locked, legged gait) |
| obstacle > 12 cm, P(impassable) ≥ 85 %, ceiling opening ≥ 1.19 m | transform and fly up |
| as above, clear space above obstacle ≥ 0.80 m | transform and fly over |
| as above, neither | wheelie to raise the camera and look over (scout) |

A twelve-stage mission state machine executes these decisions: street with GNSS, building entry, crouch, stand,
crawl, back to wheels, flight decision, transform and climb, landing on the upper floor, scout, victim detection, and
report. Before every mode change the robot stops and turns ±40° in place, so that the vertical front LiDAR scans the
obstacle in 3-D. Between decisions it follows the path with the heading law of Equations 16 and 18.

## IV.2.11 Simulation-Based Validation

The complete pipeline was validated in closed loop on the collapsed-building scenario of the project simulator. The
building geometry (151 elements) was exported from the simulator directly, and the LiDARs were mounted at their
design positions. All sensor readings carry realistic noise (1 cm range noise, 0.2° attitude noise, 2 % wheel-radius
error, 5 cm barometer noise), and all mapping and decisions use only the estimated pose. The camera networks are
represented by the simulator's modelled outputs, since no images are rendered.

**Table 9 — Closed-loop mission results** (seed 1)

| Quantity | Result |
|---|---|
| Mission stages completed | 12 / 12 (victim reported on floor 1) |
| Mission duration (simulated) | 128 s |
| Energy used | 5.7 Wh (5.1 % of the battery) |
| Localisation RMSE (x / y / z) | 7.2 / 6.7 / 0.9 cm |
| Final planar position error | 14 cm |
| Voxels observed | 26 % of the 17 × 7 × 6.6 m volume (1.6 M free, 50 k occupied) |
| Mapping cost | 3.8 ms per scan (laptop CPU) |
| Effect of body nodding on mapped drivable floor | 16.8 % vs. 13.0 % of the ground level without it |

[`outputs/mission/summary.json`, `outputs/mission_ablation_no_nod/summary.json`, Figures 15–16]

The reconstructed section of the building (Figure 15) recovers the fallen beam, the low blocks, the ceiling slab with
its opening, the upper floor, the sloped debris and the upper-floor wall, all from the two 2-D sensors.

## Figures to insert

| No. | Title | File |
|---|---|---|
| 9 | Training and validation curves of the upgraded MobileNetV2 | `outputs/terrain_v2/plots/accuracy_curve.png` |
| 10 | Reliability diagram before and after temperature scaling | `outputs/terrain_v2/plots/reliability_diagram.png` |
| 11 | Confusion matrices: FYP1 model and upgraded model on the same test set | `outputs/terrain_v2/plots/confusion_matrix_v1_on_v2_test.png`, `confusion_matrix.png` |
| 12 | Ground-floor heatmaps: elevation, clearance, step, roughness, traversability, mode map | `outputs/mission/heatmaps_level0.png` |
| 13 | Upper-floor heatmaps | `outputs/mission/heatmaps_level1.png` |
| 14 | Multi-modal path and mode schedule on both floors | `outputs/mission/plan.png` |
| 15 | Vertical section of the 3-D map built from two 2-D LiDARs, with the robot trajectory | `outputs/mission/map_section.png` |
| 16 | Mission timeline: stages, network confidences, mode, height, battery | `outputs/mission/timeline.png` |
| 17 | Reconstructed 3-D environment | `outputs/mission/map_3d.png` |

## Tables 3 and 5 additions (Tools / Technology)

| Tool / Component | Purpose |
|---|---|
| 2 × YDLIDAR T-mini Plus | top (horizontal) plane for walls and localisation; front (vertical) plane for terrain profile; together, 3-D mapping |
| SSD-MobileNet (COCO) | victim detection, P(person) ≥ 80 % |
| ONNX / TensorRT | deployment of both networks on the Jetson Nano |
| ydlidar_ros2_driver, tf2 | LiDAR drivers and sensor transforms in ROS 2 |
| NumPy / SciPy | voxel mapping, heatmaps, planning, ICP (`morphobot` package) |
