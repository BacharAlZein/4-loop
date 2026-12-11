# AI models: TerrainNet v2 and the person detector

The sim's AI panel shows two networks: **"MOBILENETV2 · P(IMPASSABLE)", FYP1 MODEL, GATE 85 %** and
**"PERSON DETECTOR · P(PERSON)", FYP2 ADDITION, GATE 80 %**, both labelled "MODELLED OUTPUTS · STAND-IN FOR THE NETS".
This document describes the real networks that replace those stand-ins, what was upgraded from the FYP1 model and
why, and the measured results.

- [1. TerrainNet: what was upgraded and why](#1-terrainnet-what-was-upgraded-and-why)
- [2. Dataset v2](#2-dataset-v2)
- [3. Training v2](#3-training-v2)
- [4. Calibration and the 85 % gate](#4-calibration-and-the-85--gate)
- [5. Results: v1 vs. v2](#5-results-v1-vs-v2)
- [6. Temporal gating and dual confirmation](#6-temporal-gating-and-dual-confirmation)
- [7. Person detector](#7-person-detector)
- [8. Deployment on the Jetson Nano](#8-deployment-on-the-jetson-nano)
- [9. Limitations and next steps](#9-limitations-and-next-steps)

## 1. TerrainNet: what was upgraded and why

The network architecture is **unchanged**: ImageNet-pretrained MobileNetV2, depthwise-separable convolutions, inverted
residuals, and a 2-class softmax head (report Eqs. 1–9). Inference cost is identical to FYP1. The report's
mathematics, the cost-ratio argument (≈ 12.5 % of a standard CNN) and the sim's P(impassable) gauge therefore stay
valid. What changed is everything around the network:

| Problem with v1 (FYP1) | Evidence | v2 change |
|---|---|---|
| Trained only on **outdoor** scenes (roads, lawns, cliffs, canyons); the sim's mission is **inside a collapsed building** | v1 scores **44 %** (below chance) on corridors, lobbies, garages, ruins and debris | added 7 indoor/street driveable and 3 rubble impassable Places365 categories |
| lr = 0.01 with Adam is too high | v1 validation accuracy swings 0.91 → 0.70 → 0.89 between epochs | AdamW, head 1e-3, backbone 1e-4, cosine schedule, early stopping |
| Whole backbone frozen | scene layout (walls, piles, corridors) lives in the last blocks, which are ImageNet-tuned | last 4 inverted-residual blocks fine-tuned (1.53 M trainable / 2.23 M) |
| No augmentation for the robot's view | dust, low light and body pitch are not in the data | RandomResizedCrop, ±8° rotation, colour jitter, greyscale, Gaussian blur |
| Softmax used as a probability without checking | an 85 % gate means nothing unless 85 % is honest | label smoothing 0.05 + temperature-scaling calibration + reliability diagram |
| One frame decides | a single dusty frame can trigger a transformation | temporal gate, and the LiDAR must confirm (§6) |

## 2. Dataset v2

Public Places365 validation split (100 images per category, no account needed), built by `src/prepare_dataset.py`.

| Class | v1 categories (kept) | v2 additions | Images |
|---|---|---|---|
| driveable (0) | highway, desert_road, field_road, forest_road, driveway, parking_lot, crosswalk, lawn, pasture | alley, street, corridor, lobby, elevator_lobby, garage/indoor, parking_garage/indoor | 1 600 |
| impassable (1) | staircase, escalator, building_facade, canyon, cliff, trench, construction_site, moat/water | ruin, junkyard, landfill | 1 100 |

Split 80 / 10 / 10 (2 160 / 270 / 270). **Every v1 image keeps its v1 split**, and only the new categories are split
fresh (stratified per category). No v1 training image can therefore appear in the v2 test set, which makes the
v1-vs-v2 comparison below leak-free.

## 3. Training v2

`src/train.py` (CPU, ~72 s per epoch on the development laptop; a Colab GPU is much faster).

| Setting | v1 | v2 |
|---|---|---|
| optimiser | Adam, lr 0.01 | AdamW, head 1e-3, last 4 blocks 1e-4, weight decay 1e-4 |
| schedule | constant | cosine annealing, 15 epochs max, early stop (patience 5, on val loss) |
| loss | cross-entropy | class-weighted cross-entropy (0.84 / 1.23), label smoothing 0.05 |
| dropout | 0.2 | 0.3 |
| model selection | best val accuracy | lowest val loss (also tracks calibration) |

It stopped at epoch 14; the best epoch was 9 (val acc 0.893, val loss 0.251). Curves:
`outputs/terrain_v2/plots/accuracy_curve.png`.

## 4. Calibration and the 85 % gate

Temperature scaling (Guo et al., ICML 2017) fits one scalar *T* on the validation set:

```
p = softmax(z / T)        T* = argmin_T  NLL_val(T)
```

Fitted **T = 1.058**: label smoothing had already left v2 almost calibrated. Test ECE is 0.049 raw and 0.050 after
scaling; with 270 test images that difference is noise. In the reliability diagram the bins between 0.6 and 0.8 hold only a handful of images each, so their dips are sampling noise; above 0.8, the region the gate uses, accuracy tracks confidence closely. *T* is baked into the exported ONNX graph (output
`p_calibrated`), so the robot reads a calibrated probability directly. Reliability diagram:
`outputs/terrain_v2/plots/reliability_diagram.png`.

**Gate operating points** (test set, calibrated):

| Gate | Impassable scenes caught | Driveable scenes falsely triggered | Precision |
|---|---|---|---|
| 0.50 | 81.8 % | 10.6 % | 84.1 % |
| 0.70 | 71.8 % | 4.4 % | 91.9 % |
| 0.80 | 68.2 % | 2.5 % | 94.9 % |
| **0.85** (sim / report) | **64.5 %** | **2.5 %** | **94.7 %** |
| 0.90 | 60.0 % | 2.5 % | 94.3 % |
| 0.95 | 47.3 % | 1.9 % | 94.5 % |

The 85 % gate is the right choice for this robot: it keeps false transformations at 2.5 % per independent frame,
and a "missed" impassable frame only means the robot waits. The obstacle stays in view as the robot approaches at
0.3 m/s, so the confidence keeps rising (see `outputs/mission/timeline.png`).

## 5. Results: v1 vs. v2

Same v2 test set (270 images), from `outputs/terrain_v2/metrics/test_metrics.json`.

| Metric | v1 (FYP1) | **v2** |
|---|---|---|
| accuracy, all test scenes | 71.5 % | **86.3 %** |
| accuracy, new indoor / rubble scenes (n = 100) | 44.0 % | **87.0 %** |
| accuracy, original v1 scenes (n = 170) | 87.6 % | 85.9 % |
| ROC-AUC | 0.798 | **0.939** |
| F1 driveable / impassable | 0.730 / 0.698 | **0.885 / 0.829** |
| **false transformations at the 85 % gate** (driveable scenes) | **25.0 %** | **2.5 %** |
| impassable caught at the 85 % gate | 67.3 % | 64.5 % |
| CPU latency (ONNX Runtime, laptop) | 2.3 ms | 2.1 ms |

v2 confusion matrix (rows actual, columns predicted): driveable [143, 17], impassable [20, 90].

The headline for the report: on the scenes the rescue mission actually contains, v1 was worse than a coin flip and
would have started an unnecessary transformation on one driveable frame in four. v2 cuts that to one in forty with
the same network and the same inference cost. On v1's own outdoor scenes v2 is 1.7 points lower (3 images), which is
within noise for 170 images.

## 6. Temporal gating and dual confirmation

`morphobot/decision/temporal.py`, used for both networks:

```
p_ema(k) = α p(k) + (1 − α) p_ema(k−1)          α = 0.35
latched  ⇔ p_ema ≥ gate for N = 4 consecutive frames
released ⇔ p_ema < gate − 0.10                   (hysteresis)
```

At 15 FPS this adds about 0.27 s of latency, against about 2 s for the robot to cover its 0.85 m stop distance at
0.3 m/s.

**Dual confirmation**: the decision tree only asks the camera after the front LiDAR has measured an obstacle taller
than 12 cm (`decision/rules.py`), and the safety supervisor checks both again before take-off. A false "impassable"
frame on flat ground therefore cannot start a transformation, whatever its confidence.

## 7. Person detector

| | Development PC / simulator | Jetson Nano (deployment) |
|---|---|---|
| network | torchvision `ssdlite320_mobilenet_v3_large`, COCO weights | jetson-inference `detectNet("ssd-mobilenet-v2")`, COCO, TensorRT |
| output | max score of class "person" → P(person); box → bearing | same |
| gate | 0.80, temporally confirmed (sim: "FYP2 ADDITION · GATE 80 %") | same |
| latency | 42.6 ms on CPU (23 FPS) | measure on the board |

No training is needed: COCO's "person" class transfers directly, which is the same transfer-learning argument as
report IV.1.2. Smoke test on 40 driveable-class test images (streets, driveways, alleys): 9 fired at ≥ 80 %
(`outputs/person_detector/smoke_test.txt`). These have not been hand-checked yet; open the listed files and confirm
that each contains a person before quoting a precision figure. ONNX export of the detection graph (NMS) fails with the current
torch.onnx exporter (`export_log.txt`); this does not matter for deployment, because the Jetson path uses
jetson-inference's own TensorRT model.

**Validating on victims:** COCO persons are mostly upright and unoccluded. A victim lying under debris is a harder,
different distribution. Before field tests, evaluate on a small labelled set of partially occluded lying persons
(staged with team members and dust/rubble props) and lower the gate if recall is poor; the temporal confirmation
keeps false alarms in check.

## 8. Deployment on the Jetson Nano

```bash
# on the Jetson (JetPack 4.6, TensorRT 8)
/usr/src/tensorrt/bin/trtexec --onnx=terrain_model.onnx --fp16 --saveEngine=terrain_model.engine
# ONNX Runtime with the TensorRT provider picks the engine up; or load it directly with the TensorRT Python API.
# person detector: build jetson-inference from source, then
#   python3 -c "import jetson_inference; jetson_inference.detectNet('ssd-mobilenet-v2')"
```

`morphobot/perception/terrain_net.py` chooses TensorRT → CUDA → CPU automatically. The FYP1 report's 15–30 FPS
target for MobileNetV2 on the Nano is consistent with published jetson-inference figures, but **it has not been
measured on our board yet**. Run `src/benchmark.py` on the Jetson and update this table.

## 9. Limitations and next steps

- **Scene-level labels.** Places365 images are whole scenes, not the robot's 30 cm-high viewpoint 1–2 m from an
  obstacle. Collect 300–500 frames from the robot's own camera in the test bay (with the robot's own exposure and
  dust) and fine-tune v2 on them.
- **Binary output.** The LiDAR decides between crouch and crawl, so the camera only needs to answer "tall and not
  passable?". A 3-class head (driveable / low obstacle / impassable) is a natural v3 once robot-view data exists.
- The ECE and gate numbers come from 270 test images; expect about ±3 % sampling error.
- **Live in the HTML sim** ([LIVE_SIM.md](LIVE_SIM.md)): on the sim's rendered frames, TerrainNet stays low on
  driveable ground, with no false triggers. But it reaches only about 0.35 at the rendered debris wall (stand-in
  0.96), and the detector does not recognise the low-poly victim (≤ 0.20). This is a gap between renders and
  photos, not a regression; with the hold fix, the robot waits safely instead of transforming.
