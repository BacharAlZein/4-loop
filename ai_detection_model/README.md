# Morphobot autonomy stack: FYP2

AI and autonomy software for the BAU multi-modal rescue morphobot (drive · crouch · crawl · wheelie · fly), developed
from the FYP1 report to the design of the project simulator (`morphobot-sim-v3.0.html`: five-storey collapsed
building, three trapped survivors, gas fire, oxygen delivery). Because the parts could not be obtained in Lebanon
during FYP2, the system was implemented and validated in simulation and prepared for the robot's hardware
(report §V.1).

- **TerrainNet v3**: MobileNetV2 terrain classifier trained on real photos **plus auto-labelled frames from the
  robot's simulated camera** (domain randomisation, LiDAR-derived labels); calibrated P(impassable), 85% gate;
  FP32 + INT8 ONNX.
- **PersonNet v3**: SSDLite-MobileNetV3 survivor detector, COCO weights fine-tuned on trapped-survivor views with
  real pedestrian photos in every batch; 80% gate; ONNX with NumPy post-processing (runs without PyTorch).
- **Reliability suite**: held-out real and simulated test sets, 7 camera degradations × 3 severities, temporal
  stability, calibration, INT8 parity.
- **Live AI-in-the-loop simulation** (the deliverable): the networks analyse the simulator's rendered onboard camera
  live and drive the robot's decisions; degrade the camera from the panel and watch them react.
- **3-D mapping from two 2-D LiDARs**, multi-level traversability heatmaps, multi-modal A* planner, decision layer,
  safety supervisor and mission state machine; closed-loop Python simulation.
- **Hardware-ready**: everything runs on a Raspberry Pi 5 (ONNX Runtime, optional Hailo-8L), ROS 2 package with
  LiDAR and camera drivers.
- **FYP2 report**: `FYP2_Report.docx` / `.pdf`, generated from `FYP1.docx` plus the results.

## Results at a glance

See [docs/RELIABILITY.md](docs/RELIABILITY.md) and [docs/MODEL_CARD.md](docs/MODEL_CARD.md) for the full tables.

| | FYP1 model | Final FYP2 model |
|---|---|---|
| Terrain, real photos (270): accuracy / false triggers at 85% | 71.5% / 25.0% | **85.9% / 3.1%** |
| Terrain, indoor and rubble photos (100): accuracy | 44% | **84%** |
| Terrain, robot's own view (held-out sim mission, 409 frames): accuracy / false triggers | 29.1% / 87.8% | **95.6% / 0.3%** |
| Simulated mission, Python (LiDAR mapping, noisy sensors) | — | 12/12 stages, localisation RMSE 7 / 7 / 1 cm |

## Quick start

```bash
pip install -r requirements.txt
python -m pytest -q tests                          # 21 tests
python scripts/sim_ai_server.py                    # deliverable: v3 sim with the networks live (browser opens)
python scripts/test_live_sim.py --mode model       # automated end-to-end run of the deliverable
python scripts/run_rescue_mission.py               # closed-loop Python mission -> outputs/mission/
```

Reproduce the models (laptop CPU, no GPU needed):

```bash
pip install playwright                             # uses the installed Chrome / Edge
python scripts/capture_sim_dataset.py --episodes 8 # synthetic dataset from the sim (~17 min)
python src/prepare_dataset.py                      # Places365 photos (first time only)
python scripts/run_v3_pipeline.py                  # splits, TerrainNet v3, PersonNet v3, export, reliability (~2 h)
python scripts/write_results_docs.py               # refresh docs/RELIABILITY.md and LIVE_SIM results
python scripts/build_fyp2_report.py                # FYP2_Report.docx, then:
powershell -ExecutionPolicy Bypass -File scripts\finish_report.ps1 -Docx FYP2_Report.docx
```

## Documentation

| Document | Contents |
|---|---|
| [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) | compute mapping (Pi 5 only), data flow, frames, decision tree, mission FSM, ROS 2 nodes, fidelity to the sim |
| [docs/MODEL_CARD.md](docs/MODEL_CARD.md) | TerrainNet v3 and PersonNet v3: architecture, data, training, results, intended use, limitations |
| [docs/DATASHEET.md](docs/DATASHEET.md) | the three datasets (Places365, sim v3 capture, Penn-Fudan): composition, labelling, splits, biases |
| [docs/RELIABILITY.md](docs/RELIABILITY.md) | full test results (generated from `outputs/reliability/reliability.json`) |
| [docs/LIVE_SIM.md](docs/LIVE_SIM.md) | the deliverable simulation: how to run it, the panel, how it works, automated test results |
| [docs/HARDWARE_READINESS.md](docs/HARDWARE_READINESS.md) | cheapest hardware that runs it, what is ready, bring-up steps |
| [docs/MAPPING_AND_HEATMAPS.md](docs/MAPPING_AND_HEATMAPS.md) | two 2-D LiDARs → 3-D map → heatmaps → planner |
| [docs/AI_MODELS.md](docs/AI_MODELS.md) | history of the terrain model v1 → v2 (FYP2 first half) |
| [docs/PROCESS.md](docs/PROCESS.md) | step-by-step build / validate / deploy, field-test plan, troubleshooting |

## Layout

```
FYP1.docx, FYP2_Report.*   FYP1 report (source) and the generated FYP2 report
morphobot-sim-v*.html      project simulator builds (not modified; patched in memory by the server)
configs/morphobot.yaml     robot constants, each traced to its sim variable
src/                       AI pipeline: datasets, training, calibration, evaluation, export, reliability
morphobot/                 autonomy package: localisation, mapping, planning, perception runtimes, decision, mission
scripts/                   sim server, dataset capture, live test, Python mission, report + figure generation
web/mbai.js                bridge between the simulator and the models (camera, gate, panel, capture)
ros2_ws/src/morphobot_ros/ ROS 2 nodes + launch for the Raspberry Pi 5
tests/                     pytest suite
data/, outputs/            datasets and generated models / metrics / figures
```

## Status and limits

- Validated in simulation and by unit tests. The ROS 2 package compiles but **has not run on hardware**. The mode
  executor (servo sequences) and the odometry / IMU / barometer bridges are written with the hardware
  ([HARDWARE_READINESS.md](docs/HARDWARE_READINESS.md)).
- The simulated test mission is an unseen run through the same building, and its renders are simpler than real
  images. Real-photo test sets remain the primary benchmark, and frames from the real robot camera are needed before
  field use.
- The networks' frame rate on the Raspberry Pi 5 has not been measured yet (laptop CPU numbers are in
  RELIABILITY.md §5).
