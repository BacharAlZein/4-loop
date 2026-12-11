"""Shared configuration for the camera terrain-passability pipeline (TerrainNet).

Every other script in src/ imports its paths, class list, and
hyperparameters from here so there is exactly one place to tune things.

Two model versions live side by side so the FYP1 baseline stays reproducible:

* v1 (FYP1 report, section IV.1): frozen MobileNetV2 backbone, outdoor
  road/cliff scenes only, Adam lr=0.01.  Artifacts: outputs/checkpoints/,
  outputs/onnx/terrain_model.onnx, outputs/plots/.
* v2 (FYP2 upgrade, matches morphobot-sim-v2.0): adds the indoor / collapsed-
  building scenes the rescue mission actually drives through, partially
  fine-tunes the last inverted-residual blocks, uses a stable optimiser
  schedule, and *calibrates* the softmax (temperature scaling) so that the
  85 % "impassable" gate means 85 %.  Artifacts: outputs/terrain_v2/.

* v3 (FYP2 final, matches morphobot-sim-v3.0): the v2 recipe trained on the
  real Places365 photos *plus* onboard-camera frames rendered by the v3 sim
  with domain randomisation and LiDAR-derived labels (data/sim_v3/terrain/),
  with extra sensor-noise / occlusion augmentation.  The test split is still
  the real-photo set, so v1/v2/v3 are compared on identical images; the sim
  test episode is scored separately by src/reliability.py.  Artifacts:
  outputs/terrain_v3/.

Select the version with the environment variable TERRAIN_MODEL_VERSION
(default "v2"), e.g.  `TERRAIN_MODEL_VERSION=v3 python src/train.py`.
"""

import os
from pathlib import Path

VERSION = os.environ.get("TERRAIN_MODEL_VERSION", "v2").lower()
if VERSION not in {"v1", "v2", "v3"}:
    raise ValueError(f"TERRAIN_MODEL_VERSION must be v1, v2 or v3, got {VERSION!r}")

# --- Paths -----------------------------------------------------------------

ROOT_DIR = Path(__file__).resolve().parent.parent
DATA_RAW_DIR = ROOT_DIR / "data" / "raw"
DATA_PROCESSED_V1_DIR = ROOT_DIR / "data" / "processed"
DATA_PROCESSED_V2_DIR = ROOT_DIR / "data" / "processed_v2"
DATA_PROCESSED_DIR = DATA_PROCESSED_V1_DIR if VERSION == "v1" else DATA_PROCESSED_V2_DIR  # real photos
SIM_TERRAIN_DIR = ROOT_DIR / "data" / "sim_v3" / "terrain"     # v3: rendered frames, {train,val,test}/<class>/
SIM_PERSON_DIR = ROOT_DIR / "data" / "sim_v3" / "person"       # v3: detector annotations (src/prepare_sim_dataset.py)
MIX_SIM = VERSION == "v3"
TRAIN_DIR = DATA_PROCESSED_DIR / "train"
VAL_DIR = DATA_PROCESSED_DIR / "val"
TEST_DIR = DATA_PROCESSED_DIR / "test"

OUTPUTS_DIR = ROOT_DIR / "outputs"
_VERSION_OUT = OUTPUTS_DIR if VERSION == "v1" else OUTPUTS_DIR / f"terrain_{VERSION}"
CHECKPOINTS_DIR = _VERSION_OUT / "checkpoints"
PLOTS_DIR = _VERSION_OUT / "plots"
ONNX_DIR = _VERSION_OUT / "onnx"
METRICS_DIR = _VERSION_OUT / "metrics"

BEST_CHECKPOINT_PATH = CHECKPOINTS_DIR / "best_model.pt"
ONNX_MODEL_PATH = ONNX_DIR / "terrain_model.onnx"
CALIBRATION_PATH = METRICS_DIR / "calibration.json"  # stores the fitted temperature

V1_CHECKPOINT_PATH = OUTPUTS_DIR / "checkpoints" / "best_model.pt"

# Person detector (FYP2 addition, gate 80 % in the sim)
PERSON_DIR = OUTPUTS_DIR / "person_detector"
PERSON_ONNX_PATH = PERSON_DIR / "person_detector.onnx"

# --- Classes -----------------------------------------------------------------

CLASS_NAMES = ["driveable", "impassable"]  # index 0 / 1, matches report Eq. 9
DRIVEABLE_LABEL = 0
IMPASSABLE_LABEL = 1

# Places365 scene categories pooled per class, keyed by their official
# class index (verified against data/raw/categories_places365.txt).
PLACES365_DRIVEABLE_V1 = {
    175: "highway",
    118: "desert_road",
    142: "field_road",
    152: "forest_road",
    127: "driveway",
    257: "parking_lot",
    112: "crosswalk",
    209: "lawn",
    258: "pasture",
}
PLACES365_IMPASSABLE_V1 = {
    317: "staircase",
    135: "escalator/indoor",
    67: "building_facade",
    81: "canyon",
    94: "cliff",
    340: "trench",
    103: "construction_site",
    229: "moat/water",
}

# v2 additions -- the sim's mission is "street -> doorway -> corridors of a
# collapsed apartment block".  v1 had never seen an indoor floor, so it
# had no basis to call a corridor driveable or a debris pile impassable.
PLACES365_DRIVEABLE_V2_EXTRA = {
    4: "alley",
    319: "street",
    106: "corridor",
    217: "lobby",
    130: "elevator_lobby",
    156: "garage/indoor",
    255: "parking_garage/indoor",
}
PLACES365_IMPASSABLE_V2_EXTRA = {
    292: "ruin",
    199: "junkyard",
    206: "landfill",
}

if VERSION == "v1":
    PLACES365_DRIVEABLE = dict(PLACES365_DRIVEABLE_V1)
    PLACES365_IMPASSABLE = dict(PLACES365_IMPASSABLE_V1)
else:
    PLACES365_DRIVEABLE = {**PLACES365_DRIVEABLE_V1, **PLACES365_DRIVEABLE_V2_EXTRA}
    PLACES365_IMPASSABLE = {**PLACES365_IMPASSABLE_V1, **PLACES365_IMPASSABLE_V2_EXTRA}

# --- Dataset split -----------------------------------------------------------

TRAIN_SPLIT = 0.8
VAL_SPLIT = 0.1
TEST_SPLIT = 0.1
SPLIT_SEED = 42

# --- Model / training --------------------------------------------------------

IMAGE_SIZE = 224
BATCH_SIZE = 32
IMPASSABLE_CONFIDENCE_THRESHOLD = 0.85  # report IV.1.4 and sim "GATE 85 %"

if VERSION == "v1":
    LEARNING_RATE = 0.01  # as stated in the FYP1 report
    NUM_EPOCHS = 15
    UNFREEZE_LAST_BLOCKS = 0
    WEIGHT_DECAY = 0.0
    LABEL_SMOOTHING = 0.0
    DROPOUT = 0.2
    STRONG_AUGMENT = False
    EARLY_STOP_PATIENCE = None
else:
    # 0.01 made the v1 validation curve oscillate (0.91 -> 0.70 -> 0.89);
    # 1e-3 for the new head and 1e-4 for the unfrozen blocks is stable.
    LEARNING_RATE = 1e-3
    BACKBONE_LR = 1e-4
    NUM_EPOCHS = 15
    UNFREEZE_LAST_BLOCKS = 4  # features[14..18] of MobileNetV2 (out of 19)
    WEIGHT_DECAY = 1e-4
    LABEL_SMOOTHING = 0.05
    DROPOUT = 0.3
    STRONG_AUGMENT = True
    EARLY_STOP_PATIENCE = 5

# v3 only: camera-realism augmentation on top of v2's (sensor noise, dust/occlusion patches)
SENSOR_AUGMENT = VERSION == "v3"

# ImageNet normalization stats, required since the backbone is
# ImageNet-pretrained MobileNetV2.
IMAGENET_MEAN = [0.485, 0.456, 0.406]
IMAGENET_STD = [0.229, 0.224, 0.225]
