"""FYP2 addition: person (victim) detector, sim gauge "PERSON DETECTOR · P(PERSON)", gate 80 %.

Model: SSDLite320 with a MobileNetV3-Large backbone, COCO-pretrained
(torchvision `ssdlite320_mobilenet_v3_large`).  COCO class 1 is "person", so
no new training data is needed for the first prototype -- the same reasoning
the report used for transfer learning in IV.1.2.  It belongs to the same
depthwise-separable MobileNet family as TerrainNet (~0.6 GMACs at 320x320).

On the Jetson Nano the equivalent, already TensorRT-optimised network is
jetson-inference's `detectnet --network=ssd-mobilenet-v2`
(https://github.com/dusty-nv/jetson-inference), which also outputs COCO
"person".  This script is the development / simulation path and produces the
same interface either way:

    P(person) = max score over boxes of class "person"     (frame-level)
    victim bearing = horizontal angle of that box centre   (for the report-to-base)

Run:
    python src/person_detector.py --source data/raw/val_256 --limit 40
    python src/person_detector.py --export      # writes outputs/person_detector/*.onnx
"""

import argparse
import json
import math
import sys
import time
from pathlib import Path

if sys.platform == "win32":
    sys.stdout.reconfigure(encoding="utf-8")

import numpy as np
import torch
import torch.nn as nn
from PIL import Image
from torchvision.models.detection import (SSDLite320_MobileNet_V3_Large_Weights,
                                          ssdlite320_mobilenet_v3_large)
from torchvision.transforms.functional import pil_to_tensor

import config

PERSON_LABEL = 1  # COCO category id for "person"
PERSON_GATE = 0.80
CAMERA_HFOV_DEG = 64.0 * 4 / 3  # sim camera fovY 64 deg, 4:3 sensor (approx.)


def build_detector(weights_path: str | None = None):
    """COCO SSDLite320-MobileNetV3.  With weights_path, load a fine-tuned state dict of the same architecture
    (src/train_person.py keeps COCO's label layout, so class 1 is still "person")."""
    weights = SSDLite320_MobileNet_V3_Large_Weights.COCO_V1
    model = ssdlite320_mobilenet_v3_large(weights=weights, score_thresh=0.05)
    if weights_path:
        ck = torch.load(weights_path, map_location="cpu")
        model.load_state_dict(ck["model_state_dict"] if "model_state_dict" in ck else ck)
    model.eval()
    return model, weights.transforms()


def latest_person_weights() -> str | None:
    """Newest fine-tuned detector (outputs/person_v3/checkpoints/best_model.pt), or None for plain COCO."""
    p = config.OUTPUTS_DIR / "person_v3" / "checkpoints" / "best_model.pt"
    return str(p) if p.exists() else None


class PersonDetector:
    """Frame -> {p_person, box, bearing_deg}.  Same API is used by morphobot.perception."""

    def __init__(self, gate: float = PERSON_GATE, weights: str | None = None):
        self.model, self.preprocess = build_detector(weights)
        self.gate = gate

    @torch.no_grad()
    def __call__(self, image: Image.Image) -> dict:
        x = self.preprocess(pil_to_tensor(image.convert("RGB")))
        out = self.model([x])[0]
        mask = out["labels"] == PERSON_LABEL
        if not mask.any():
            return {"p_person": 0.0, "box": None, "bearing_deg": None, "fire": False}
        scores, boxes = out["scores"][mask], out["boxes"][mask]
        i = int(scores.argmax())
        box = boxes[i].tolist()
        cx = (box[0] + box[2]) / 2 / image.width - 0.5  # -0.5..0.5
        bearing = math.degrees(math.atan(2 * cx * math.tan(math.radians(CAMERA_HFOV_DEG / 2))))
        p = float(scores[i])
        return {"p_person": p, "box": box, "bearing_deg": -bearing, "fire": p >= self.gate}


class _OnnxWrapper(nn.Module):
    """Fixed 320x320 input; returns raw boxes/scores/labels for ONNX export."""

    def __init__(self, model):
        super().__init__()
        self.model = model

    def forward(self, image):  # image: [3,320,320] float 0..1
        out = self.model([image])[0]
        return out["boxes"], out["scores"], out["labels"]


def export_onnx():
    model, _ = build_detector()
    config.PERSON_DIR.mkdir(parents=True, exist_ok=True)
    dummy = torch.rand(3, 320, 320)
    try:
        torch.onnx.export(_OnnxWrapper(model).eval(), (dummy,), str(config.PERSON_ONNX_PATH),
                          input_names=["image"], output_names=["boxes", "scores", "labels"],
                          opset_version=18, dynamo=True, external_data=False)
        print(f"Exported {config.PERSON_ONNX_PATH}")
    except Exception as exc:  # detection graphs (NMS) are exporter-sensitive
        print(f"ONNX export failed ({type(exc).__name__}: {exc}).\n"
              "Use the PyTorch path on the dev PC and jetson-inference detectnet "
              "(ssd-mobilenet-v2, TensorRT) on the Jetson -- see docs/AI_MODELS.md.")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", default=str(config.DATA_RAW_DIR / "val_256"))
    parser.add_argument("--limit", type=int, default=40)
    parser.add_argument("--export", action="store_true")
    args = parser.parse_args()

    if args.export:
        export_onnx()
        return

    det = PersonDetector()
    files = sorted(p for p in Path(args.source).rglob("*") if p.suffix.lower() in {".jpg", ".png", ".jpeg"})
    files = files[: args.limit]
    times, fired = [], 0
    for f in files:
        t0 = time.perf_counter()
        r = det(Image.open(f))
        times.append(time.perf_counter() - t0)
        fired += r["fire"]
        flag = "PERSON >= 80 % -> STOP · LOCATE · ALERT" if r["fire"] else ""
        print(f"[{f.name}] P(person)={r['p_person']:.2f} {flag}")
    if files:
        summary = {"frames": len(files), "fired": fired, "mean_ms_cpu": 1000 * float(np.mean(times[1:] or times))}
        print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
