"""Export the person detector to ONNX for the robot (Raspberry Pi 5 CPU, or a Hailo-8L NPU), plus an INT8 copy.

torch.onnx cannot export torchvision's detection post-processing (data-dependent NMS), which is why the FYP2
interim export failed.  The fix used by most edge deployments: export only the network (backbone + SSD heads,
fixed 320x320 input, normalisation inside the graph) and do the cheap post-processing in NumPy
(morphobot/perception/person_net.py: anchor decoding + per-class NMS, identical to torchvision's).

Outputs (outputs/person_v3/onnx/ or outputs/person_detector/onnx/ for the COCO model):
    person_detector.onnx        FP32,  input "image" [1,3,320,320] float RGB 0..1
                                outputs "bbox_regression" [1,A,4], "cls_logits" [1,A,91]
    person_detector_int8.onnx   INT8 (static QDQ quantisation, calibrated on validation frames)
    anchors.npy                 [A,4] default boxes (x0,y0,x1,y1 in 320x320 pixels)
    person_detector.json        metadata (box-coder weights, NMS settings, label id)

Run:  python src/export_person_onnx.py            (newest fine-tuned weights, else COCO)
      python src/export_person_onnx.py --coco
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn
from PIL import Image
from torchvision.models.detection.image_list import ImageList
from torchvision.transforms.functional import pil_to_tensor

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import config  # noqa: E402
from person_detector import PERSON_LABEL, build_detector, latest_person_weights  # noqa: E402

SIZE = 320


class SSDHeads(nn.Module):
    def __init__(self, det):
        super().__init__()
        self.backbone, self.head = det.backbone, det.head
        self.register_buffer("mean", torch.tensor(det.transform.image_mean).view(1, 3, 1, 1))
        self.register_buffer("std", torch.tensor(det.transform.image_std).view(1, 3, 1, 1))

    def forward(self, image):  # [1,3,320,320] float 0..1
        feats = list(self.backbone((image - self.mean) / self.std).values())
        out = self.head(feats)
        return out["bbox_regression"], out["cls_logits"]


def anchors_for(det) -> np.ndarray:
    x = torch.zeros(1, 3, SIZE, SIZE)
    feats = list(det.backbone(x).values())
    return det.anchor_generator(ImageList(x, [(SIZE, SIZE)]), feats)[0].numpy().astype(np.float32)


def calibration_images(n: int = 64) -> list[Path]:
    files = []
    for split in ("val",):
        p = config.SIM_PERSON_DIR / f"{split}.json"
        if p.exists():
            files += [config.ROOT_DIR / r["path"] for r in json.loads(p.read_text())]
        p = config.ROOT_DIR / "data" / "pennfudan" / f"{split}.json"
        if p.exists():
            files += [config.ROOT_DIR / r["path"] for r in json.loads(p.read_text())]
    if not files:  # before the sim/Penn-Fudan splits exist: real validation photos (streets contain people)
        files = sorted((config.ROOT_DIR / "data" / "processed_v2" / "val").glob("*/*.jpg"))
    rng = np.random.default_rng(0)
    return [files[i] for i in rng.choice(len(files), min(n, len(files)), replace=False)] if files else []


def to_input(img: Image.Image) -> np.ndarray:
    return (pil_to_tensor(img.convert("RGB").resize((SIZE, SIZE), Image.BILINEAR)).float() / 255.0)[None].numpy()


def quantize(fp32: Path, int8: Path, images: list[Path]):
    from onnxruntime.quantization import CalibrationDataReader, QuantFormat, QuantType, quantize_static
    from onnxruntime.quantization.shape_inference import quant_pre_process

    class Reader(CalibrationDataReader):
        def __init__(self):
            self.it = iter([{"image": to_input(Image.open(p))} for p in images])

        def get_next(self):
            return next(self.it, None)

    pre = fp32.with_name(fp32.stem + "_pre.onnx")
    quant_pre_process(str(fp32), str(pre))
    quantize_static(str(pre), str(int8), Reader(), quant_format=QuantFormat.QDQ, per_channel=True,
                    activation_type=QuantType.QUInt8, weight_type=QuantType.QInt8)
    pre.unlink(missing_ok=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--coco", action="store_true", help="export the plain COCO detector")
    args = ap.parse_args()
    w = None if args.coco else latest_person_weights()
    out_dir = (config.OUTPUTS_DIR / "person_detector" / "onnx") if w is None else Path(w).parents[1] / "onnx"
    out_dir.mkdir(parents=True, exist_ok=True)
    det, _ = build_detector(w)
    det.eval()
    net = SSDHeads(det).eval()
    fp32 = out_dir / "person_detector.onnx"
    torch.onnx.export(net, (torch.rand(1, 3, SIZE, SIZE),), str(fp32), input_names=["image"],
                      output_names=["bbox_regression", "cls_logits"], opset_version=17, dynamo=False)
    np.save(out_dir / "anchors.npy", anchors_for(det))
    meta = {"weights": w or "COCO_V1", "input": "image [1,3,320,320] float32 RGB 0..1 (resize, no letterbox)",
            "box_coder_weights": [10.0, 10.0, 5.0, 5.0], "person_label": PERSON_LABEL,
            "score_thresh": 0.05, "nms_iou": 0.55, "topk": 300, "gate": 0.80}
    (out_dir / "person_detector.json").write_text(json.dumps(meta, indent=2))
    print(f"exported {fp32}")

    # parity check: NumPy post-processing over the ONNX graph vs torchvision end to end
    from morphobot.perception.person_net import OnnxPersonDetector
    onnx_det = OnnxPersonDetector(out_dir, int8=False)
    imgs = calibration_images(24)
    diffs = []
    with torch.no_grad():
        for p in imgs:
            img = Image.open(p).convert("RGB")
            ref = det([pil_to_tensor(img.resize((SIZE, SIZE))).float() / 255.0])[0]
            m = ref["labels"] == PERSON_LABEL
            ref_p = float(ref["scores"][m].max()) if m.any() else 0.0
            diffs.append(abs(onnx_det(img.resize((SIZE, SIZE)))["p_person"] - ref_p))
    print(f"parity vs torchvision on {len(imgs)} frames: max |dP(person)| = {max(diffs) if diffs else float('nan'):.2e}")

    int8 = out_dir / "person_detector_int8.onnx"
    try:
        quantize(fp32, int8, calibration_images(96))
        print(f"INT8 model: {int8}")
    except Exception as exc:  # quantisation tooling varies between onnxruntime versions
        print(f"INT8 quantisation failed ({type(exc).__name__}: {exc})")
    meta["parity_max_abs_dp"] = float(max(diffs)) if diffs else None
    (out_dir / "person_detector.json").write_text(json.dumps(meta, indent=2))


if __name__ == "__main__":
    main()
