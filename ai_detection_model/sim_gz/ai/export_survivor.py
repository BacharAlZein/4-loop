"""Export PersonNet v4 for the robot: ONNX (FP32 + INT8) and the TensorRT command for the Jetson.

Uses the same split as v3 (src/export_person_onnx.py): the network (backbone + SSD heads, 320x320 input,
normalisation inside the graph) goes to ONNX; anchor decoding + NMS run in NumPy
(morphobot/perception/person_net.py: OnnxPersonDetector), so the output is identical on every runtime.

    python sim_gz/ai/export_survivor.py                       # outputs/person_v4/onnx/
    python sim_gz/ai/export_survivor.py --weights path/to/best_model.pt --out some/dir

On the Jetson (JetPack 6, TensorRT 10), build an FP16 engine from the FP32 model once:
    /usr/src/tensorrt/bin/trtexec --onnx=person_detector.onnx --fp16 --saveEngine=person_detector_fp16.engine
"""

from __future__ import annotations

import argparse
import json
import random
import sys
from pathlib import Path

import numpy as np
import torch
from PIL import Image
from torchvision.transforms.functional import pil_to_tensor

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parents[1] / "src"))
sys.path.insert(0, str(HERE.parents[1]))
from common import OUT, ROOT, load_index  # noqa: E402
from export_person_onnx import SIZE, SSDHeads, anchors_for, quantize  # noqa: E402
from person_detector import PERSON_LABEL, build_detector  # noqa: E402


def calib_images(n: int) -> list[Path]:
    recs = []
    for split in ("val", "train"):
        try:
            recs = load_index(split)
            break
        except FileNotFoundError:
            continue
    pos = [r for r in recs if r["boxes"]]
    neg = [r for r in recs if not r["boxes"]]
    rng = random.Random(0)
    pick = rng.sample(pos, min(len(pos), n * 2 // 3)) + rng.sample(neg, min(len(neg), n - n * 2 // 3))
    return [ROOT / r["image"] for r in pick]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--weights", default=str(OUT / "person_v4" / "checkpoints" / "best_model.pt"))
    ap.add_argument("--out", default=str(OUT / "person_v4" / "onnx"))
    ap.add_argument("--gate", type=float, default=None, help="decision gate (default: from test_report.json, else 0.80)")
    a = ap.parse_args()
    w, out = Path(a.weights), Path(a.out)
    if not w.exists():
        raise SystemExit(f"no weights at {w}: train first (python sim_gz/ai/train_survivor.py)")
    out.mkdir(parents=True, exist_ok=True)
    gate = a.gate
    rep = OUT / "person_v4" / "metrics" / "test_report.json"
    if gate is None and rep.exists():
        gate = json.loads(rep.read_text()).get("v4", {}).get("val_gate", {}).get("gate")
    gate = gate or 0.80

    det, _ = build_detector(str(w))
    net = SSDHeads(det).eval()
    fp32 = out / "person_detector.onnx"
    torch.onnx.export(net, (torch.rand(1, 3, SIZE, SIZE),), str(fp32), input_names=["image"],
                      output_names=["bbox_regression", "cls_logits"], opset_version=17, dynamo=False)
    np.save(out / "anchors.npy", anchors_for(det))
    meta = {"weights": str(w.relative_to(ROOT)) if w.is_relative_to(ROOT) else str(w), "model": "PersonNet v4",
            "input": "image [1,3,320,320] float32 RGB 0..1 (resize, no letterbox)",
            "box_coder_weights": [10.0, 10.0, 5.0, 5.0], "person_label": PERSON_LABEL,
            "score_thresh": 0.05, "nms_iou": 0.55, "topk": 300, "gate": gate,
            "tensorrt": "trtexec --onnx=person_detector.onnx --fp16 --saveEngine=person_detector_fp16.engine"}
    (out / "person_detector.json").write_text(json.dumps(meta, indent=2))
    print(f"exported {fp32}")

    from morphobot.perception.person_net import OnnxPersonDetector

    onnx_det = OnnxPersonDetector(out, int8=False)
    diffs = []
    with torch.no_grad():
        for p in calib_images(24):
            img = Image.open(p).convert("RGB").resize((SIZE, SIZE))
            ref = det([pil_to_tensor(img).float() / 255.0])[0]
            m = ref["labels"] == PERSON_LABEL
            ref_p = float(ref["scores"][m].max()) if m.any() else 0.0
            diffs.append(abs(onnx_det(img)["p_person"] - ref_p))
    meta["parity_max_abs_dp"] = float(max(diffs)) if diffs else None
    print(f"parity ONNX+NumPy vs torchvision on {len(diffs)} frames: max |dP(person)| = {meta['parity_max_abs_dp']:.2e}")
    try:
        quantize(fp32, out / "person_detector_int8.onnx", calib_images(96))
        print(f"INT8 model: {out / 'person_detector_int8.onnx'}")
    except Exception as exc:  # noqa: BLE001
        print(f"INT8 quantisation failed ({type(exc).__name__}: {exc})")
    (out / "person_detector.json").write_text(json.dumps(meta, indent=2))


if __name__ == "__main__":
    main()
