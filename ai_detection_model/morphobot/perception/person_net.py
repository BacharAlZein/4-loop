"""Person (survivor) detector runtime: camera frame -> P(person) (+ box, bearing).

Backends, all returning the same dict so the decision layer does not care which one runs:

* "onnx" (robot default): SSDLite320-MobileNetV3 exported by src/export_person_onnx.py, run with ONNX Runtime
  (Raspberry Pi 5 CPU, FP32 or INT8; the same .onnx is the input to the Hailo-8L compiler).  The detection
  post-processing that torch.onnx cannot export (anchor decoding + NMS) is done here in NumPy, identically to
  torchvision's SSD.postprocess_detections for the person class.
* "torchvision": the same network in PyTorch (development / simulation, src/person_detector.py).
* "jetson": jetson-inference detectNet("ssd-mobilenet-v2"), kept for a Jetson-based build.

P(person) = best person score in the frame (compared with the 80 % gate after temporal confirmation).
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np

from morphobot.config import ROOT_DIR

CAMERA_HFOV_DEG = 2 * math.degrees(math.atan(math.tan(math.radians(32)) * 16 / 9))  # sim camera: 64 deg vertical, 16:9


def default_onnx_dir() -> Path | None:
    for d in (ROOT_DIR / "outputs" / "person_v3" / "onnx", ROOT_DIR / "outputs" / "person_detector" / "onnx"):
        if (d / "person_detector.onnx").exists():
            return d
    return None


def _nms(boxes: np.ndarray, scores: np.ndarray, iou_thr: float) -> np.ndarray:
    order = np.argsort(-scores)
    keep = []
    area = (boxes[:, 2] - boxes[:, 0]) * (boxes[:, 3] - boxes[:, 1])
    while order.size:
        i = order[0]
        keep.append(i)
        xx0 = np.maximum(boxes[i, 0], boxes[order[1:], 0])
        yy0 = np.maximum(boxes[i, 1], boxes[order[1:], 1])
        xx1 = np.minimum(boxes[i, 2], boxes[order[1:], 2])
        yy1 = np.minimum(boxes[i, 3], boxes[order[1:], 3])
        inter = np.clip(xx1 - xx0, 0, None) * np.clip(yy1 - yy0, 0, None)
        o = inter / (area[i] + area[order[1:]] - inter + 1e-9)
        order = order[1:][o <= iou_thr]
    return np.array(keep, int)


class OnnxPersonDetector:
    def __init__(self, onnx_dir: str | Path | None = None, int8: bool = False, providers=None):
        import onnxruntime as ort

        d = Path(onnx_dir) if onnx_dir else default_onnx_dir()
        if d is None:
            raise FileNotFoundError("no exported person detector: run python src/export_person_onnx.py")
        self.meta = json.loads((d / "person_detector.json").read_text())
        path = d / ("person_detector_int8.onnx" if int8 else "person_detector.onnx")
        self.session = ort.InferenceSession(str(path), providers=providers or ["CPUExecutionProvider"])
        self.anchors = np.load(d / "anchors.npy")
        self.size = 320
        self.label = self.meta["person_label"]
        self.wx, self.wy, self.ww, self.wh = self.meta["box_coder_weights"]
        self.name = f"{d.parent.name}/{path.name}"

    def _decode(self, rel: np.ndarray, a: np.ndarray) -> np.ndarray:
        w, h = a[:, 2] - a[:, 0], a[:, 3] - a[:, 1]
        cx, cy = a[:, 0] + 0.5 * w, a[:, 1] + 0.5 * h
        dx, dy = rel[:, 0] / self.wx, rel[:, 1] / self.wy
        dw = np.minimum(rel[:, 2] / self.ww, math.log(1000.0 / 16))
        dh = np.minimum(rel[:, 3] / self.wh, math.log(1000.0 / 16))
        pcx, pcy, pw, ph = dx * w + cx, dy * h + cy, np.exp(dw) * w, np.exp(dh) * h
        return np.stack([pcx - 0.5 * pw, pcy - 0.5 * ph, pcx + 0.5 * pw, pcy + 0.5 * ph], 1)

    def detect(self, image) -> tuple[np.ndarray, np.ndarray]:
        """All person detections (boxes in the input image's pixels, scores), after NMS."""
        from PIL import Image

        img = image if isinstance(image, Image.Image) else Image.fromarray(np.asarray(image))
        img = img.convert("RGB")
        W, H = img.size
        x = np.asarray(img.resize((self.size, self.size), Image.BILINEAR), np.float32).transpose(2, 0, 1)[None] / 255.0
        reg, logits = self.session.run(None, {"image": x})
        z = logits[0] - logits[0].max(1, keepdims=True)
        p = np.exp(z)
        scores = (p / p.sum(1, keepdims=True))[:, self.label]
        keep = np.where(scores > self.meta["score_thresh"])[0]
        if keep.size == 0:
            return np.zeros((0, 4), np.float32), np.zeros(0, np.float32)
        keep = keep[np.argsort(-scores[keep])[: self.meta["topk"]]]
        boxes = np.clip(self._decode(reg[0][keep], self.anchors[keep]), 0, self.size)
        k = _nms(boxes, scores[keep], self.meta["nms_iou"])
        boxes, sc = boxes[k], scores[keep][k]
        boxes = boxes * np.array([W / self.size, H / self.size, W / self.size, H / self.size], np.float32)
        return boxes.astype(np.float32), sc.astype(np.float32)

    def __call__(self, image) -> dict:
        boxes, scores = self.detect(image)
        if not len(scores):
            return {"p_person": 0.0, "box": None, "bearing_deg": None, "fire": False}
        i = int(np.argmax(scores))
        W = image.size[0] if hasattr(image, "size") and not isinstance(image, np.ndarray) else np.asarray(image).shape[1]
        cx = (boxes[i, 0] + boxes[i, 2]) / 2 / W - 0.5
        bearing = -math.degrees(math.atan(2 * cx * math.tan(math.radians(CAMERA_HFOV_DEG / 2))))
        p = float(scores[i])
        return {"p_person": p, "box": boxes[i].tolist(), "bearing_deg": bearing, "fire": p >= self.meta["gate"]}


class PersonNet:
    def __init__(self, backend: str = "auto", gate: float = 0.80, int8: bool = False):
        self.gate = gate
        self.backend = None
        if backend in ("auto", "onnx"):
            try:
                self._det = OnnxPersonDetector(int8=int8)
                self.backend = "onnx"
            except (FileNotFoundError, ImportError):
                if backend == "onnx":
                    raise
        if self.backend is None and backend == "jetson":
            import jetson_inference  # type: ignore
            self._net = jetson_inference.detectNet("ssd-mobilenet-v2", threshold=0.3)
            self.backend = "jetson"
        if self.backend is None:
            sys.path.insert(0, str(ROOT_DIR / "src"))
            from person_detector import PersonDetector, latest_person_weights  # noqa: E402
            self._det = PersonDetector(gate, weights=latest_person_weights())
            self.backend = "torchvision"

    def __call__(self, image) -> dict:
        if self.backend in ("onnx", "torchvision"):
            return self._det(image)
        import jetson_utils  # type: ignore
        img = jetson_utils.cudaFromNumpy(np.asarray(image))
        dets = [d for d in self._net.Detect(img, overlay="none") if self._net.GetClassDesc(d.ClassID) == "person"]
        if not dets:
            return {"p_person": 0.0, "box": None, "bearing_deg": None, "fire": False}
        d = max(dets, key=lambda d: d.Confidence)
        return {"p_person": float(d.Confidence), "box": [d.Left, d.Top, d.Right, d.Bottom],
                "bearing_deg": None, "fire": d.Confidence >= self.gate}
