"""TerrainNet v2 runtime: camera frame -> calibrated P(impassable).

Loads the newest outputs/terrain_v*/onnx/terrain_model[_int8].onnx (exported by src/export_onnx.py),
whose second output `p_calibrated` is softmax(logits / T) -- so the value fed
to the 85 % gate is already calibrated.  ONNX Runtime picks the best provider
available: CPU on the Raspberry Pi 5 or a laptop (INT8 recommended on the Pi), TensorRT / CUDA where present.

This is the drop-in replacement for the HTML sim's modelled `Dk()` output.
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
from PIL import Image

from morphobot.config import ROOT_DIR

def default_onnx(int8: bool = False) -> Path:
    """Newest exported TerrainNet (v3, else v2); the INT8 copy when int8=True and it exists (Raspberry Pi 5)."""
    for v in ("v3", "v2"):
        d = ROOT_DIR / "outputs" / f"terrain_{v}" / "onnx"
        if int8 and (d / "terrain_model_int8.onnx").exists():
            return d / "terrain_model_int8.onnx"
        if (d / "terrain_model.onnx").exists():
            return d / "terrain_model.onnx"
    return ROOT_DIR / "outputs" / "terrain_v2" / "onnx" / "terrain_model.onnx"


DEFAULT_ONNX = default_onnx()


class TerrainNet:
    def __init__(self, onnx_path: str | Path = DEFAULT_ONNX, providers=None):
        import onnxruntime as ort

        onnx_path = Path(onnx_path)
        meta_path = onnx_path.with_name("terrain_model.json")  # shared by the FP32 and INT8 graphs
        self.meta = json.loads(meta_path.read_text()) if meta_path.exists() else {
            "mean": [0.485, 0.456, 0.406], "std": [0.229, 0.224, 0.225], "class_names": ["driveable", "impassable"]}
        avail = ort.get_available_providers()
        if providers is None:
            providers = [p for p in ("TensorrtExecutionProvider", "CUDAExecutionProvider", "CPUExecutionProvider")
                         if p in avail]
        self.session = ort.InferenceSession(str(onnx_path), providers=providers)
        self.outputs = [o.name for o in self.session.get_outputs()]
        self.mean = np.array(self.meta["mean"], np.float32)
        self.std = np.array(self.meta["std"], np.float32)
        self.imp_idx = self.meta["class_names"].index("impassable")

    def preprocess(self, image: Image.Image | np.ndarray) -> np.ndarray:
        if isinstance(image, np.ndarray):
            image = Image.fromarray(image)
        a = np.asarray(image.convert("RGB").resize((224, 224)), np.float32) / 255.0
        a = (a - self.mean) / self.std
        return a.transpose(2, 0, 1)[None].astype(np.float32)

    def __call__(self, image) -> float:
        out = self.session.run(None, {"image": self.preprocess(image)})
        if "p_calibrated" in self.outputs:                      # v2 graph
            probs = out[self.outputs.index("p_calibrated")][0]
        else:                                                   # v1 graph: logits only
            z = out[0][0]
            probs = np.exp(z - z.max()) / np.exp(z - z.max()).sum()
        return float(probs[self.imp_idx])
