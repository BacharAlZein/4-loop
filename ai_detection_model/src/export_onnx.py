"""Step 7: export the best checkpoint to ONNX (board-agnostic format).

v2 exports a graph with two outputs:
    logits      -- raw scores, identical to v1's single output
    p_calibrated -- softmax(logits / T), T from calibrate.py
so the robot reads a calibrated P(impassable) directly and the 85 % gate needs
no extra code on the Jetson.  Board-specific compilation (TensorRT FP16 on the
Jetson Nano via `trtexec --onnx=terrain_model.onnx --fp16`, or Hailo DFC) works
from this file unchanged; see docs/AI_MODELS.md.

v3 also writes terrain_model_int8.onnx: static INT8 (QDQ, per-channel) quantisation calibrated on validation
images, for the Raspberry Pi 5 CPU (ONNX Runtime) -- the robot's default runtime from FYP2 on.

Run:
    python src/export_onnx.py
"""

import json
import sys

if sys.platform == "win32":
    sys.stdout.reconfigure(encoding="utf-8")

import numpy as np
import onnxruntime as ort
import torch
import torch.nn as nn

import config
from dataset import get_dataloader
from evaluate import load_best_model, load_temperature


class CalibratedTerrainNet(nn.Module):
    def __init__(self, model: nn.Module, temperature: float):
        super().__init__()
        self.model = model
        self.register_buffer("inv_t", torch.tensor(1.0 / temperature))

    def forward(self, image):
        logits = self.model(image)
        return logits, torch.softmax(logits * self.inv_t, dim=1)


def export(model, device, temperature):
    config.ONNX_DIR.mkdir(parents=True, exist_ok=True)
    dummy_input = torch.randn(1, 3, config.IMAGE_SIZE, config.IMAGE_SIZE, device=device)
    wrapped = CalibratedTerrainNet(model, temperature).eval()
    torch.onnx.export(
        wrapped, dummy_input, str(config.ONNX_MODEL_PATH),
        input_names=["image"], output_names=["logits", "p_calibrated"],
        dynamic_axes={"image": {0: "batch"}, "logits": {0: "batch"}, "p_calibrated": {0: "batch"}},
        opset_version=18, external_data=False,
    )
    meta = {
        "version": config.VERSION, "input": "image [N,3,224,224] float32, RGB, ImageNet-normalised",
        "outputs": {"logits": "[N,2]", "p_calibrated": "[N,2] softmax(logits/T); column 1 = P(impassable)"},
        "class_names": config.CLASS_NAMES, "temperature": temperature,
        "gate": config.IMPASSABLE_CONFIDENCE_THRESHOLD,
        "mean": config.IMAGENET_MEAN, "std": config.IMAGENET_STD,
    }
    (config.ONNX_DIR / "terrain_model.json").write_text(json.dumps(meta, indent=2))
    print(f"Exported ONNX model to {config.ONNX_MODEL_PATH} (T={temperature:.3f})")


def verify(model, device, temperature, n_samples: int = 8):
    test_loader, _ = get_dataloader("test", batch_size=n_samples, shuffle=True)
    images, _ = next(iter(test_loader))
    with torch.no_grad():
        torch_logits = model(images.to(device)).cpu()
    torch_p = torch.softmax(torch_logits / temperature, 1).numpy()

    session = ort.InferenceSession(str(config.ONNX_MODEL_PATH), providers=["CPUExecutionProvider"])
    onnx_logits, onnx_p = session.run(None, {"image": images.numpy()})
    d_logit = np.abs(torch_logits.numpy() - onnx_logits).max()
    d_p = np.abs(torch_p - onnx_p).max()
    print(f"Max |PyTorch - ONNX|: logits {d_logit:.2e}, calibrated probs {d_p:.2e}")
    print("OK: ONNX export matches PyTorch." if max(d_logit, d_p) < 1e-3 else "WARNING: mismatch -- check export.")


def quantize_int8(n_calib: int = 128):
    """Static INT8 copy of the exported graph, calibrated on validation images (real + sim for v3)."""
    from onnxruntime.quantization import CalibrationDataReader, QuantFormat, QuantType, quantize_static
    from onnxruntime.quantization.shape_inference import quant_pre_process

    loader, _ = get_dataloader("val", batch_size=1, shuffle=True)
    batches = []
    for images, _ in loader:
        batches.append({"image": images.numpy()})
        if len(batches) >= n_calib:
            break

    class Reader(CalibrationDataReader):
        def __init__(self):
            self.it = iter(batches)

        def get_next(self):
            return next(self.it, None)

    pre = config.ONNX_DIR / "terrain_model_pre.onnx"
    out = config.ONNX_DIR / "terrain_model_int8.onnx"
    quant_pre_process(str(config.ONNX_MODEL_PATH), str(pre), skip_symbolic_shape=True)  # dynamic batch axis
    quantize_static(str(pre), str(out), Reader(), quant_format=QuantFormat.QDQ, per_channel=True,
                    activation_type=QuantType.QUInt8, weight_type=QuantType.QInt8)
    pre.unlink(missing_ok=True)
    print(f"INT8 model: {out}")


def main():
    device = torch.device("cpu")
    model = load_best_model(device)
    temperature = load_temperature()
    export(model, device, temperature)
    verify(model, device, temperature)
    if config.VERSION != "v1":
        quantize_int8()


if __name__ == "__main__":
    main()
