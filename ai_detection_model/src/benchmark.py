"""Latency / throughput benchmark of the onboard models (evidence for the FPS budget).

Measures ONNX Runtime latency of TerrainNet (v1 and v2 graphs) and the PyTorch
person detector on *this* machine's CPU, plus the mapping stack's per-scan cost.
Jetson Nano numbers must be measured on the board (trtexec / jetson-inference);
this gives the desktop reference and the relative cost of each component.

Run:
    python src/benchmark.py
"""

import json
import sys
import time

import numpy as np

import config

sys.path.insert(0, str(config.ROOT_DIR))


def time_fn(fn, n=50, warmup=5):
    for _ in range(warmup):
        fn()
    t = []
    for _ in range(n):
        t0 = time.perf_counter()
        fn()
        t.append(time.perf_counter() - t0)
    return {"mean_ms": 1000 * float(np.mean(t)), "p95_ms": 1000 * float(np.percentile(t, 95)),
            "fps": float(1 / np.mean(t))}


def main():
    import onnxruntime as ort

    res = {"cpu_threads_onnxruntime": "default"}
    x = np.random.rand(1, 3, 224, 224).astype(np.float32)
    for tag, path in (("terrainnet_v1_onnx", config.OUTPUTS_DIR / "onnx" / "terrain_model.onnx"),
                      ("terrainnet_v2_onnx", config.OUTPUTS_DIR / "terrain_v2" / "onnx" / "terrain_model.onnx")):
        if path.exists():
            s = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"])
            res[tag] = time_fn(lambda: s.run(None, {"image": x}))

    try:
        from PIL import Image
        from person_detector import PersonDetector
        det = PersonDetector()
        img = Image.fromarray((np.random.rand(256, 256, 3) * 255).astype(np.uint8))
        res["person_detector_torch"] = time_fn(lambda: det(img), n=20)
    except Exception as exc:  # weights download may be unavailable offline
        res["person_detector_torch"] = f"skipped: {exc}"

    from morphobot.config import load_config
    from morphobot.mapping.voxel_map import VoxelMap
    from morphobot.sim.robot import SimRobot
    from morphobot.sim.sensors import Lidar2D
    from morphobot.sim.world import World
    cfg = load_config()
    w = World.collapsed_building()
    L = cfg.sensors.lidar
    lid = Lidar2D("front", L.front.xyz, L.front.rpy)
    r = SimRobot(cfg, w, -6.0, 0.0)
    vm = VoxelMap(cfg.mapping)
    T = r.body.T()
    scan = lid.scan(w, T, 0.0)
    res["voxel_insert_per_scan"] = time_fn(lambda: vm.insert_scan(scan, T @ lid.T_base_sensor), n=100)

    out = config.OUTPUTS_DIR / "benchmark.json"
    out.write_text(json.dumps(res, indent=2))
    print(json.dumps(res, indent=2))


if __name__ == "__main__":
    main()
