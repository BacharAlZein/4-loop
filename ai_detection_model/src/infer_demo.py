"""Step 8: camera-only inference demo of the transition gate (report Figure 6, FYP2 version).

Feeds a folder of images, or a video sampled frame-by-frame, through TerrainNet
(calibrated P(impassable)) and the temporal gate, and prints the Figure 6
decision.  FYP2 change: one frame above 85 % no longer transforms the robot --
the smoothed probability must stay above the gate for 4 consecutive frames,
and on the real robot the LiDAR must also have measured an obstacle taller
than 12 cm (see morphobot/decision/rules.py).  This script shows the camera
half of that rule in isolation.

Run:
    python src/infer_demo.py --source path/to/video.mp4                       # temporal gate on consecutive frames
    python src/infer_demo.py --source data/processed_v2/test/impassable --no-temporal
        # a folder of unrelated photos is not a frame sequence, so judge it per frame
    TERRAIN_MODEL_VERSION=v1 python src/infer_demo.py ...   # the FYP1 model
"""

import argparse
import sys
from pathlib import Path

from PIL import Image

import config

sys.path.insert(0, str(config.ROOT_DIR))
from morphobot.decision.temporal import TemporalGate  # noqa: E402
from morphobot.perception.terrain_net import TerrainNet  # noqa: E402

IMAGE_EXTENSIONS = {".jpg", ".jpeg", ".png", ".bmp"}
VIDEO_EXTENSIONS = {".mp4", ".avi", ".mov", ".mkv"}


def iter_images_from_folder(folder: Path):
    for path in sorted(folder.rglob("*")):
        if path.suffix.lower() in IMAGE_EXTENSIONS:
            yield path.name, Image.open(path)


def iter_frames_from_video(video_path: Path, sample_every_n: int = 2):
    import cv2  # optional dependency, only needed for video input

    cap = cv2.VideoCapture(str(video_path))
    idx = 0
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            if idx % sample_every_n == 0:
                yield f"frame_{idx:06d}", Image.fromarray(frame[:, :, ::-1])
            idx += 1
    finally:
        cap.release()


def main():
    parser = argparse.ArgumentParser(description="Terrain-passability inference demo (Figure 6)")
    parser.add_argument("--source", type=str, default=str(config.TEST_DIR))
    parser.add_argument("--model", type=str, default=str(config.ONNX_MODEL_PATH))
    parser.add_argument("--no-temporal", action="store_true", help="per-frame gate only (FYP1 behaviour)")
    args = parser.parse_args()

    if not Path(args.model).exists():
        raise FileNotFoundError(f"No ONNX model at {args.model}. Run export_onnx.py first.")
    net = TerrainNet(args.model)
    gate = TemporalGate(config.IMPASSABLE_CONFIDENCE_THRESHOLD)
    thr = config.IMPASSABLE_CONFIDENCE_THRESHOLD

    src = Path(args.source)
    if src.is_dir():
        frames = iter_images_from_folder(src)
    elif src.suffix.lower() in VIDEO_EXTENSIONS:
        frames = iter_frames_from_video(src)
    else:
        raise ValueError(f"--source must be a folder or a video file, got {src}")

    count = fired = 0
    for name, image in frames:
        p = net(image)
        q = p if args.no_temporal else gate.update(p)
        fire = q >= thr
        fired += fire
        tag = ("YES -> Halt Drive Motors -> (LiDAR confirms > 12 cm?) -> Rotate Servos 90 deg -> Start UAV Mode"
               if fire else "NO  -> stay in UGV Mode")
        print(f"[{name}] P(imp)={p * 100:5.1f} %  gated={q * 100:5.1f} %  > {thr * 100:.0f} %? {tag}")
        count += 1
    print(f"\nProcessed {count} frame(s); gate fired on {fired}" if count else f"No images under {src}")


if __name__ == "__main__":
    main()
