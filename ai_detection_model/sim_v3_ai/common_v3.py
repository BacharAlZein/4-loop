"""Shared paths and imports for the v3-simulator feasibility study (sim_v3_ai/).

This folder reuses the Gazebo AI stack (sim_gz/ai) unchanged: it only imports from it. Nothing in sim_gz/,
morphobot/, src/ or the simulator sources is modified.
"""

from __future__ import annotations

import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent                  # .../ai_detection_model/sim_v3_ai
ROOT = HERE.parent                                      # .../ai_detection_model
REPO = ROOT.parent                                      # .../4-loop
SIM_GZ_AI = ROOT / "sim_gz" / "ai"
OUT = ROOT / "outputs" / "sim_v3_ai"

for p in (str(SIM_GZ_AI), str(ROOT), str(ROOT / "src")):
    if p not in sys.path:
        sys.path.insert(0, p)
