"""Load configs/morphobot.yaml into attribute-access namespaces."""

from __future__ import annotations

from pathlib import Path
from types import SimpleNamespace

import yaml

ROOT_DIR = Path(__file__).resolve().parent.parent
DEFAULT_CONFIG = ROOT_DIR / "configs" / "morphobot.yaml"


def _ns(obj):
    if isinstance(obj, dict):
        # keep dicts whose keys are not identifiers (e.g. "drive>fly") as dicts
        if all(isinstance(k, str) and k.isidentifier() for k in obj):
            return SimpleNamespace(**{k: _ns(v) for k, v in obj.items()})
        return {k: _ns(v) for k, v in obj.items()}
    if isinstance(obj, list):
        return [_ns(v) for v in obj]
    return obj


def load_config(path: str | Path | None = None) -> SimpleNamespace:
    path = Path(path) if path else DEFAULT_CONFIG
    with open(path, "r", encoding="utf-8") as f:
        raw = yaml.safe_load(f)
    cfg = _ns(raw)
    cfg._raw = raw
    return cfg
