"""Detector evaluation helpers on top of src/det_metrics.py, with `ignore` regions.

A sliver of a survivor (a foot round a corner) is neither required nor forbidden: ground-truth boxes flagged
`ignore` are removed, and so are detections that mostly lie on one of them, before AP / recall are computed.
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))
from det_metrics import average_precision, frame_level, iou, recall_at  # noqa: E402,F401


def _ioa(dets: np.ndarray, region: np.ndarray) -> np.ndarray:
    """Fraction of each detection's area inside each region [N,M]."""
    if not len(dets) or not len(region):
        return np.zeros((len(dets), len(region)))
    x0 = np.maximum(dets[:, None, 0], region[None, :, 0])
    y0 = np.maximum(dets[:, None, 1], region[None, :, 1])
    x1 = np.minimum(dets[:, None, 2], region[None, :, 2])
    y1 = np.minimum(dets[:, None, 3], region[None, :, 3])
    inter = np.clip(x1 - x0, 0, None) * np.clip(y1 - y0, 0, None)
    area = (dets[:, 2] - dets[:, 0]) * (dets[:, 3] - dets[:, 1])
    return inter / (area[:, None] + 1e-9)


def apply_ignore(preds: list[dict], recs: list[dict]) -> tuple[list[dict], list[list]]:
    """preds[i] = {"boxes", "scores"}; recs[i] has "boxes" and optional "ignore" flags.
    Returns (preds without detections on ignored boxes, ground-truth boxes that count)."""
    out_p, out_g = [], []
    for p, r in zip(preds, recs):
        flags = r.get("ignore") or [False] * len(r["boxes"])
        gt = [b for b, f in zip(r["boxes"], flags) if not f]
        ign = np.asarray([b for b, f in zip(r["boxes"], flags) if f], float).reshape(-1, 4)
        boxes, scores = np.asarray(p["boxes"], float).reshape(-1, 4), np.asarray(p["scores"], float)
        if len(ign) and len(boxes):
            # a detection is "on" an ignored sliver if it mostly lies inside it and matches no counted box
            on_ign = (_ioa(boxes, ign).max(1) > 0.5) | (iou(boxes, ign).max(1) > 0.3)
            if gt:
                on_ign &= iou(boxes, np.asarray(gt, float)).max(1) < 0.5
            boxes, scores = boxes[~on_ign], scores[~on_ign]
        out_p.append({"boxes": boxes, "scores": scores})
        out_g.append(gt)
    return out_p, out_g


def best_scores(preds) -> list[float]:
    return [float(np.max(p["scores"])) if len(p["scores"]) else 0.0 for p in preds]


def summary(preds: list[dict], recs: list[dict], gate: float = 0.80) -> dict:
    """AP@0.5, box recall/precision at the gate, and the frame-level decision (survivor in view or not)."""
    p, g = apply_ignore(preds, recs)
    ap = average_precision(p, g)
    rc = recall_at(p, g, gate)
    pos = [len(x) > 0 for x in g]
    # frames whose only person is an ignored sliver are left out of the frame-level decision
    keep = [i for i, r in enumerate(recs) if pos[i] or not any(r.get("ignore") or [])]
    fl = frame_level([best_scores(p)[i] for i in keep], [pos[i] for i in keep], gate)
    return {"ap50": ap["ap"], "max_recall": ap.get("max_recall"), "n_gt": ap["n_gt"], "gate": gate,
            "box_recall": rc["recall"], "box_precision": rc["precision"], "fp_boxes": rc["fp"],
            "frame_auc": fl.get("auc"), "frame_tpr": fl["tpr_at_gate"], "frame_fpr": fl["fpr_at_gate"],
            "frames_pos": fl["n_pos"], "frames_neg": fl["n_neg"]}


def choose_gate(preds, recs, max_fpr: float = 0.01, lo: float = 0.5) -> dict:
    """Lowest gate >= lo whose frame-level false-alarm rate is <= max_fpr (chosen on validation, never test)."""
    p, g = apply_ignore(preds, recs)
    s = np.asarray(best_scores(p))
    pos = np.asarray([len(x) > 0 for x in g])
    neg_ok = np.asarray([not any(r.get("ignore") or []) for r in recs]) & ~pos
    for gate in np.arange(lo, 0.995, 0.01):
        fpr = float((s[neg_ok] >= gate).mean()) if neg_ok.any() else 0.0
        if fpr <= max_fpr:
            return {"gate": round(float(gate), 2), "frame_fpr": fpr, "frame_tpr": float((s[pos] >= gate).mean()),
                    "rule": f"lowest gate >= {lo} with frame FPR <= {max_fpr:.0%} on validation"}
    return {"gate": 0.99, "rule": "no gate met the FPR target"}
