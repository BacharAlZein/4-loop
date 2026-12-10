"""Detection / frame-level metrics for the person (victim) detector.

* AP@0.5   : PASCAL-VOC style all-point interpolated average precision of person boxes at IoU >= 0.5.
* frame-level: the mission uses P(person) = the best person score in a frame against the 80 % gate, so each
  frame is also scored as a binary decision (survivor visible or not): ROC-AUC, and the true-positive and
  false-positive rates at the gate.
"""

from __future__ import annotations

import numpy as np


def iou(a, b) -> np.ndarray:
    """IoU matrix between boxes a [N,4] and b [M,4] (x0, y0, x1, y1)."""
    a, b = np.asarray(a, float).reshape(-1, 4), np.asarray(b, float).reshape(-1, 4)
    if not len(a) or not len(b):
        return np.zeros((len(a), len(b)))
    x0 = np.maximum(a[:, None, 0], b[None, :, 0])
    y0 = np.maximum(a[:, None, 1], b[None, :, 1])
    x1 = np.minimum(a[:, None, 2], b[None, :, 2])
    y1 = np.minimum(a[:, None, 3], b[None, :, 3])
    inter = np.clip(x1 - x0, 0, None) * np.clip(y1 - y0, 0, None)
    area = lambda z: (z[:, 2] - z[:, 0]) * (z[:, 3] - z[:, 1])  # noqa: E731
    return inter / (area(a)[:, None] + area(b)[None, :] - inter + 1e-9)


def average_precision(preds: list[dict], gts: list[list], thr: float = 0.5) -> dict:
    """preds[i] = {"boxes": [K,4], "scores": [K]}, gts[i] = [[x0,y0,x1,y1], ...] for image i."""
    n_gt = sum(len(g) for g in gts)
    dets = []
    for i, p in enumerate(preds):
        for b, s in zip(p["boxes"], p["scores"]):
            dets.append((float(s), i, b))
    dets.sort(key=lambda d: -d[0])
    used = [np.zeros(len(g), bool) for g in gts]
    tp = np.zeros(len(dets))
    for k, (s, i, b) in enumerate(dets):
        if len(gts[i]):
            o = iou([b], gts[i])[0]
            j = int(o.argmax())
            if o[j] >= thr and not used[i][j]:
                used[i][j] = True
                tp[k] = 1
    if n_gt == 0:
        return {"ap": float("nan"), "n_gt": 0}
    ctp, cfp = np.cumsum(tp), np.cumsum(1 - tp)
    rec = ctp / n_gt
    prec = ctp / np.maximum(ctp + cfp, 1e-9)
    mrec = np.concatenate([[0], rec, [1]])
    mpre = np.concatenate([[0], prec, [0]])
    for k in range(len(mpre) - 2, -1, -1):
        mpre[k] = max(mpre[k], mpre[k + 1])
    idx = np.where(mrec[1:] != mrec[:-1])[0]
    ap = float(np.sum((mrec[idx + 1] - mrec[idx]) * mpre[idx + 1]))
    return {"ap": ap, "n_gt": int(n_gt), "max_recall": float(rec[-1]) if len(rec) else 0.0}


def recall_at(preds, gts, score_thr: float, iou_thr: float = 0.5) -> dict:
    """Box recall / precision of detections with score >= score_thr (the 80 % gate)."""
    tp = fp = 0
    n_gt = sum(len(g) for g in gts)
    for p, g in zip(preds, gts):
        keep = [b for b, s in zip(p["boxes"], p["scores"]) if s >= score_thr]
        used = np.zeros(len(g), bool)
        for b in keep:
            if len(g):
                o = iou([b], g)[0]
                j = int(o.argmax())
                if o[j] >= iou_thr and not used[j]:
                    used[j] = True
                    tp += 1
                    continue
            fp += 1
    return {"recall": tp / n_gt if n_gt else float("nan"), "precision": tp / (tp + fp) if tp + fp else float("nan"),
            "tp": tp, "fp": fp, "n_gt": n_gt}


def frame_level(scores, positive, gate: float = 0.80) -> dict:
    """scores = best person score per frame, positive = survivor visible (bool)."""
    s, y = np.asarray(scores, float), np.asarray(positive, bool)
    out = {"n_pos": int(y.sum()), "n_neg": int((~y).sum())}
    if y.any() and (~y).any():
        order = np.argsort(-s)
        ys = y[order]
        tpr = np.concatenate([[0], np.cumsum(ys) / ys.sum()])
        fpr = np.concatenate([[0], np.cumsum(~ys) / (~ys).sum()])
        out["auc"] = float(np.trapezoid(tpr, fpr)) if hasattr(np, "trapezoid") else float(np.trapz(tpr, fpr))
    out["tpr_at_gate"] = float((s[y] >= gate).mean()) if y.any() else float("nan")
    out["fpr_at_gate"] = float((s[~y] >= gate).mean()) if (~y).any() else float("nan")
    return out
