"""Step 6a (v2): temperature-scaling calibration of P(impassable).

Why this step exists
--------------------
The transformation gate is "P(impassable) >= 0.85" (report IV.1.4, sim
"FYP1 MODEL · GATE 85 %").  A raw softmax is usually over-confident, so a
reported 0.85 might really be right only 70 % of the time -- the gate would
then fire on terrain the robot could have driven over.  Temperature scaling
(Guo et al., "On Calibration of Modern Neural Networks", ICML 2017) fits one
scalar T on the validation set so that

    p = softmax(z / T)                                           (Eq. 9')

minimises the validation negative log-likelihood.  T does not change the
argmax (accuracy is identical); it only makes the confidence honest.  We
report the Expected Calibration Error

    ECE = sum_b (|B_b| / n) * | acc(B_b) - conf(B_b) |            (10 bins)

before and after, and the operating point of the 85 % gate on the test set.

Run (after train.py):
    python src/calibrate.py
"""

import json

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import torch

import config
from dataset import get_dataloader
from evaluate import collect_logits, load_model


def fit_temperature(logits: torch.Tensor, labels: torch.Tensor) -> float:
    log_t = torch.zeros(1, requires_grad=True)
    opt = torch.optim.LBFGS([log_t], lr=0.05, max_iter=200)
    nll = torch.nn.CrossEntropyLoss()

    def closure():
        opt.zero_grad()
        loss = nll(logits / log_t.exp(), labels)
        loss.backward()
        return loss

    opt.step(closure)
    return float(log_t.exp().item())


def ece_score(probs_imp: np.ndarray, labels: np.ndarray, n_bins: int = 10):
    """ECE on the predicted-class confidence (standard definition)."""
    pred = (probs_imp >= 0.5).astype(int)
    conf = np.where(pred == 1, probs_imp, 1 - probs_imp)
    correct = (pred == labels).astype(float)
    bins = np.linspace(0.5, 1.0, n_bins + 1)
    ece, rows = 0.0, []
    for lo, hi in zip(bins[:-1], bins[1:]):
        m = (conf > lo) & (conf <= hi) if lo > 0.5 else (conf >= lo) & (conf <= hi)
        if m.sum() == 0:
            rows.append((lo, hi, 0, np.nan, np.nan))
            continue
        acc_b, conf_b = correct[m].mean(), conf[m].mean()
        ece += m.mean() * abs(acc_b - conf_b)
        rows.append((lo, hi, int(m.sum()), acc_b, conf_b))
    return float(ece), rows


def gate_analysis(probs_imp: np.ndarray, labels: np.ndarray, gate: float):
    imp, drv = labels == 1, labels == 0
    fire = probs_imp >= gate
    return {
        "gate": gate,
        "impassable_caught_at_gate": float(fire[imp].mean()) if imp.any() else None,   # recall @ gate
        "driveable_false_trigger_rate": float(fire[drv].mean()) if drv.any() else None,  # unnecessary transforms
        "precision_at_gate": float(labels[fire].mean()) if fire.any() else None,
        "n_fired": int(fire.sum()),
    }


def plot_reliability(rows_before, rows_after, out_path):
    fig, ax = plt.subplots(figsize=(5.4, 5))
    ax.plot([0.5, 1], [0.5, 1], color="#52514e", lw=1, ls=":", label="Perfect calibration")
    for rows, color, name in ((rows_before, "#eb6834", "Raw softmax"), (rows_after, "#2a78d6", "Temperature-scaled")):
        xs = [r[4] for r in rows if r[2] > 0]
        ys = [r[3] for r in rows if r[2] > 0]
        ax.plot(xs, ys, color=color, lw=2, marker="o", ms=6, label=name)
    ax.set_xlabel("Mean confidence in bin")
    ax.set_ylabel("Accuracy in bin")
    ax.set_title("Reliability diagram (test set)")
    ax.spines[["top", "right"]].set_visible(False)
    ax.grid(alpha=0.25)
    ax.legend(frameon=False, loc="upper left")
    fig.savefig(out_path, dpi=150, bbox_inches="tight")
    plt.close(fig)


def main():
    device = torch.device("cpu")
    model = load_model(config.BEST_CHECKPOINT_PATH, device)

    val_loader, _ = get_dataloader("val", shuffle=False)
    test_loader, _ = get_dataloader("test", shuffle=False)
    val_logits, val_labels = collect_logits(model, val_loader, device)
    test_logits, test_labels = collect_logits(model, test_loader, device)

    T = fit_temperature(val_logits, val_labels)
    print(f"Fitted temperature T = {T:.3f}")

    y = test_labels.numpy()
    p_raw = torch.softmax(test_logits, 1)[:, 1].numpy()
    p_cal = torch.softmax(test_logits / T, 1)[:, 1].numpy()
    ece_raw, rows_raw = ece_score(p_raw, y)
    ece_cal, rows_cal = ece_score(p_cal, y)
    print(f"Test ECE: raw {ece_raw:.4f} -> calibrated {ece_cal:.4f}")

    gate = config.IMPASSABLE_CONFIDENCE_THRESHOLD
    result = {
        "temperature": T,
        "test_ece_raw": ece_raw,
        "test_ece_calibrated": ece_cal,
        "gate_raw": gate_analysis(p_raw, y, gate),
        "gate_calibrated": gate_analysis(p_cal, y, gate),
        "gate_sweep_calibrated": [gate_analysis(p_cal, y, g) for g in (0.5, 0.6, 0.7, 0.8, 0.85, 0.9, 0.95)],
    }
    config.METRICS_DIR.mkdir(parents=True, exist_ok=True)
    config.CALIBRATION_PATH.write_text(json.dumps(result, indent=2))
    print(json.dumps(result["gate_calibrated"], indent=2))
    plot_reliability(rows_raw, rows_cal, config.PLOTS_DIR / "reliability_diagram.png")
    print(f"Saved {config.CALIBRATION_PATH} and reliability_diagram.png")


if __name__ == "__main__":
    main()
