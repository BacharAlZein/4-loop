"""Step 6: test-set evaluation (report Figure 5 confusion matrix + v2 metrics).

Loads a checkpoint, runs it on the held-out test split, prints
accuracy / precision / recall / F1 / ROC-AUC, saves a confusion-matrix plot
and a metrics JSON.

    python src/evaluate.py                 # current version (v2 by default)
    python src/evaluate.py --compare-v1    # also score the FYP1 v1 checkpoint
                                           # on the *v2* test set (fair: the
                                           # v2 split preserves v1's splits)
"""

import argparse
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import torch
from sklearn.metrics import (accuracy_score, classification_report, confusion_matrix,
                             precision_recall_fscore_support, roc_auc_score)

import config
from dataset import get_dataloader
from model import build_model


def load_model(path, device):
    if not path.exists():
        raise FileNotFoundError(f"No checkpoint found at {path}. Run train.py first.")
    checkpoint = torch.load(path, map_location=device)
    model = build_model(freeze_backbone=True, pretrained=False).to(device)
    model.load_state_dict(checkpoint["model_state_dict"])
    model.eval()
    print(f"Loaded {path.name} ({checkpoint.get('version', 'v1')}) from epoch {checkpoint['epoch']} "
          f"(val_acc={checkpoint['val_acc']:.4f})")
    return model


def load_best_model(device):  # backwards-compatible name used by export_onnx.py
    return load_model(config.BEST_CHECKPOINT_PATH, device)


def collect_logits(model, loader, device):
    all_logits, all_labels = [], []
    with torch.no_grad():
        for images, labels in loader:
            all_logits.append(model(images.to(device)).cpu())
            all_labels.append(labels)
    return torch.cat(all_logits), torch.cat(all_labels)


def load_temperature() -> float:
    if config.CALIBRATION_PATH.exists():
        return float(json.loads(config.CALIBRATION_PATH.read_text())["temperature"])
    return 1.0


def metrics_for(logits, labels, temperature=1.0):
    y = labels.numpy()
    probs = torch.softmax(logits / temperature, 1)[:, 1].numpy()
    pred = (probs >= 0.5).astype(int)
    p, r, f, _ = precision_recall_fscore_support(y, pred, labels=[0, 1], zero_division=0)
    gate = config.IMPASSABLE_CONFIDENCE_THRESHOLD
    fire = probs >= gate
    return {
        "n": int(len(y)),
        "accuracy": float(accuracy_score(y, pred)),
        "precision": dict(zip(config.CLASS_NAMES, map(float, p))),
        "recall": dict(zip(config.CLASS_NAMES, map(float, r))),
        "f1": dict(zip(config.CLASS_NAMES, map(float, f))),
        "roc_auc": float(roc_auc_score(y, probs)),
        "confusion_matrix": confusion_matrix(y, pred, labels=[0, 1]).tolist(),
        "gate": gate,
        "impassable_caught_at_gate": float(fire[y == 1].mean()),
        "driveable_false_trigger_at_gate": float(fire[y == 0].mean()),
    }


def plot_confusion_matrix(cm, class_names, title, out_path):
    fig, ax = plt.subplots(figsize=(5.6, 4.8))
    ramp = matplotlib.colors.LinearSegmentedColormap.from_list("blue", ["#f0f5fc", "#86b6ef", "#256abf", "#0d366b"])
    im = ax.imshow(cm, cmap=ramp)
    ax.set_title(title)
    ax.set_xlabel("Predicted")
    ax.set_ylabel("Actual")
    ax.set_xticks(range(len(class_names)), [f"Predicted {c.capitalize()}" for c in class_names])
    ax.set_yticks(range(len(class_names)), [f"Actual {c.capitalize()}" for c in class_names])
    thresh = cm.max() / 2
    for i in range(cm.shape[0]):
        for j in range(cm.shape[1]):
            ax.text(j, i, str(cm[i, j]), ha="center", va="center",
                    color="white" if cm[i, j] > thresh else "#0b0b0b", fontsize=13)
    fig.colorbar(im, ax=ax)
    fig.savefig(out_path, dpi=150, bbox_inches="tight")
    plt.close(fig)
    print(f"Saved confusion matrix plot to {out_path}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--compare-v1", action="store_true",
                        help="also evaluate the FYP1 checkpoint on this version's test set")
    args = parser.parse_args()

    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    test_loader, test_ds = get_dataloader("test", shuffle=False)
    print(f"[{config.VERSION}] test images: {len(test_ds)}")

    model = load_best_model(device)
    logits, labels = collect_logits(model, test_loader, device)
    T = load_temperature()
    results = {config.VERSION: metrics_for(logits, labels, T), "temperature": T}

    pred = logits.argmax(1).numpy()
    print("\nClassification report:")
    print(classification_report(labels.numpy(), pred, target_names=config.CLASS_NAMES, digits=4))
    cm = np.array(results[config.VERSION]["confusion_matrix"])
    print("Confusion matrix (rows=actual, cols=predicted):\n", cm)

    config.PLOTS_DIR.mkdir(parents=True, exist_ok=True)
    config.METRICS_DIR.mkdir(parents=True, exist_ok=True)
    plot_confusion_matrix(cm, config.CLASS_NAMES, f"Confusion matrix: TerrainNet {config.VERSION} (test set)",
                          config.PLOTS_DIR / "confusion_matrix.png")

    if args.compare_v1 and config.VERSION != "v1":
        v1 = load_model(config.V1_CHECKPOINT_PATH, device)
        l1, _ = collect_logits(v1, test_loader, device)
        results["v1_on_same_test_set"] = metrics_for(l1, labels, 1.0)
        # break down by scene category: did v1 fail on the new indoor / rubble scenes?
        names = [p for p, _ in test_ds.samples]
        new_cats = {c.replace("/", "-") for c in
                    {**config.PLACES365_DRIVEABLE_V2_EXTRA, **config.PLACES365_IMPASSABLE_V2_EXTRA}.values()}
        is_new = np.array([any(Path(n).name.startswith(c + "_") for c in new_cats) for n in names])
        y = labels.numpy()
        for tag, mask in (("new_indoor_rubble_scenes", is_new), ("original_v1_scenes", ~is_new)):
            results[f"accuracy_{tag}"] = {
                "n": int(mask.sum()),
                "v1": float((l1.argmax(1).numpy()[mask] == y[mask]).mean()),
                config.VERSION: float((pred[mask] == y[mask]).mean()),
            }
        cm1 = np.array(results["v1_on_same_test_set"]["confusion_matrix"])
        plot_confusion_matrix(cm1, config.CLASS_NAMES, "Confusion matrix: FYP1 v1 on the v2 test set",
                              config.PLOTS_DIR / "confusion_matrix_v1_on_v2_test.png")

    out = config.METRICS_DIR / "test_metrics.json"
    out.write_text(json.dumps(results, indent=2))
    print(json.dumps({k: v for k, v in results.items() if k.startswith("accuracy_")}, indent=2))
    print(f"Saved metrics to {out}")


if __name__ == "__main__":
    main()
