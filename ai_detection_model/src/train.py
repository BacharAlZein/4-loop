"""Step 5: training loop (report IV.1.3, upgraded for v2).

v1: Adam lr=0.01, CrossEntropyLoss, 15 epochs, frozen backbone.
v2: AdamW with two parameter groups (head 1e-3, last 4 backbone blocks 1e-4),
    cosine-annealed LR, class-weighted CrossEntropy with label smoothing 0.05,
    early stopping on validation loss (patience 5).  Label smoothing keeps the
    logits from saturating, which is what makes the later temperature
    calibration -- and therefore the 85 % gate -- meaningful.

Saves the best checkpoint (lowest val loss for v2, best val acc for v1),
a JSON training history and a training-curve plot (report Figure 4).

Run:
    python src/train.py
"""

import json
import time

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import torch
import torch.nn as nn
import torch.optim as optim

import config
from dataset import class_weights, get_dataloader
from model import build_model, param_groups


def run_epoch(model, loader, criterion, optimizer, device, train: bool):
    model.train(mode=train)
    total_loss, total_correct, total_samples = 0.0, 0, 0
    context = torch.enable_grad() if train else torch.no_grad()
    with context:
        for images, labels in loader:
            images, labels = images.to(device), labels.to(device)
            if train:
                optimizer.zero_grad()
            outputs = model(images)
            loss = criterion(outputs, labels)
            if train:
                loss.backward()
                optimizer.step()
            total_loss += loss.item() * images.size(0)
            total_correct += (outputs.argmax(dim=1) == labels).sum().item()
            total_samples += images.size(0)
    return total_loss / total_samples, total_correct / total_samples


def main():
    torch.manual_seed(config.SPLIT_SEED)
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    print(f"TerrainNet {config.VERSION} -- training on {device}")

    train_loader, train_ds = get_dataloader("train", num_workers=4 if config.VERSION != "v1" else 0)
    val_loader, val_ds = get_dataloader("val")
    print(f"train images: {len(train_ds)}, val images: {len(val_ds)}")

    model = build_model(freeze_backbone=True).to(device)
    trainable = sum(p.numel() for p in model.parameters() if p.requires_grad)
    print(f"trainable parameters: {trainable:,}")

    if config.VERSION == "v1":
        criterion = nn.CrossEntropyLoss()
        optimizer = optim.Adam(filter(lambda p: p.requires_grad, model.parameters()), lr=config.LEARNING_RATE)
        scheduler = None
    else:
        criterion = nn.CrossEntropyLoss(weight=class_weights(train_ds).to(device),
                                        label_smoothing=config.LABEL_SMOOTHING)
        optimizer = optim.AdamW(param_groups(model), weight_decay=config.WEIGHT_DECAY)
        scheduler = optim.lr_scheduler.CosineAnnealingLR(optimizer, T_max=config.NUM_EPOCHS)
    eval_criterion = nn.CrossEntropyLoss()  # unweighted, for model selection

    history = {"train_loss": [], "train_acc": [], "val_loss": [], "val_acc": [], "lr": []}
    best_score, best_epoch, bad_epochs = None, 0, 0

    for d in (config.CHECKPOINTS_DIR, config.PLOTS_DIR, config.METRICS_DIR):
        d.mkdir(parents=True, exist_ok=True)

    for epoch in range(1, config.NUM_EPOCHS + 1):
        start = time.time()
        train_loss, train_acc = run_epoch(model, train_loader, criterion, optimizer, device, train=True)
        val_loss, val_acc = run_epoch(model, val_loader, eval_criterion, optimizer, device, train=False)
        lr_now = optimizer.param_groups[0]["lr"]
        if scheduler is not None:
            scheduler.step()

        for k, v in zip(history, (train_loss, train_acc, val_loss, val_acc, lr_now)):
            history[k].append(v)

        print(f"Epoch {epoch:2d}/{config.NUM_EPOCHS} | train_loss={train_loss:.4f} train_acc={train_acc:.4f} "
              f"| val_loss={val_loss:.4f} val_acc={val_acc:.4f} | lr={lr_now:.1e} | {time.time() - start:.1f}s",
              flush=True)

        # v1 selected by accuracy (as in FYP1); v2 by loss, which tracks calibration too
        score = val_acc if config.VERSION == "v1" else -val_loss
        if best_score is None or score > best_score:
            best_score, best_epoch, bad_epochs = score, epoch, 0
            torch.save({"model_state_dict": model.state_dict(), "val_acc": val_acc, "val_loss": val_loss,
                        "epoch": epoch, "class_names": config.CLASS_NAMES, "version": config.VERSION},
                       config.BEST_CHECKPOINT_PATH)
            print(f"  -> new best, saved to {config.BEST_CHECKPOINT_PATH}", flush=True)
        else:
            bad_epochs += 1
            if config.EARLY_STOP_PATIENCE and bad_epochs >= config.EARLY_STOP_PATIENCE:
                print(f"Early stopping: no improvement for {bad_epochs} epochs")
                break

    history["best_epoch"] = best_epoch
    (config.METRICS_DIR / "train_history.json").write_text(json.dumps(history, indent=2))
    plot_curves(history)
    print(f"\nBest epoch: {best_epoch}  checkpoint: {config.BEST_CHECKPOINT_PATH}")


def plot_curves(history):
    epochs = range(1, len(history["train_acc"]) + 1)
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.2))
    for ax, key, title in ((axes[0], "acc", "Accuracy"), (axes[1], "loss", "Cross-entropy loss")):
        ax.plot(epochs, history[f"train_{key}"], color="#2a78d6", lw=2, label="Training")
        ax.plot(epochs, history[f"val_{key}"], color="#eb6834", lw=2, label="Validation")
        ax.axvline(history.get("best_epoch", 0), color="#52514e", lw=1, ls=":", label="Best epoch")
        ax.set_title(f"MobileNetV2 {config.VERSION}: {title} per epoch")
        ax.set_xlabel("Epoch")
        ax.spines[["top", "right"]].set_visible(False)
        ax.grid(alpha=0.25)
        ax.legend(frameon=False)
    out_path = config.PLOTS_DIR / "accuracy_curve.png"
    fig.savefig(out_path, dpi=150, bbox_inches="tight")
    plt.close(fig)
    print(f"Saved training curves to {out_path}")


if __name__ == "__main__":
    main()
