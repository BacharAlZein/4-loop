"""Step 2: build the Driveable / Impassable dataset from Places365.

Downloads the Places365 'val' split (small=True, resized images, ~501MB,
100 images/category across all 365 categories), filters it down to the
categories listed in config.py, and copies the matching files into
<processed>/{train,val,test}/{driveable,impassable}/ using a seeded
80/10/10 split.

v2 note: images that already belong to the v1 dataset keep *their v1 split*.
Only the new indoor / rubble categories are split fresh.  This means no v1
training image can end up in the v2 test set, so evaluating the v1 checkpoint
on the v2 test set is a fair (leak-free) before/after comparison.

Run:
    python src/prepare_dataset.py                       # builds v2 (default)
    TERRAIN_MODEL_VERSION=v1 python src/prepare_dataset.py
"""

import random
import shutil
from collections import defaultdict
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from torchvision.datasets import Places365

import config

SPLITS = ("train", "val", "test")


def download_places365_val():
    print(f"Downloading/locating Places365 'val' split (small=True) into {config.DATA_RAW_DIR} ...")
    config.DATA_RAW_DIR.mkdir(parents=True, exist_ok=True)
    dataset = Places365(root=str(config.DATA_RAW_DIR), split="val", small=True, download=True)
    print(f"Places365 val split ready: {len(dataset)} total images across all 365 categories.")
    return dataset


def collect_matching_files(dataset):
    """Return {label_name: [(src_path, category_name), ...]}."""
    index_to_class = {}
    for idx, name in config.PLACES365_DRIVEABLE.items():
        index_to_class[idx] = ("driveable", name)
    for idx, name in config.PLACES365_IMPASSABLE.items():
        index_to_class[idx] = ("impassable", name)

    matches = defaultdict(list)
    for path, target in dataset.imgs:
        if target in index_to_class:
            label_name, category_name = index_to_class[target]
            matches[label_name].append((path, category_name))
    return matches


def _dest_name(src_path, category_name):
    return f"{category_name.replace('/', '-')}_{Path(src_path).name}"


def load_v1_assignment():
    """{dest_file_name: split} for every image already in the v1 dataset."""
    assignment = {}
    if config.VERSION == "v1" or not config.DATA_PROCESSED_V1_DIR.exists():
        return assignment
    for split in SPLITS:
        for label in config.CLASS_NAMES:
            folder = config.DATA_PROCESSED_V1_DIR / split / label
            if folder.exists():
                for f in folder.iterdir():
                    assignment[f.name] = split
    return assignment


def split_and_copy(matches):
    random.seed(config.SPLIT_SEED)
    v1_assignment = load_v1_assignment()
    if v1_assignment:
        print(f"Preserving v1 split for {len(v1_assignment)} images already in data/processed/")

    counts = {s: {} for s in SPLITS}
    per_category = defaultdict(lambda: defaultdict(int))

    for label_name, items in matches.items():
        fixed = {s: [] for s in SPLITS}
        fresh = []
        for src, cat in items:
            name = _dest_name(src, cat)
            if name in v1_assignment:
                fixed[v1_assignment[name]].append((src, cat))
            else:
                fresh.append((src, cat))

        # stratify the fresh split per category so every new scene type shows
        # up in train, val and test
        by_cat = defaultdict(list)
        for src, cat in fresh:
            by_cat[cat].append((src, cat))
        for cat in sorted(by_cat):
            cat_items = by_cat[cat]
            random.shuffle(cat_items)
            n = len(cat_items)
            n_train = int(n * config.TRAIN_SPLIT)
            n_val = int(n * config.VAL_SPLIT)
            fixed["train"] += cat_items[:n_train]
            fixed["val"] += cat_items[n_train:n_train + n_val]
            fixed["test"] += cat_items[n_train + n_val:]

        for split_name, split_list in fixed.items():
            dest_dir = config.DATA_PROCESSED_DIR / split_name / label_name
            dest_dir.mkdir(parents=True, exist_ok=True)
            for src_path, category_name in split_list:
                dst = dest_dir / _dest_name(src_path, category_name)
                if not dst.exists():
                    shutil.copy2(src_path, dst)
                per_category[split_name][category_name] += 1
            counts[split_name][label_name] = len(split_list)

    return counts, per_category


def plot_class_distribution(matches):
    config.PLOTS_DIR.mkdir(parents=True, exist_ok=True)
    labels = list(config.CLASS_NAMES)
    values = [len(matches[label]) for label in labels]

    fig, ax = plt.subplots(figsize=(6, 5))
    bars = ax.bar([l.capitalize() for l in labels], values, color=["#2a78d6", "#eb6834"], width=0.55)
    ax.set_title(f"Dataset class distribution ({config.VERSION})")
    ax.set_ylabel("Number of images")
    ax.spines[["top", "right"]].set_visible(False)
    ax.grid(axis="y", alpha=0.25)
    for b, v in zip(bars, values):
        ax.text(b.get_x() + b.get_width() / 2, v + 5, str(v), ha="center", color="#0b0b0b")
    out_path = config.PLOTS_DIR / "dataset_class_distribution.png"
    fig.savefig(out_path, dpi=150, bbox_inches="tight")
    plt.close(fig)
    print(f"Saved class distribution plot to {out_path}")


def main():
    dataset = download_places365_val()
    matches = collect_matching_files(dataset)
    for label_name, items in matches.items():
        print(f"Pooled {len(items)} raw images for class '{label_name}'")

    plot_class_distribution(matches)
    counts, _ = split_and_copy(matches)

    print("\nFinal split counts:")
    for split_name, per_class in counts.items():
        print(f"  {split_name}: {per_class} (total {sum(per_class.values())})")


if __name__ == "__main__":
    main()
