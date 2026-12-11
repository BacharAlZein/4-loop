"""Step 3: PyTorch Dataset/DataLoader for the Driveable / Impassable task.

v1 preprocessing (report IV.1.1): 224x224 resize, horizontal flip, ImageNet
normalisation.

v2 adds augmentations that model what the onboard camera actually sees in a
collapsed building (sim: dust shader on every surface, dim interior light,
body pitching in crouch / crawl / wheelie):
  * RandomResizedCrop  -> different distances to the obstacle
  * small RandomRotation -> body pitch / roll while crawling or kneeling
  * ColorJitter + RandomGrayscale -> low light, dust-washed colours
  * GaussianBlur -> dust haze / motion blur
v3 adds sensor noise and random erasing (dust on the lens, partial occlusion), and mixes the real photos with
the sim's rendered onboard-camera frames (config.SIM_TERRAIN_DIR) for train and val.  The test split stays
real-only so all versions are compared on the same images.
Validation/test get no augmentation.
"""

from collections import Counter

import torch
from torch.utils.data import ConcatDataset, DataLoader
from torchvision import transforms
from torchvision.datasets import ImageFolder

import config

_normalize = transforms.Normalize(mean=config.IMAGENET_MEAN, std=config.IMAGENET_STD)

class AddGaussianNoise:
    """Camera sensor noise in [0,1] pixel units (low light raises it)."""

    def __init__(self, sigma=(0.01, 0.06)):
        self.sigma = sigma

    def __call__(self, x):
        s = torch.empty(1).uniform_(*self.sigma).item()
        return (x + torch.randn_like(x) * s).clamp(0, 1)


if config.STRONG_AUGMENT:
    _ops = [
        transforms.RandomResizedCrop(config.IMAGE_SIZE, scale=(0.6, 1.0), ratio=(0.8, 1.25)),
        transforms.RandomHorizontalFlip(p=0.5),
        transforms.RandomRotation(degrees=8),
        transforms.ColorJitter(brightness=0.4, contrast=0.4, saturation=0.3, hue=0.03),
        transforms.RandomGrayscale(p=0.1),
        transforms.RandomApply([transforms.GaussianBlur(kernel_size=5, sigma=(0.1, 2.0))], p=0.25),
        transforms.ToTensor(),
    ]
    if getattr(config, "SENSOR_AUGMENT", False):
        _ops.append(transforms.RandomApply([AddGaussianNoise()], p=0.3))
    _ops.append(_normalize)
    if getattr(config, "SENSOR_AUGMENT", False):
        _ops.append(transforms.RandomErasing(p=0.25, scale=(0.02, 0.12), ratio=(0.3, 3.0), value=0))
    train_transform = transforms.Compose(_ops)
else:
    train_transform = transforms.Compose([
        transforms.Resize((config.IMAGE_SIZE, config.IMAGE_SIZE)),
        transforms.RandomHorizontalFlip(p=0.5),
        transforms.ToTensor(),
        _normalize,
    ])

eval_transform = transforms.Compose([
    transforms.Resize((config.IMAGE_SIZE, config.IMAGE_SIZE)),
    transforms.ToTensor(),
    _normalize,
])


def _check_class_order(dataset: ImageFolder):
    # ImageFolder assigns indices alphabetically. "driveable" < "impassable",
    # so this should already match config.CLASS_NAMES. Fail loudly otherwise.
    if dataset.classes != config.CLASS_NAMES:
        raise ValueError(
            f"ImageFolder class order {dataset.classes} does not match "
            f"config.CLASS_NAMES {config.CLASS_NAMES}. Check folder names under {dataset.root}."
        )


def targets_of(dataset) -> list:
    if isinstance(dataset, ConcatDataset):
        return [t for d in dataset.datasets for t in targets_of(d)]
    return list(dataset.targets)


def class_weights(dataset) -> torch.Tensor:
    """Inverse-frequency weights for CrossEntropyLoss (v2 set is ~58/42)."""
    counts = Counter(targets_of(dataset))
    total = sum(counts.values())
    w = [total / (len(counts) * counts[i]) for i in range(len(config.CLASS_NAMES))]
    return torch.tensor(w, dtype=torch.float32)


def get_dataloader(split: str, batch_size: int = config.BATCH_SIZE, shuffle: bool | None = None,
                   root=None, num_workers: int = 0, mix_sim: bool | None = None):
    """split: 'train', 'val', or 'test'.  root overrides the processed-data dir.

    mix_sim (default: v3 for train/val): concatenate the sim frames of the same split."""
    base = config.DATA_PROCESSED_DIR if root is None else root
    split_dirs = {"train": base / "train", "val": base / "val", "test": base / "test"}
    if split not in split_dirs:
        raise ValueError(f"split must be one of {list(split_dirs)}, got {split!r}")

    transform = train_transform if split == "train" else eval_transform
    dataset = ImageFolder(root=str(split_dirs[split]), transform=transform)
    _check_class_order(dataset)
    if mix_sim is None:
        mix_sim = getattr(config, "MIX_SIM", False) and root is None and split in ("train", "val")
    if mix_sim:
        sim = ImageFolder(root=str(config.SIM_TERRAIN_DIR / split), transform=transform)
        _check_class_order(sim)
        dataset = ConcatDataset([dataset, sim])
        dataset.targets = targets_of(dataset)

    if shuffle is None:
        shuffle = split == "train"

    loader = DataLoader(dataset, batch_size=batch_size, shuffle=shuffle, num_workers=num_workers,
                        persistent_workers=num_workers > 0)
    return loader, dataset


if __name__ == "__main__":
    loader, dataset = get_dataloader("train")
    images, labels = next(iter(loader))
    print("version:", config.VERSION)
    print("classes:", dataset.classes)
    print("train images:", len(dataset), "class weights:", class_weights(dataset).tolist())
    print("batch image shape:", tuple(images.shape))
    print("label distribution in this batch:", {c: int((labels == i).sum()) for i, c in enumerate(dataset.classes)})
