"""Step 4: MobileNetV2 transfer-learning architecture (TerrainNet).

v1 (report IV.1.2): ImageNet-pretrained MobileNetV2, whole backbone frozen,
final Linear replaced by a 2-output head (0 = driveable, 1 = impassable).

v2: same network and the same 2-class softmax (Eq. 9), so the report's
mathematics and the sim's "MOBILENETV2 · P(IMPASSABLE)" gauge are unchanged,
but the last `UNFREEZE_LAST_BLOCKS` inverted-residual blocks are fine-tuned
with a 10x smaller learning rate.  Those blocks encode high-level scene
layout (walls, piles, corridors), which is exactly what differs between the
ImageNet domain and a collapsed building.  The early blocks (edges,
textures) stay frozen, which keeps the parameter count being trained small
enough for the ~2,600-image dataset.

Inference cost is identical to v1 (fine-tuning does not change the graph):
~300 M MACs per 224x224 frame.

Trained with CrossEntropyLoss on raw logits.  Callers that need a calibrated
confidence apply softmax(logits / T) with the temperature T written by
calibrate.py (outputs/terrain_v2/metrics/calibration.json).
"""

import torch.nn as nn
from torchvision.models import MobileNet_V2_Weights, mobilenet_v2

import config


def build_model(freeze_backbone: bool = True, unfreeze_last_blocks: int | None = None,
                pretrained: bool = True) -> nn.Module:
    weights = MobileNet_V2_Weights.IMAGENET1K_V1 if pretrained else None
    model = mobilenet_v2(weights=weights)

    if unfreeze_last_blocks is None:
        unfreeze_last_blocks = config.UNFREEZE_LAST_BLOCKS

    if freeze_backbone:
        for param in model.features.parameters():
            param.requires_grad = False
        if unfreeze_last_blocks > 0:
            for block in model.features[-unfreeze_last_blocks:]:
                for param in block.parameters():
                    param.requires_grad = True

    in_features = model.classifier[1].in_features  # 1280
    model.classifier = nn.Sequential(
        nn.Dropout(p=config.DROPOUT),
        nn.Linear(in_features, len(config.CLASS_NAMES)),
    )
    return model


def param_groups(model: nn.Module):
    """Head at LEARNING_RATE, unfrozen backbone blocks at BACKBONE_LR."""
    head = [p for p in model.classifier.parameters() if p.requires_grad]
    backbone = [p for p in model.features.parameters() if p.requires_grad]
    groups = [{"params": head, "lr": config.LEARNING_RATE}]
    if backbone:
        groups.append({"params": backbone, "lr": getattr(config, "BACKBONE_LR", config.LEARNING_RATE)})
    return groups


if __name__ == "__main__":
    import torch

    model = build_model()
    trainable = sum(p.numel() for p in model.parameters() if p.requires_grad)
    total = sum(p.numel() for p in model.parameters())
    print(f"version {config.VERSION}: trainable params {trainable:,} / {total:,}")
    out = model(torch.randn(1, 3, config.IMAGE_SIZE, config.IMAGE_SIZE))
    print("output shape:", tuple(out.shape))
