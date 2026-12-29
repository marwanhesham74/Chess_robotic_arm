"""Load the existing RF-DETR Small checkpoint and apply detection filtering."""

import os
from pathlib import Path

from PIL import Image

from .detection_stabilizer import NAMES

MODEL_PATH = Path(__file__).resolve().parent / "models" / "checkpoint_best_ema.pth"
NMS_THRESHOLD = 0.5


def load_model(checkpoint: Path = MODEL_PATH):
    """Load a materialized local checkpoint with remote retrieval disabled."""
    if not checkpoint.is_file():
        raise FileNotFoundError(f"Checkpoint missing: {checkpoint}. Run git lfs pull.")
    with checkpoint.open("rb") as weights:
        if weights.read(42).startswith(b"version https://git-lfs.github.com/spec/"):
            raise ValueError(f"Checkpoint is a Git LFS pointer: {checkpoint}. Run git lfs pull.")
    os.environ.setdefault("HF_HUB_OFFLINE", "1")
    os.environ.setdefault("TRANSFORMERS_OFFLINE", "1")
    from rfdetr import RFDETRSmall

    return RFDETRSmall.from_checkpoint(str(checkpoint))


def predict(model, rgb, threshold: float, **options):
    """Predict pixel-space detections from an RGB array."""
    return model.predict(Image.fromarray(rgb), threshold=threshold, **options)


def filter_detections(detections):
    """Suppress overlapping boxes even when their predicted classes differ."""
    return detections.with_nms(threshold=NMS_THRESHOLD, class_agnostic=True)


def class_name(model, cid):
    names = getattr(model, "class_names", NAMES)

    if isinstance(names, dict):
        return str(names.get(cid, cid))

    if 0 <= cid < len(names):
        return str(names[cid])

    return str(cid)
