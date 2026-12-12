import hashlib
import json
import math
import os
import random
import shutil
from pathlib import Path

from PIL import Image
from tqdm import tqdm


SCRIPT_DIR = Path(__file__).resolve().parent
REPO_ROOT = SCRIPT_DIR.parent
DEFAULT_FSOCO_DIR = Path.home() / "Downloads" / "fsoco_bounding_boxes_train"
FSOCO_DIR = Path(
    os.environ.get("FSOCO_DIR", str(DEFAULT_FSOCO_DIR))
).expanduser().resolve()
OUTPUT_DIR = REPO_ROOT / "data" / "yolo_format"
DATA_CONFIG_PATH = REPO_ROOT / "fsoco.yaml"
TRAIN_IMGSZ = 640
MIN_BOX_SIZE_PX = 3.0

# Collapse everything to the 3 runtime classes expected by cone_nav.
CLASS_MAP = {
    "blue_cone": 0,
    "blue": 0,
    "yellow_cone": 1,
    "yellow": 1,
    "orange_cone": 2,
    "large_orange_cone": 2,
    "big_orange": 2,
    "orange_big": 2,
    "orange": 2,
}

CLASS_NAMES = {
    0: "blue_cone",
    1: "yellow_cone",
    2: "orange_cone",
}

TRAIN_RATIO = 0.85


def supervisely_to_yolo(annotation, img_width, img_height):
    """Convert one Supervisely annotation into YOLO labels."""
    yolo_labels = []

    for obj in annotation.get("objects", []):
        if not isinstance(obj, dict) or not isinstance(obj.get("classTitle", ""), str):
            continue
        class_title = obj.get("classTitle", "").lower().replace(" ", "_")

        class_idx = None
        for key, idx in CLASS_MAP.items():
            if key in class_title:
                class_idx = idx
                break

        if class_idx is None:
            continue

        points = obj.get("points", {})
        if not isinstance(points, dict):
            continue
        exterior = points.get("exterior", [])
        if not isinstance(exterior, (list, tuple)) or len(exterior) < 2:
            continue

        try:
            x1, y1 = exterior[0]
            x2, y2 = exterior[1]
            if not all(math.isfinite(value) for value in (x1, y1, x2, y2)):
                continue
        except (TypeError, ValueError, OverflowError):
            continue
        x1 = max(0.0, min(img_width, x1))
        x2 = max(0.0, min(img_width, x2))
        y1 = max(0.0, min(img_height, y1))
        y2 = max(0.0, min(img_height, y2))

        x_center = ((x1 + x2) / 2.0) / img_width
        y_center = ((y1 + y2) / 2.0) / img_height
        box_width_px = abs(x2 - x1)
        box_height_px = abs(y2 - y1)
        width = box_width_px / img_width
        height = box_height_px / img_height

        resize_scale = TRAIN_IMGSZ / max(img_width, img_height)
        min_dim_px = min(box_width_px, box_height_px) * resize_scale
        if width > 0.0 and height > 0.0 and min_dim_px >= MIN_BOX_SIZE_PX:
            yolo_labels.append(
                f"{class_idx} {x_center:.6f} {y_center:.6f} {width:.6f} {height:.6f}"
            )

    return yolo_labels


def write_data_config():
    """Write fsoco.yaml in the repo root."""
    lines = [
        f"path: {json.dumps(str(OUTPUT_DIR), ensure_ascii=False)}",
        "train: train/images",
        "val: val/images",
        "",
        "names:",
    ]
    for class_idx, class_name in CLASS_NAMES.items():
        lines.append(f"  {class_idx}: {class_name}")

    DATA_CONFIG_PATH.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"Wrote dataset config: {DATA_CONFIG_PATH}")


def find_samples():
    """Discover image/annotation pairs in the FSOCO directory."""
    all_samples = []

    for team_dir in sorted(FSOCO_DIR.iterdir()):
        if not team_dir.is_dir():
            continue

        img_dir = team_dir / "img"
        ann_dir = team_dir / "ann"

        if not img_dir.is_dir() or not ann_dir.is_dir():
            img_dir = team_dir
            ann_dir = team_dir

        for img_path in sorted(img_dir.iterdir()):
            if not img_path.is_file() or img_path.suffix.lower() not in (".jpg", ".jpeg", ".png"):
                continue
            ann_path = ann_dir / f"{img_path.name}.json"
            if not ann_path.is_file():
                ann_path = ann_dir / f"{img_path.stem}.json"

            if ann_path.is_file():
                all_samples.append((img_path, ann_path))

    return all_samples


def reset_output_dirs():
    """Remove stale converted data and recreate the YOLO folder layout."""
    if OUTPUT_DIR.exists():
        shutil.rmtree(OUTPUT_DIR)

    for split in ("train", "val"):
        (OUTPUT_DIR / split / "images").mkdir(parents=True, exist_ok=True)
        (OUTPUT_DIR / split / "labels").mkdir(parents=True, exist_ok=True)


def convert_dataset():
    """Convert FSOCO into YOLO train/val folders inside this repo."""
    print("=" * 60)
    print("FSOCO -> YOLO Dataset Conversion")
    print("=" * 60)
    print(f"Source dataset: {FSOCO_DIR}")
    print(f"Output dataset: {OUTPUT_DIR}")
    print(f"Filtering boxes smaller than {MIN_BOX_SIZE_PX:.1f}px at imgsz={TRAIN_IMGSZ}")

    if not FSOCO_DIR.is_dir():
        print("\nDataset directory not found.")
        print(f"Expected location: {FSOCO_DIR}")
        print("Set FSOCO_DIR to override the source path.")
        raise FileNotFoundError(f"Dataset directory not found: {FSOCO_DIR}")

    all_samples = find_samples()

    print(f"Found {len(all_samples)} image-annotation pairs")
    if not all_samples:
        print("\nNo samples found. Expected a structure like:")
        print("  fsoco/")
        print("    team1/")
        print("      img/")
        print("      ann/")
        raise ValueError(f"No image-annotation pairs found in: {FSOCO_DIR}")

    if len(all_samples) < 2:
        print("\nAt least two image-annotation pairs are required for train/validation splits.")
        raise ValueError("At least two image-annotation pairs are required for train/validation splits.")

    reset_output_dirs()

    random.seed(42)
    random.shuffle(all_samples)

    split_idx = int(len(all_samples) * TRAIN_RATIO)
    train_samples = all_samples[:split_idx]
    val_samples = all_samples[split_idx:]

    print(f"Train: {len(train_samples)}, Val: {len(val_samples)}")

    stats = {"train": 0, "val": 0, "cones": 0, "errors": 0}
    for split, samples in (("train", train_samples), ("val", val_samples)):
        print(f"\nProcessing {split} set...")

        for img_path, ann_path in tqdm(samples):
            try:
                with Image.open(img_path) as img:
                    img_width, img_height = img.size

                with ann_path.open("r", encoding="utf-8") as handle:
                    annotation = json.load(handle)

                yolo_labels = supervisely_to_yolo(annotation, img_width, img_height)
                if not yolo_labels:
                    continue

                source_path = img_path.relative_to(FSOCO_DIR).as_posix()
                source_id = hashlib.sha256(source_path.encode("utf-8")).hexdigest()[:16]
                out_name = f"{img_path.stem}_{source_id}"
                out_img_path = OUTPUT_DIR / split / "images" / f"{out_name}{img_path.suffix.lower()}"
                out_label_path = OUTPUT_DIR / split / "labels" / f"{out_name}.txt"

                shutil.copy(img_path, out_img_path)
                out_label_path.write_text("\n".join(yolo_labels), encoding="ascii")

                stats[split] += 1
                stats["cones"] += len(yolo_labels)
            except Exception as exc:
                stats["errors"] += 1
                print(f"\nError processing {img_path}: {exc}")

    write_data_config()
    empty_splits = [split for split in ("train", "val") if stats[split] == 0]

    print(f"\n{'=' * 60}")
    print("Conversion finished with errors" if stats["errors"] or empty_splits else "Conversion complete")
    print(f"Train images: {stats['train']}")
    print(f"Val images: {stats['val']}")
    print(f"Total cones: {stats['cones']}")
    print(f"Output dataset: {OUTPUT_DIR}")
    print(f"Dataset config: {DATA_CONFIG_PATH}")
    print(f"{'=' * 60}")

    if stats["errors"]:
        raise RuntimeError(f"{stats['errors']} image-annotation pair(s) failed during conversion.")
    if empty_splits:
        raise RuntimeError(f"No usable images written for splits: {', '.join(empty_splits)}")


if __name__ == "__main__":
    convert_dataset()
