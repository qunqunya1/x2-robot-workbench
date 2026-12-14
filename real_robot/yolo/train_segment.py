"""Prepare an immutable data split and train plug/socket instance segmentation."""
from __future__ import annotations

import argparse
from collections import Counter
from datetime import datetime
import hashlib
import io
import json
import math
import os
from pathlib import Path
import random
import shutil

ROOT = Path(__file__).resolve().parent
(ROOT / "runtime_settings").mkdir(parents=True, exist_ok=True)
os.environ["YOLO_CONFIG_DIR"] = str(ROOT / "runtime_settings")
os.environ["YOLO_AUTOINSTALL"] = "False"
os.environ["WANDB_DISABLED"] = "true"


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def prepared_image_bytes(path, trim_jpeg_trailer=False):
    """Prepare Ultralytics-compatible image bytes without editing the source."""
    from PIL import Image, ImageOps
    raw = path.read_bytes()
    if path.suffix.lower() in {".jpg", ".jpeg"} and not raw.endswith(b"\xff\xd9"):
        if trim_jpeg_trailer:
            end = raw.rfind(b"\xff\xd9")
            if end < 0:
                raise ValueError(f"JPEG end marker missing: {path}")
            trimmed = raw[:end + 2]
            with Image.open(io.BytesIO(raw)) as original, Image.open(io.BytesIO(trimmed)) as copy:
                if original.size != copy.size or original.tobytes() != copy.tobytes():
                    raise ValueError(f"Trimming changes decoded JPEG pixels: {path}")
            return trimmed
        buffer = io.BytesIO()
        with Image.open(path) as opened:
            ImageOps.exif_transpose(opened).save(buffer, "JPEG", subsampling=0, quality=100)
        return buffer.getvalue()
    return raw


def frame_range(value):
    try:
        first, last = map(int, value.split(":"))
        if 1 <= first <= last:
            return range(first, last + 1)
    except ValueError:
        pass
    raise argparse.ArgumentTypeError("Expected FIRST:LAST using 1-based inclusive frame numbers")


def random_holdout_frames(frame_count, holdout_count, seed):
    """Draw one validation and one test frame from each chronological block."""
    if holdout_count < 1 or frame_count < 3 * holdout_count:
        raise ValueError("Each block needs at least three frames for train, validation, and test")
    rng = random.Random(seed)
    validation, test = [], []
    for block in range(holdout_count):
        start = block * frame_count // holdout_count + 1
        stop = (block + 1) * frame_count // holdout_count + 1
        val_frame, test_frame = rng.sample(range(start, stop), k=2)
        validation.append(val_frame)
        test.append(test_frame)
    return validation, test


def prepare(dataset_name, source=ROOT / "labels", classes_file=ROOT / "classes.txt",
            validation_frames=None, test_frames=None, trim_jpeg_trailer=False,
            split_seed=None, holdout_count=None):
    import yaml
    from PIL import Image

    names = classes_file.read_text(encoding="utf-8-sig").splitlines()
    names = [name.strip() for name in names if name.strip()]
    if not names or len(set(names)) != len(names):
        raise ValueError("classes.txt must contain unique, nonempty class names")
    images = sorted(p for p in source.iterdir() if p.suffix.lower() in {".jpg", ".jpeg", ".png"})
    if len(images) < 5:
        raise ValueError("At least 5 labeled images are required for this pilot split")
    if len({p.stem.casefold() for p in images}) != len(images):
        raise ValueError("Duplicate image stems; each image needs a unique filename")
    orphans = [p.name for p in source.glob("*.txt") if p.stem not in {i.stem for i in images}]
    if orphans:
        raise ValueError(f"Label files without an image: {orphans}")
    class_counts = Counter()
    records = []
    prepared_images = {}
    seen_images = set()
    for image in images:
        with Image.open(image) as opened:
            opened.verify()
        label = image.with_suffix(".txt")
        if not label.exists():
            raise ValueError(f"Missing label: {label}")
        counts = Counter()
        for row, line in enumerate(label.read_text(encoding="utf-8-sig").splitlines(), 1):
            if not line.strip():
                continue
            tokens = line.split()
            try:
                cls = int(tokens[0])
                coordinates = list(map(float, tokens[1:]))
                assert 0 <= cls < len(names)
                assert len(coordinates) >= 6 and len(coordinates) % 2 == 0
                assert all(math.isfinite(v) and 0 <= v <= 1 for v in coordinates)
                points = list(zip(coordinates[::2], coordinates[1::2]))
                area = abs(sum(x * points[(i + 1) % len(points)][1]
                               - points[(i + 1) % len(points)][0] * y
                               for i, (x, y) in enumerate(points))) / 2
                assert area > 0
            except (ValueError, AssertionError) as exc:
                raise ValueError(f"Invalid segmentation polygon: {label.name}:{row}") from exc
            counts[names[cls]] += 1
        image_hash = sha256(image)
        if image_hash in seen_images:
            raise ValueError(f"Byte-identical duplicate image: {image.name}")
        seen_images.add(image_hash)
        prepared_images[image.name] = prepared_image_bytes(image, trim_jpeg_trailer)
        class_counts.update(counts)
        records.append(dict(image=image.name, label=label.name, image_sha256=image_hash,
                            prepared_image_sha256=hashlib.sha256(prepared_images[image.name]).hexdigest(),
                            label_sha256=sha256(label), instances=dict(counts)))
    if split_seed is not None:
        validation_frames, test_frames = random_holdout_frames(len(records), holdout_count, split_seed)
        split_method = (f"seed {split_seed}; {holdout_count} equal-sized filename-chronological blocks "
                        "with one validation and one test frame sampled without replacement per block")
        limitation = "Time blocks proxy capture coverage. Model IDs are unavailable and adjacent frames can share a scene."
    elif validation_frames is None:
        count = max(1, round(len(images) * 0.2))
        validation_frames = range(len(images) - count + 1, len(images) + 1)
        split_method = "filename-chronological final 20% validation block"
        limitation = "20-image pilot; nearby frames may share a scene. No independent test set."
    else:
        split_method = f"filename-chronological validation block {validation_frames.start}:{validation_frames.stop - 1}"
        if test_frames:
            split_method += f", test block {test_frames.start}:{test_frames.stop - 1}"
        limitation = "Held-out frames can share an acquisition session and scene with training."
    split_by_frame = dict.fromkeys(validation_frames, "val")
    if test_frames:
        if set(split_by_frame).intersection(test_frames):
            raise ValueError("Validation and test frames overlap")
        split_by_frame.update(dict.fromkeys(test_frames, "test"))
    if max(split_by_frame) > len(records):
        raise ValueError(f"Split refers to a frame outside 1:{len(records)}")
    for index, record in enumerate(records, start=1):
        record["split"] = split_by_frame.get(index, "train")
    splits = ("train", "val", "test") if test_frames else ("train", "val")
    for split in splits:
        present = {name for r in records if r["split"] == split for name in r["instances"]}
        if set(names) - present:
            raise ValueError(f"Classes missing from {split}: {set(names) - present}")
    manifest = dict(classes=names, records=records,
                    split_method=split_method, limitation=limitation)
    dataset = ROOT / dataset_name
    if dataset.exists():
        manifest_path = dataset / "manifest.json"
        if not manifest_path.exists() or json.loads(manifest_path.read_text(encoding="utf-8")) != manifest:
            raise ValueError("Dataset already exists with different inputs. Choose a new --dataset name.")
        for record in records:
            for folder, key in (("images", "image"), ("labels", "label")):
                copied = dataset / folder / record["split"] / record[key]
                expected_hash = record["prepared_image_sha256"] if key == "image" else record["label_sha256"]
                if not copied.exists() or sha256(copied) != expected_hash:
                    raise ValueError(f"Prepared dataset modified or incomplete: {copied}")
        if not (dataset / "data.yaml").exists():
            raise ValueError("Prepared dataset is missing data.yaml")
    else:
        for record in records:
            for folder, key in (("images", "image"), ("labels", "label")):
                target = dataset / folder / record["split"] / record[key]
                target.parent.mkdir(parents=True, exist_ok=True)
                if key == "image":
                    target.write_bytes(prepared_images[record[key]])
                else:
                    shutil.copy2(source / record[key], target)
        dataset_config = dict(path=dataset.as_posix())
        dataset_config.update({split: f"images/{split}" for split in splits})
        dataset_config["names"] = dict(enumerate(names))
        (dataset / "data.yaml").write_text(
            yaml.safe_dump(dataset_config, allow_unicode=True, sort_keys=False), encoding="utf-8")
        (dataset / "manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
    summary = dict(images=len(images), instances=dict(class_counts),
                   **Counter(r["split"] for r in records),
                   data=str(dataset / "data.yaml"))
    print(json.dumps(summary, ensure_ascii=False), flush=True)
    return dataset / "data.yaml"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--prepare-only", action="store_true")
    parser.add_argument("--dataset", default="dataset_v1")
    parser.add_argument("--epochs", type=int, default=100)
    parser.add_argument("--batch", type=int, default=2)
    parser.add_argument("--nominal-batch", type=int, default=64, help="Nominal batch for gradient accumulation")
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--name", default=None)
    parser.add_argument("--source", type=Path, default=ROOT / "labels", help="Folder with paired images and labels")
    parser.add_argument("--classes", type=Path, default=ROOT / "classes.txt")
    parser.add_argument("--validation-frames", type=frame_range)
    parser.add_argument("--test-frames", type=frame_range)
    parser.add_argument("--split-seed", type=int, help="Seed for random holdouts across chronological blocks")
    parser.add_argument("--holdout-count", type=int, help="Number of frames in each random holdout")
    parser.add_argument("--trim-jpeg-trailer", action="store_true")
    initialization = parser.add_mutually_exclusive_group()
    initialization.add_argument("--weights", type=Path, help="Explicit pretrained segmentation checkpoint")
    initialization.add_argument("--model", help="Segmentation architecture YAML for random initialization")
    args = parser.parse_args()
    if Path(args.dataset).name != args.dataset or args.dataset in {".", ".."}:
        parser.error("--dataset must be a directory name inside YOLO")
    if args.test_frames and not args.validation_frames:
        parser.error("--test-frames requires --validation-frames")
    if (args.split_seed is None) != (args.holdout_count is None):
        parser.error("--split-seed and --holdout-count must be specified together")
    if args.split_seed is not None and (args.validation_frames or args.test_frames):
        parser.error("Random holdouts cannot be combined with explicit frame ranges")
    if args.model and not args.model.lower().endswith(".yaml"):
        parser.error("--model must be an architecture YAML")
    if args.batch < 1 or args.nominal_batch < args.batch:
        parser.error("--nominal-batch must be at least --batch, and --batch must be positive")
    data = prepare(args.dataset, args.source, args.classes, args.validation_frames,
                   args.test_frames, args.trim_jpeg_trailer, args.split_seed, args.holdout_count)
    if args.prepare_only:
        return

    import torch
    from ultralytics import YOLO, settings
    if not torch.cuda.is_available():
        raise RuntimeError("CUDA is unavailable in this interpreter; use the supplied PowerShell launcher")
    settings.update({"sync": False, "clearml": False, "comet": False, "dvc": False,
                     "mlflow": False, "raytune": False, "tensorboard": False, "wandb": False,
                     "weights_dir": str(ROOT / "weights")})
    torch.set_num_threads(4)
    model_source = args.model or str(args.weights or ROOT / "weights" / "yolo26n-seg.pt")
    run_name = args.name or datetime.now().strftime("plug_socket_%Y%m%d_%H%M%S")
    if Path(run_name).name != run_name or run_name in {".", ".."}:
        parser.error("--name must be a run directory name")
    if (ROOT / "runs" / run_name).exists():
        raise FileExistsError("Run already exists. Choose a new --name to preserve previous results.")
    model = YOLO(model_source)
    if model.task != "segment":
        raise ValueError("Use a YOLO segmentation model")
    model.train(data=str(data), task="segment", epochs=args.epochs,
                imgsz=args.imgsz, batch=args.batch, device=0, workers=0,
                project=str(ROOT / "runs"), name=run_name, exist_ok=False,
                pretrained=args.model is None, nbs=args.nominal_batch,
                seed=20261031, deterministic=True, optimizer="AdamW", lr0=0.001,
                patience=25, amp=True, cache=False, plots=True, save=True,
                mosaic=0.5, close_mosaic=min(10, max(0, args.epochs // 5)),
                degrees=15, translate=0.1, scale=0.3, fliplr=0.5, flipud=0.0,
                mixup=0.0, copy_paste=0.0, overlap_mask=False, mask_ratio=2)
    completion = dict(best=str(model.trainer.best), last=str(model.trainer.last),
                      gpu=torch.cuda.get_device_name(0), data=str(data),
                      initialization="random" if args.model else model_source)
    (Path(model.trainer.save_dir) / "completion.json").write_text(
        json.dumps(completion, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(completion, ensure_ascii=False), flush=True)


if __name__ == "__main__":
    main()
