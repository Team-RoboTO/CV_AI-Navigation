#!/usr/bin/env python3
"""
train_yolo26_pose_robomaster.py

Training script for RoboMaster armor pose detection with YOLO26-pose.

Target use case:
- ZED X Mini at 120 FPS, typically 960x600 per eye.
- 4 keypoints per armor in this exact order:
    KP0 = TL, KP1 = TR, KP2 = BR, KP3 = BL
- YOLO pose label format:
    cls cx cy w h  TLx TLy v  TRx TRy v  BRx BRy v  BLx BLy v

Recommended baseline:
    python train_yolo26_pose_robomaster.py \
        --dataset /path/to/roboflow_dataset \
        --model-size s \
        --imgsz 960 \
        --epochs 200 \
        --batch -1

For faster Jetson deployment:
    --model-size n

For stronger model if latency allows:
    --model-size s
"""

from __future__ import annotations

import argparse
import json
import math
import random
import shutil
import sys
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Tuple

import yaml


KEYPOINT_NAMES = ["TL", "TR", "BR", "BL"]
KPT_SHAPE = [4, 3]

# Your annotation order is TL, TR, BR, BL.
# Horizontal mirror swaps TL<->TR and BL<->BR:
# old indices: 0 TL, 1 TR, 2 BR, 3 BL
# new logical order after flip: TL=old TR, TR=old TL, BR=old BL, BL=old BR
CORRECT_FLIP_IDX = [1, 0, 3, 2]

IMAGE_EXTS = {".jpg", ".jpeg", ".png", ".bmp", ".webp"}


def count_images(folder: Path) -> int:
    if not folder.exists():
        return 0
    return sum(1 for p in folder.rglob("*") if p.suffix.lower() in IMAGE_EXTS)


def list_images(folder: Path) -> List[Path]:
    if not folder.exists():
        return []
    return sorted([p for p in folder.iterdir() if p.suffix.lower() in IMAGE_EXTS])


def parse_boolish_cache(value: str):
    """Ultralytics accepts True/False/'ram'/'disk' for cache."""
    v = value.lower()
    if v in {"false", "0", "none", "no"}:
        return False
    if v in {"true", "1", "yes"}:
        return True
    if v in {"ram", "disk"}:
        return v
    raise argparse.ArgumentTypeError("cache must be one of: false, true, ram, disk")


def resolve_dataset_root(dataset: str) -> Path:
    root = Path(dataset).expanduser().resolve()
    if root.is_file() and root.name.endswith((".yaml", ".yml")):
        return root.parent
    return root


def data_yaml_path(dataset_root: Path) -> Path:
    if dataset_root.is_file() and dataset_root.name.endswith((".yaml", ".yml")):
        return dataset_root
    p = dataset_root / "data.yaml"
    if not p.exists():
        alt = dataset_root / "dataset.yaml"
        if alt.exists():
            return alt
    return p


def load_yaml(path: Path) -> Dict:
    if not path.exists():
        raise FileNotFoundError(f"data.yaml non trovato: {path}")
    with open(path, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    if not isinstance(data, dict):
        raise ValueError(f"YAML non valido: {path}")
    return data


def write_yaml(path: Path, cfg: Dict) -> None:
    with open(path, "w", encoding="utf-8") as f:
        yaml.safe_dump(cfg, f, sort_keys=False, allow_unicode=True)


def normalize_names(cfg: Dict) -> Dict:
    """Allow both list and dict class names, keep Ultralytics-friendly dict."""
    names = cfg.get("names")
    if names is None:
        raise ValueError("data.yaml non contiene 'names'. Aggiungi le classi.")
    if isinstance(names, list):
        cfg["names"] = {i: n for i, n in enumerate(names)}
    elif isinstance(names, dict):
        # YAML keys can be strings; normalize to int where possible.
        normalized = {}
        for k, v in names.items():
            try:
                normalized[int(k)] = v
            except Exception:
                normalized[k] = v
        cfg["names"] = normalized
    else:
        raise ValueError("'names' deve essere una lista o un dizionario.")
    cfg["nc"] = int(cfg.get("nc", len(cfg["names"])))
    if cfg["nc"] != len(cfg["names"]):
        print(f"⚠ nc={cfg['nc']} ma names ha {len(cfg['names'])} elementi. Correggo nc.")
        cfg["nc"] = len(cfg["names"])
    return cfg


def find_split_image_dir(root: Path, split: str) -> Optional[Path]:
    """Find image dir for train/val/test, accepting Roboflow 'valid'."""
    candidates = []
    if split == "val":
        candidates.extend([root / "valid" / "images", root / "val" / "images"])
    elif split == "test":
        candidates.extend([root / "test" / "images"])
    else:
        candidates.extend([root / split / "images"])

    for c in candidates:
        if c.exists() and count_images(c) > 0:
            return c
    return None


def ensure_validation_split(
    root: Path,
    make_val_split: bool,
    val_ratio: float,
    seed: int,
) -> None:
    """Create valid/images and valid/labels by moving a fraction of train if requested."""
    valid_img = find_split_image_dir(root, "val")
    if valid_img is not None:
        return

    if not make_val_split:
        raise FileNotFoundError(
            "Non ho trovato valid/images né val/images. "
            "Crea uno split validation da Roboflow oppure rilancia con --make-val-split "
            "per spostare una percentuale del train in valid."
        )

    train_img = root / "train" / "images"
    train_lbl = root / "train" / "labels"
    if not train_img.exists() or not train_lbl.exists():
        raise FileNotFoundError("train/images o train/labels non trovati; impossibile creare valid.")

    images = list_images(train_img)
    if len(images) < 10:
        raise ValueError("Troppo poche immagini nel train per creare una validation affidabile.")

    rng = random.Random(seed)
    rng.shuffle(images)
    n_val = max(1, int(round(len(images) * val_ratio)))
    val_images = images[:n_val]

    out_img = root / "valid" / "images"
    out_lbl = root / "valid" / "labels"
    out_img.mkdir(parents=True, exist_ok=True)
    out_lbl.mkdir(parents=True, exist_ok=True)

    for img in val_images:
        lbl = train_lbl / f"{img.stem}.txt"
        shutil.move(str(img), str(out_img / img.name))
        if lbl.exists():
            shutil.move(str(lbl), str(out_lbl / lbl.name))

    print(f"✓ Creato split valid spostando {n_val} immagini da train a valid.")


def validate_labels(root: Path, nc: int, max_errors: int = 20) -> Tuple[int, int]:
    """
    Check YOLO pose labels for 4 keypoints with visibility:
    1 class + 4 bbox + 4*(x,y,v) = 17 values.
    """
    expected_cols = 1 + 4 + 4 * 3
    label_dirs = [root / "train" / "labels", root / "valid" / "labels", root / "val" / "labels", root / "test" / "labels"]

    n_lines = 0
    n_errors = 0

    for label_dir in label_dirs:
        if not label_dir.exists():
            continue
        for txt in sorted(label_dir.glob("*.txt")):
            for line_no, line in enumerate(txt.read_text(encoding="utf-8").splitlines(), start=1):
                line = line.strip()
                if not line:
                    continue
                n_lines += 1
                parts = line.split()
                if len(parts) != expected_cols:
                    print(f"✗ {txt}:{line_no}: {len(parts)} valori, attesi {expected_cols}")
                    n_errors += 1
                else:
                    try:
                        cls_id = int(float(parts[0]))
                        vals = [float(x) for x in parts[1:]]
                    except Exception:
                        print(f"✗ {txt}:{line_no}: valori non numerici")
                        n_errors += 1
                        continue
                    if cls_id < 0 or cls_id >= nc:
                        print(f"✗ {txt}:{line_no}: classe {cls_id} fuori range 0..{nc-1}")
                        n_errors += 1
                    # bbox and xy keypoints should be normalized; visibility can be 0/1/2.
                    coords = vals[:4] + [v for i, v in enumerate(vals[4:]) if i % 3 in (0, 1)]
                    if any((c < -0.02 or c > 1.02) for c in coords):
                        print(f"⚠ {txt}:{line_no}: alcune coordinate sembrano non normalizzate [0,1]")
                if n_errors >= max_errors:
                    raise ValueError(f"Troppe label non valide. Primi {max_errors} errori stampati.")
    if n_lines == 0:
        raise ValueError("Nessuna annotazione trovata nei file labels/*.txt")
    return n_lines, n_errors


def safe_copytree(src: Path, dst: Path) -> None:
    if dst.exists():
        raise FileExistsError(f"La cartella di output esiste già: {dst}")
    shutil.copytree(src, dst)


def apply_safe_offline_augmentation(
    root: Path,
    copies_per_image: int,
    seed: int,
    jpeg_quality_min: int = 45,
) -> None:
    """
    Offline augmentation that does NOT change geometry.
    Labels are copied unchanged, so keypoints remain valid.
    Adds:
    - linear motion blur
    - defocus/Gaussian blur
    - brightness/contrast/gamma
    - noise
    - downscale/upscale to simulate distance/detail loss
    - JPEG compression artifacts
    """
    if copies_per_image <= 0:
        return

    try:
        import cv2
        import numpy as np
    except Exception as e:
        raise RuntimeError("Per --offline-aug-copies serve opencv-python e numpy.") from e

    rng = random.Random(seed)
    np_rng = np.random.default_rng(seed)

    img_dir = root / "train" / "images"
    lbl_dir = root / "train" / "labels"
    images = list_images(img_dir)
    if not images:
        raise FileNotFoundError(f"Nessuna immagine trovata in {img_dir}")

    print(f"Creo augmentation offline sicure: {copies_per_image} copie per immagine train.")
    print("Le label/keypoint vengono copiate identiche perché le trasformazioni non cambiano geometria.")

    def motion_blur(img, ksize, angle_deg):
        kernel = np.zeros((ksize, ksize), dtype=np.float32)
        kernel[ksize // 2, :] = 1.0 / ksize
        M = cv2.getRotationMatrix2D((ksize / 2, ksize / 2), angle_deg, 1.0)
        kernel = cv2.warpAffine(kernel, M, (ksize, ksize))
        return cv2.filter2D(img, -1, kernel)

    for idx, img_path in enumerate(images, start=1):
        lbl_path = lbl_dir / f"{img_path.stem}.txt"
        if not lbl_path.exists():
            continue

        img = cv2.imread(str(img_path), cv2.IMREAD_COLOR)
        if img is None:
            print(f"⚠ Impossibile leggere {img_path}")
            continue

        h, w = img.shape[:2]
        for c in range(copies_per_image):
            aug = img.copy()

            # Simulate distant/small armor: downscale then upscale.
            if rng.random() < 0.55:
                factor = rng.uniform(0.45, 0.85)
                small = cv2.resize(aug, (max(1, int(w * factor)), max(1, int(h * factor))), interpolation=cv2.INTER_AREA)
                aug = cv2.resize(small, (w, h), interpolation=cv2.INTER_LINEAR)

            # Brightness/contrast.
            alpha = rng.uniform(0.65, 1.35)
            beta = rng.randint(-40, 40)
            aug = cv2.convertScaleAbs(aug, alpha=alpha, beta=beta)

            # Gamma.
            if rng.random() < 0.35:
                gamma = rng.uniform(0.65, 1.55)
                table = np.array([(i / 255.0) ** (1.0 / gamma) * 255 for i in range(256)]).astype("uint8")
                aug = cv2.LUT(aug, table)

            # Noise.
            if rng.random() < 0.35:
                sigma = rng.uniform(3.0, 16.0)
                noise = np_rng.normal(0, sigma, aug.shape).astype(np.float32)
                aug = np.clip(aug.astype(np.float32) + noise, 0, 255).astype(np.uint8)

            # Motion blur / defocus.
            r = rng.random()
            if r < 0.45:
                k = rng.choice([3, 5, 7, 9, 11, 13, 15])
                angle = rng.uniform(-30.0, 30.0)
                aug = motion_blur(aug, k, angle)
            elif r < 0.65:
                k = rng.choice([3, 5, 7])
                aug = cv2.GaussianBlur(aug, (k, k), 0)

            # JPEG compression artifacts.
            if rng.random() < 0.50:
                q = rng.randint(jpeg_quality_min, 92)
                ok, enc = cv2.imencode(".jpg", aug, [int(cv2.IMWRITE_JPEG_QUALITY), q])
                if ok:
                    aug = cv2.imdecode(enc, cv2.IMREAD_COLOR)

            out_name = f"{img_path.stem}_safeaug{c}{img_path.suffix}"
            out_lbl = f"{img_path.stem}_safeaug{c}.txt"
            cv2.imwrite(str(img_dir / out_name), aug)
            shutil.copy2(lbl_path, lbl_dir / out_lbl)

        if idx % 250 == 0:
            print(f"  {idx}/{len(images)} immagini processate...")

    print("✓ Offline augmentation completata.")


def prepare_dataset(
    dataset: str,
    make_val_split: bool,
    val_ratio: float,
    seed: int,
    offline_aug_copies: int,
    aug_output_dir: Optional[str],
) -> Path:
    input_root = resolve_dataset_root(dataset)
    if not input_root.exists():
        raise FileNotFoundError(f"Dataset root non trovato: {input_root}")

    # Work on a copy if offline augmentation is requested.
    if offline_aug_copies > 0:
        if not aug_output_dir:
            raise ValueError("Con --offline-aug-copies devi specificare --aug-output-dir")
        root = Path(aug_output_dir).expanduser().resolve()
        print(f"Copio dataset in {root} per augmentation offline...")
        safe_copytree(input_root, root)
    else:
        root = input_root

    ensure_validation_split(root, make_val_split=make_val_split, val_ratio=val_ratio, seed=seed)

    yaml_path = data_yaml_path(root)
    cfg = load_yaml(yaml_path)
    cfg = normalize_names(cfg)

    # Force local root and robust Roboflow paths.
    cfg["path"] = str(root)

    if not (root / "train" / "images").exists():
        raise FileNotFoundError(f"train/images non trovato sotto {root}")
    cfg["train"] = "train/images"

    if (root / "valid" / "images").exists():
        cfg["val"] = "valid/images"
    elif (root / "val" / "images").exists():
        cfg["val"] = "val/images"
    else:
        raise FileNotFoundError("Validation split mancante anche dopo ensure_validation_split().")

    if (root / "test" / "images").exists() and count_images(root / "test" / "images") > 0:
        cfg["test"] = "test/images"
    else:
        cfg.pop("test", None)

    # Pose metadata.
    if cfg.get("kpt_shape") != KPT_SHAPE:
        print(f"⚠ kpt_shape era {cfg.get('kpt_shape')}; lo correggo a {KPT_SHAPE}")
    cfg["kpt_shape"] = KPT_SHAPE

    if cfg.get("flip_idx") != CORRECT_FLIP_IDX:
        print(f"✓ Correggo flip_idx: {cfg.get('flip_idx')} → {CORRECT_FLIP_IDX}")
    cfg["flip_idx"] = CORRECT_FLIP_IDX

    # Optional but useful for readability/debugging.
    cfg["kpt_names"] = {int(k): KEYPOINT_NAMES for k in cfg["names"].keys() if isinstance(k, int)}

    write_yaml(yaml_path, cfg)

    # Add geometry-preserving augmentation after YAML normalization.
    if offline_aug_copies > 0:
        apply_safe_offline_augmentation(root, copies_per_image=offline_aug_copies, seed=seed)

    n_labels, n_errors = validate_labels(root, nc=cfg["nc"])
    if n_errors:
        raise ValueError(f"Trovati {n_errors} errori label. Correggi prima di allenare.")

    print("\nDataset pronto:")
    print(f"  root:       {root}")
    print(f"  yaml:       {yaml_path}")
    print(f"  train:      {count_images(root / 'train' / 'images')} immagini")
    print(f"  valid:      {count_images(root / 'valid' / 'images') or count_images(root / 'val' / 'images')} immagini")
    print(f"  test:       {count_images(root / 'test' / 'images')} immagini")
    print(f"  labels:     {n_labels} oggetti annotati")
    print(f"  kpt_shape:  {cfg['kpt_shape']}")
    print(f"  flip_idx:   {cfg['flip_idx']}  # TL↔TR, BR↔BL")
    print(f"  classes:    {cfg['names']}")

    return yaml_path


def train(args: argparse.Namespace):
    from ultralytics import YOLO
    import torch

    yaml_path = prepare_dataset(
        dataset=args.dataset,
        make_val_split=args.make_val_split,
        val_ratio=args.val_ratio,
        seed=args.seed,
        offline_aug_copies=args.offline_aug_copies,
        aug_output_dir=args.aug_output_dir,
    )

    if args.weights:
        model_name = args.weights
    else:
        model_name = f"yolo26{args.model_size}-pose.pt"

    print("\nCarico modello:", model_name)
    model = YOLO(model_name)

    if torch.cuda.is_available():
        print(f"CUDA disponibile: {torch.cuda.get_device_name(0)}")
        try:
            torch.backends.cudnn.benchmark = True
            torch.set_float32_matmul_precision("high")
        except Exception:
            pass

    # Conservative but competition-oriented defaults.
    # For ZED X Mini 120 FPS, single-eye input is around 960x600, so imgsz=960 is the natural baseline.
    train_args = dict(
        data=str(yaml_path),
        epochs=args.epochs,
        imgsz=args.imgsz,
        batch=args.batch,
        device=args.device,
        workers=args.workers,
        project=args.project,
        name=args.name,
        exist_ok=args.exist_ok,
        resume=args.resume,
        pretrained=True,

        optimizer=args.optimizer,
        lr0=args.lr0,
        lrf=args.lrf,
        momentum=0.937,
        weight_decay=args.weight_decay,
        warmup_epochs=args.warmup_epochs,
        warmup_momentum=0.8,
        warmup_bias_lr=0.1,
        cos_lr=True,

        # Loss weights: give keypoints high importance, but keep bbox strong for tracking association.
        box=args.box,
        cls=args.cls,
        pose=args.pose,
        kobj=args.kobj,

        # Geometry: keep moderate so corners stay learnable.
        degrees=args.degrees,
        translate=args.translate,
        scale=args.scale,
        shear=args.shear,
        perspective=args.perspective,
        flipud=0.0,
        fliplr=args.fliplr,

        # Photometric augmentations for LEDs/arena exposure.
        hsv_h=args.hsv_h,
        hsv_s=args.hsv_s,
        hsv_v=args.hsv_v,

        # Mosaic helps small/distant armors, but close it near the end for precise keypoints.
        mosaic=args.mosaic,
        close_mosaic=args.close_mosaic,
        mixup=args.mixup,
        copy_paste=0.0,
        erasing=0.0,

        cache=args.cache,
        amp=args.amp,
        multi_scale=args.multi_scale,
        plots=True,
        save=True,
        save_period=args.save_period,
        val=True,
        patience=args.patience,
        seed=args.seed,
        deterministic=False,
        verbose=True,
    )

    print("\nConfigurazione training principale:")
    for k in [
        "data", "epochs", "imgsz", "batch", "device", "optimizer", "lr0",
        "box", "cls", "pose", "kobj", "mosaic", "close_mosaic", "fliplr",
        "multi_scale", "cache", "amp"
    ]:
        print(f"  {k}: {train_args[k]}")

    results = model.train(**train_args)

    best = Path(results.save_dir) / "weights" / "best.pt"
    last = Path(results.save_dir) / "weights" / "last.pt"

    print("\nTraining completato.")
    print(f"  best.pt: {best}")
    print(f"  last.pt: {last}")

    print("\nValutazione finale su validation set:")
    metrics = model.val(data=str(yaml_path), imgsz=args.imgsz, batch=max(1, args.val_batch), device=args.device, plots=True)
    try:
        print(f"  Box  mAP50:      {metrics.box.map50:.4f}")
        print(f"  Box  mAP50-95:   {metrics.box.map:.4f}")
        print(f"  Pose mAP50:      {metrics.pose.map50:.4f}")
        print(f"  Pose mAP50-95:   {metrics.pose.map:.4f}")
    except Exception:
        print("  Metriche salvate nella cartella run.")

    if args.export_onnx:
        print("\nExport ONNX per debug/portabilità:")
        model = YOLO(str(best))
        onnx_path = model.export(format="onnx", imgsz=args.imgsz, opset=12, simplify=True)
        print(f"  ONNX: {onnx_path}")

    print("\nPer TensorRT su Jetson, esporta SULLA JETSON, non sul laptop:")
    print(f"  yolo export model={best} format=engine imgsz={args.imgsz} half=True device=0 batch=1")


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="YOLO26-pose training for RoboMaster armor keypoints",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    p.add_argument("--dataset", required=True, help="Cartella dataset Roboflow con data.yaml, train/, valid/ o val/.")
    p.add_argument("--model-size", choices=["n", "s", "m", "l", "x"], default="s",
                   help="s consigliato su RTX 5080; n se vuoi massima velocità su Jetson.")
    p.add_argument("--weights", default=None,
                   help="Percorso esplicito a pesi .pt. Se omesso usa yolo26{model_size}-pose.pt")
    p.add_argument("--imgsz", type=int, default=960,
                   help="Per ZED X Mini 120 FPS, 960 è il baseline naturale.")
    p.add_argument("--epochs", type=int, default=200)
    p.add_argument("--batch", type=int, default=-1,
                   help="-1 usa AutoBatch Ultralytics; su RTX 5080 puoi provare 16/24/32 se AutoBatch non convince.")
    p.add_argument("--val-batch", type=int, default=8)
    p.add_argument("--device", default="0")
    p.add_argument("--workers", type=int, default=8)
    p.add_argument("--project", default="robomaster_yolo26_pose")
    p.add_argument("--name", default="armor_pose_s_960")
    p.add_argument("--exist-ok", action="store_true")
    p.add_argument("--resume", action="store_true")

    # Dataset repair / augmentation.
    p.add_argument("--make-val-split", action="store_true",
                   help="Se non esiste valid/val, sposta val_ratio del train in valid.")
    p.add_argument("--val-ratio", type=float, default=0.12)
    p.add_argument("--offline-aug-copies", type=int, default=0,
                   help="Crea copie train con blur/noise/downscale sicuri. Usa con --aug-output-dir.")
    p.add_argument("--aug-output-dir", default=None,
                   help="Nuova cartella dataset per augmentation offline, per non modificare l'originale.")

    # Optimisation.
    p.add_argument("--optimizer", default="auto", help="auto è il più robusto; puoi provare AdamW o MuSGD se disponibile.")
    p.add_argument("--lr0", type=float, default=0.001)
    p.add_argument("--lrf", type=float, default=0.01)
    p.add_argument("--weight-decay", type=float, default=0.0005)
    p.add_argument("--warmup-epochs", type=float, default=5.0)

    # Loss weights.
    p.add_argument("--box", type=float, default=7.5)
    p.add_argument("--cls", type=float, default=0.5)
    p.add_argument("--pose", type=float, default=12.0)
    p.add_argument("--kobj", type=float, default=2.0)

    # Augmentation.
    p.add_argument("--degrees", type=float, default=3.0)
    p.add_argument("--translate", type=float, default=0.05)
    p.add_argument("--scale", type=float, default=0.80)
    p.add_argument("--shear", type=float, default=2.0)
    p.add_argument("--perspective", type=float, default=0.0005)
    p.add_argument("--fliplr", type=float, default=0.5)
    p.add_argument("--hsv-h", type=float, default=0.015)
    p.add_argument("--hsv-s", type=float, default=0.70)
    p.add_argument("--hsv-v", type=float, default=0.40)
    p.add_argument("--mosaic", type=float, default=0.70)
    p.add_argument("--close-mosaic", type=int, default=20)
    p.add_argument("--mixup", type=float, default=0.0)
    p.add_argument("--multi-scale", action="store_true",
                   help="Disattivo di default per mantenere scala coerente con ZED 960x600.")

    # Runtime.
    p.add_argument("--cache", type=parse_boolish_cache, default="disk")
    p.add_argument("--amp", action=argparse.BooleanOptionalAction, default=True)
    p.add_argument("--patience", type=int, default=80)
    p.add_argument("--save-period", type=int, default=10)
    p.add_argument("--seed", type=int, default=42)
    p.add_argument("--export-onnx", action="store_true")
    return p


def main():
    args = build_parser().parse_args()
    train(args)


if __name__ == "__main__":
    main()
