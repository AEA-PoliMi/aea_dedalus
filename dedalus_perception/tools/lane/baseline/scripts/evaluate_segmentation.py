"""
Standalone evaluation script to benchmark the classical Bird's-Eye View + Color/Sobel
lane detection mask against CARLA's semantic segmentation ground truth.

Computes per-frame and aggregate:
    - IoU (Intersection over Union / Jaccard Index)
    - Precision, Recall, F1-Score
    - Frame processing latency (ms)
Saves a CSV summary (`evaluation_metrics.csv`) and 2x2 visual confusion maps.

Usage:
    python scripts/evaluate_segmentation.py [--rgb scripts/rgb] [--seg scripts/segmentation] [--output scripts/output_images/output_eval]
"""

import argparse
import csv
import glob
import os
import sys
import time
from typing import List

import cv2
import numpy as np

# Ensure package root is importable when running from repo root
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

from lane_detection.color_filter import ColorLaneFilter
from lane_detection.evaluation import FrameMetrics, LaneEvaluator
from lane_detection.perspective import PerspectiveTransformer


def create_eval_diagnostic(
    bev_bgr: np.ndarray,
    gt_bev: np.ndarray,
    pred_bev: np.ndarray,
    confusion_bgr: np.ndarray,
    metrics: FrameMetrics,
    frame_name: str,
) -> np.ndarray:
    """
    Creates a 2x2 visual evaluation grid:
        [ Top-Left: Warped BEV RGB          | Top-Right: CARLA Ground Truth BEV ]
        [ Bottom-Left: Predicted Filter BEV | Bottom-Right: Confusion Overlay (G=TP, R=FP, B=FN) ]
    """
    gt_vis = cv2.cvtColor(gt_bev * 255, cv2.COLOR_GRAY2BGR)
    pred_vis = cv2.cvtColor(pred_bev * 255, cv2.COLOR_GRAY2BGR)

    # Blend confusion overlay slightly with BEV RGB for spatial context
    blended_conf = cv2.addWeighted(bev_bgr, 0.35, confusion_bgr, 0.85, 0.0)

    # Annotate metrics on the confusion panel
    font = cv2.FONT_HERSHEY_SIMPLEX
    lines = [
        f"Frame: {frame_name} | Latency: {metrics.latency_ms:.2f} ms",
        f"IoU: {metrics.iou:.3f} | F1: {metrics.f1_score:.3f}",
        f"Prec: {metrics.precision:.3f} | Rec: {metrics.recall:.3f}",
        "Green=TP  Red=FP  Blue=FN",
    ]
    for i, text in enumerate(lines):
        cv2.putText(blended_conf, text, (15, 30 + i * 28), font, 0.65, (255, 255, 255), 2, cv2.LINE_AA)

    top_row = np.hstack((bev_bgr, gt_vis))
    bottom_row = np.hstack((pred_vis, blended_conf))
    return np.vstack((top_row, bottom_row))


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Evaluate classical lane detection mask against CARLA semantic segmentation ground truth."
    )
    parser.add_argument(
        "--rgb",
        type=str,
        default="scripts/rgb",
        help="Directory containing RGB frames (e.g., scripts/rgb).",
    )
    parser.add_argument(
        "--seg",
        type=str,
        default="scripts/segmentation",
        help="Directory containing CARLA semantic segmentation frames (e.g., scripts/segmentation).",
    )
    parser.add_argument(
        "--output",
        type=str,
        default="scripts/output_images/output_eval",
        help="Directory where evaluation overlays and CSV report will be saved.",
    )
    args = parser.parse_args()

    perspective = PerspectiveTransformer()
    color_filter = ColorLaneFilter()
    evaluator = LaneEvaluator()

    rgb_paths = sorted(
        glob.glob(os.path.join(args.rgb, "*.png"))
        + glob.glob(os.path.join(args.rgb, "*.jpg"))
    )
    if not rgb_paths:
        print(f"No RGB images found in: {args.rgb}")
        return

    os.makedirs(args.output, exist_ok=True)
    csv_path = os.path.join(args.output, "evaluation_metrics.csv")

    all_metrics: List[FrameMetrics] = []
    rows_for_csv = []

    print(f"Evaluating {len(rgb_paths)} frames against CARLA semantic ground truth...")

    for rgb_path in rgb_paths:
        base_name = os.path.basename(rgb_path)
        stem, _ = os.path.splitext(base_name)
        seg_path = os.path.join(args.seg, f"{stem}.png")

        if not os.path.exists(seg_path):
            print(f"Warning: ground-truth segmentation not found for {base_name} at {seg_path}, skipping.")
            continue

        img_bgr = cv2.imread(rgb_path)
        seg_img = cv2.imread(seg_path, cv2.IMREAD_UNCHANGED)
        if img_bgr is None or seg_img is None:
            print(f"Warning: failed to load {base_name}, skipping.")
            continue

        # Measure pipeline execution latency (Undistort + BEV Warp + Multimodal Color/Sobel Filter)
        t0 = time.perf_counter()
        bev_bgr = perspective.warp_to_bev(img_bgr)
        pred_bev = color_filter.filter(bev_bgr)
        latency_ms = (time.perf_counter() - t0) * 1000.0

        # Extract ground truth road-line mask and warp to the exact same BEV frame
        gt_persp = evaluator.extract_gt_mask(seg_img)
        gt_bev = evaluator.warp_gt_to_bev(
            gt_persp,
            perspective.homography_matrix,
            img_width=perspective.config.img_width,
            img_height=perspective.config.img_height,
        )

        # Compute metrics & visual confusion map
        metrics = evaluator.compute_metrics(pred_bev, gt_bev, latency_ms=latency_ms)
        all_metrics.append(metrics)

        rows_for_csv.append({
            "frame": stem,
            "tp": metrics.tp,
            "fp": metrics.fp,
            "fn": metrics.fn,
            "iou": f"{metrics.iou:.4f}",
            "precision": f"{metrics.precision:.4f}",
            "recall": f"{metrics.recall:.4f}",
            "f1_score": f"{metrics.f1_score:.4f}",
            "latency_ms": f"{metrics.latency_ms:.2f}",
        })

        confusion_bgr = evaluator.create_confusion_overlay(pred_bev, gt_bev)
        diag_img = create_eval_diagnostic(bev_bgr, gt_bev, pred_bev, confusion_bgr, metrics, stem)
        cv2.imwrite(os.path.join(args.output, base_name), diag_img)

    if not all_metrics:
        print("No paired frames were evaluated.")
        return

    # Save per-frame CSV
    with open(csv_path, mode="w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(
            f,
            fieldnames=["frame", "tp", "fp", "fn", "iou", "precision", "recall", "f1_score", "latency_ms"],
        )
        writer.writeheader()
        writer.writerows(rows_for_csv)

    # Compute dataset-wide macro (frame-average) and micro (pixel-total) statistics
    mean_iou = float(np.mean([m.iou for m in all_metrics]))
    mean_prec = float(np.mean([m.precision for m in all_metrics]))
    mean_rec = float(np.mean([m.recall for m in all_metrics]))
    mean_f1 = float(np.mean([m.f1_score for m in all_metrics]))
    mean_lat = float(np.mean([m.latency_ms for m in all_metrics]))

    total_tp = sum(m.tp for m in all_metrics)
    total_fp = sum(m.fp for m in all_metrics)
    total_fn = sum(m.fn for m in all_metrics)
    global_iou = total_tp / (total_tp + total_fp + total_fn) if (total_tp + total_fp + total_fn) > 0 else 1.0
    global_prec = total_tp / (total_tp + total_fp) if (total_tp + total_fp) > 0 else 0.0
    global_rec = total_tp / (total_tp + total_fn) if (total_tp + total_fn) > 0 else 0.0
    global_f1 = (2.0 * global_prec * global_rec / (global_prec + global_rec)) if (global_prec + global_rec) > 0 else 0.0

    print("\n" + "=" * 62)
    print("  DEDALUS CLASSICAL BASELINE - SEGMENTATION BENCHMARK SUMMARY")
    print("=" * 62)
    print(f"  Frames Evaluated   : {len(all_metrics)}")
    print(f"  Mean Frame Latency : {mean_lat:.2f} ms ({1000.0 / mean_lat:.1f} FPS)")
    print("-" * 62)
    print(f"  Metric             | Macro (Frame Mean) | Micro (Global Pixel)")
    print("-" * 62)
    print(f"  IoU (Jaccard)      | {mean_iou:18.4f} | {global_iou:20.4f}")
    print(f"  Precision          | {mean_prec:18.4f} | {global_prec:20.4f}")
    print(f"  Recall             | {mean_rec:18.4f} | {global_rec:20.4f}")
    print(f"  F1-Score           | {mean_f1:18.4f} | {global_f1:20.4f}")
    print("=" * 62)
    print(f"  Saved CSV report   -> {csv_path}")
    print(f"  Saved overlays     -> {args.output}/")


if __name__ == "__main__":
    main()
