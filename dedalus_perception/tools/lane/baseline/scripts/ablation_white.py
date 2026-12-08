"""
Controlled 8-Way Ablation Study for White Lane Mask Extraction (W0 -> W7).

Evaluates 8 white-mask extraction strategies on all 50 CARLA Town10HD frames while keeping
`PerspectiveTransformer` (X_far = 15.0 m), `extract_yellow_mask`, and `extract_sobel_mask`
(v9 optimized CV_32F + SIMD 1x3 dilation NMS) strictly fixed.

Variants tested:
    - W0_Global:          Hardcoded global HLS L >= 170 (v9 baseline)
    - W1_Adaptive:        OpenCV 2D Gaussian adaptiveThreshold (blockSize=61, C=-25)
    - W2_TopHat_1D:       1D Horizontal Morphological White Top-Hat (51x1, thresh >= 25)
    - W3_TopHat_Dual1D:   Rotation-Invariant Dual-1D Top-Hat max((51x1), (1x51)) >= 25
    - W4_TopHat_Circular: 2D Circular/Elliptical Top-Hat MORPH_ELLIPSE (35x35, thresh >= 25)
    - W5_CLAHE:           CLAHE (clipLimit=2.0, tileGridSize=(8,8)) + threshold >= 175
    - W6_Global_Adaptive: Per-frame dynamic global threshold (L >= road_median + 35)
    - W7_DoG:             Difference of Gaussians Blur(5x5) - Blur(61x61) >= 25

Saves:
    - Individual result folders under `scripts/output_images/v10_ablation_white/<variant>/`
      (50 confusion overlays + per-frame `evaluation_metrics.csv`).
    - 2x4 side-by-side comparison panels on key frames in `comparison_grids/`.
    - Master summary table in `white_ablation_summary.csv`.

Usage:
    python scripts/ablation_white.py
"""

import argparse
import csv
import glob
import os
import sys
import time
from typing import Callable, Dict, List, Tuple

import cv2
import numpy as np

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

from lane_detection.color_filter import ColorLaneFilter
from lane_detection.evaluation import FrameMetrics, LaneEvaluator
from lane_detection.perspective import PerspectiveTransformer


# Pre-allocated kernels / operators for fair, realistic steady-state latency benchmarking
_K_TOPHAT_H = cv2.getStructuringElement(cv2.MORPH_RECT, (51, 1))
_K_TOPHAT_V = cv2.getStructuringElement(cv2.MORPH_RECT, (1, 51))
_K_TOPHAT_CIRC = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (35, 35))
_CLAHE = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))


def _extract_l_and_fill_fov(bev_bgr: np.ndarray) -> Tuple[np.ndarray, np.ndarray, int]:
    """
    Extracts the HLS L-channel and fills out-of-bounds black BEV warp triangles (L == 0)
    with the fast subsampled road median lightness so local filters never trigger on the
    diagonal black FOV border.

    Returns:
        (l_filled, valid_fov_bool, road_median_int)
    """
    hls = cv2.cvtColor(bev_bgr, cv2.COLOR_BGR2HLS)
    l_channel = hls[:, :, 1]
    valid_fov = l_channel > 0

    # Fast subsampled median (~6,000 samples instead of 400,000 -> <0.08 ms)
    sub = l_channel[::8, ::8]
    sub_valid = sub[sub > 0]
    road_med = int(np.median(sub_valid)) if sub_valid.size > 0 else 125

    l_filled = l_channel.copy()
    l_filled[~valid_fov] = road_med
    return l_filled, valid_fov, road_med


def white_w0_global(bev_bgr: np.ndarray, color_filter: ColorLaneFilter) -> np.ndarray:
    """W0: Current v9 baseline — hardcoded global HLS L >= 170."""
    return color_filter.extract_white_mask(bev_bgr)


def white_w1_adaptive(bev_bgr: np.ndarray) -> np.ndarray:
    """W1: OpenCV 2D Gaussian adaptiveThreshold (blockSize=61, C=-25)."""
    l_filled, valid_fov, _ = _extract_l_and_fill_fov(bev_bgr)
    mask_255 = cv2.adaptiveThreshold(
        l_filled,
        maxValue=255,
        adaptiveMethod=cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
        thresholdType=cv2.THRESH_BINARY,
        blockSize=61,
        C=-25,
    )
    return ((mask_255 > 0) & valid_fov).astype(np.uint8)


def white_w2_tophat_1d(bev_bgr: np.ndarray) -> np.ndarray:
    """W2: 1D Horizontal White Top-Hat (51x1 rect kernel, contrast >= 25)."""
    l_filled, valid_fov, _ = _extract_l_and_fill_fov(bev_bgr)
    tophat_h = cv2.morphologyEx(l_filled, cv2.MORPH_TOPHAT, _K_TOPHAT_H)
    return ((tophat_h >= 25) & valid_fov).astype(np.uint8)


def white_w3_tophat_dual1d(bev_bgr: np.ndarray) -> np.ndarray:
    """W3: Rotation-invariant Dual-1D Top-Hat max((51x1), (1x51)) >= 25."""
    l_filled, valid_fov, _ = _extract_l_and_fill_fov(bev_bgr)
    tophat_h = cv2.morphologyEx(l_filled, cv2.MORPH_TOPHAT, _K_TOPHAT_H)
    tophat_v = cv2.morphologyEx(l_filled, cv2.MORPH_TOPHAT, _K_TOPHAT_V)
    tophat = np.maximum(tophat_h, tophat_v)
    return ((tophat >= 25) & valid_fov).astype(np.uint8)


def white_w4_tophat_circular(bev_bgr: np.ndarray) -> np.ndarray:
    """W4: 2D Circular/Elliptical White Top-Hat (35x35 MORPH_ELLIPSE, contrast >= 25)."""
    l_filled, valid_fov, _ = _extract_l_and_fill_fov(bev_bgr)
    tophat = cv2.morphologyEx(l_filled, cv2.MORPH_TOPHAT, _K_TOPHAT_CIRC)
    return ((tophat >= 25) & valid_fov).astype(np.uint8)


def white_w5_clahe(bev_bgr: np.ndarray) -> np.ndarray:
    """W5: Local histogram equalization via CLAHE (clipLimit=2.0, 8x8 tiles) + L_eq >= 175."""
    l_filled, valid_fov, _ = _extract_l_and_fill_fov(bev_bgr)
    l_eq = _CLAHE.apply(l_filled)
    return ((l_eq >= 175) & valid_fov).astype(np.uint8)


def white_w6_global_adaptive(bev_bgr: np.ndarray) -> np.ndarray:
    """W6: Per-frame dynamic global threshold (L >= road_median + 35)."""
    hls = cv2.cvtColor(bev_bgr, cv2.COLOR_BGR2HLS)
    l_channel = hls[:, :, 1]
    sub = l_channel[::8, ::8]
    sub_valid = sub[sub > 0]
    road_med = int(np.median(sub_valid)) if sub_valid.size > 0 else 125
    thresh = min(road_med + 35, 250)
    return (l_channel >= thresh).astype(np.uint8)


def white_w7_dog(bev_bgr: np.ndarray) -> np.ndarray:
    """W7: Difference of Gaussians Blur(5x5) - Blur(61x61) >= 25 (separable, isotropic)."""
    l_filled, valid_fov, _ = _extract_l_and_fill_fov(bev_bgr)
    fg = cv2.GaussianBlur(l_filled, (5, 5), 0)
    bg = cv2.GaussianBlur(l_filled, (61, 61), 0)
    dog = cv2.subtract(fg, bg)
    return ((dog >= 25) & valid_fov).astype(np.uint8)


def create_eval_overlay(
    bev_bgr: np.ndarray,
    gt_bev: np.ndarray,
    pred_bev: np.ndarray,
    metrics: FrameMetrics,
    variant_name: str,
    frame_name: str,
) -> np.ndarray:
    """Creates a compact 2x2 diagnostic grid matching evaluate_segmentation.py."""
    gt_vis = cv2.cvtColor(gt_bev * 255, cv2.COLOR_GRAY2BGR)
    pred_vis = cv2.cvtColor(pred_bev * 255, cv2.COLOR_GRAY2BGR)
    conf = LaneEvaluator.create_confusion_overlay(pred_bev, gt_bev)
    blended = cv2.addWeighted(bev_bgr, 0.35, conf, 0.85, 0.0)

    font = cv2.FONT_HERSHEY_SIMPLEX
    lines = [
        f"{variant_name} | Frame: {frame_name}",
        f"IoU: {metrics.iou:.3f} | F1: {metrics.f1_score:.3f}",
        f"Prec: {metrics.precision:.3f} | Rec: {metrics.recall:.3f}",
        "Green=TP  Red=FP  Blue=FN",
    ]
    for i, text in enumerate(lines):
        cv2.putText(blended, text, (15, 30 + i * 28), font, 0.65, (255, 255, 255), 2, cv2.LINE_AA)

    return np.vstack((np.hstack((bev_bgr, gt_vis)), np.hstack((pred_vis, blended))))


def save_2x4_comparison_grid(
    out_path: str,
    frame_name: str,
    bev_bgr: np.ndarray,
    gt_bev: np.ndarray,
    variant_names: List[str],
    variant_preds: Dict[str, np.ndarray],
    variant_metrics: Dict[str, FrameMetrics],
) -> None:
    """Saves a 2x4 side-by-side comparison grid of all 8 variants on a single key frame."""
    font = cv2.FONT_HERSHEY_SIMPLEX
    panels = []
    for name in variant_names:
        pred = variant_preds[name]
        m = variant_metrics[name]
        conf = LaneEvaluator.create_confusion_overlay(pred, gt_bev)
        blended = cv2.addWeighted(bev_bgr, 0.35, conf, 0.85, 0.0)
        # Downscale each panel to 480x270 so the 2x4 grid is a crisp 1920x540 image
        small = cv2.resize(blended, (480, 270), interpolation=cv2.INTER_AREA)
        cv2.putText(small, f"{name} ({frame_name})", (10, 22), font, 0.55, (255, 255, 255), 2, cv2.LINE_AA)
        cv2.putText(
            small,
            f"IoU:{m.iou:.3f} P:{m.precision:.3f} R:{m.recall:.3f}",
            (10, 46),
            font,
            0.50,
            (255, 255, 255),
            1,
            cv2.LINE_AA,
        )
        panels.append(small)

    top_row = np.hstack(panels[:4])
    bot_row = np.hstack(panels[4:])
    cv2.imwrite(out_path, np.vstack((top_row, bot_row)))


def main() -> None:
    parser = argparse.ArgumentParser(description="Run 8-way White Mask ablation study (W0 -> W7).")
    parser.add_argument("--rgb", type=str, default="scripts/rgb")
    parser.add_argument("--seg", type=str, default="scripts/segmentation")
    parser.add_argument("--output", type=str, default="scripts/output_images/v10_ablation_white")
    args = parser.parse_args()

    perspective = PerspectiveTransformer()
    color_filter = ColorLaneFilter()
    evaluator = LaneEvaluator()

    variants: List[Tuple[str, Callable[[np.ndarray], np.ndarray]]] = [
        ("W0_Global", lambda img: white_w0_global(img, color_filter)),
        ("W1_Adaptive", white_w1_adaptive),
        ("W2_TopHat_1D", white_w2_tophat_1d),
        ("W3_TopHat_Dual1D", white_w3_tophat_dual1d),
        ("W4_TopHat_Circular", white_w4_tophat_circular),
        ("W5_CLAHE", white_w5_clahe),
        ("W6_Global_Adaptive", white_w6_global_adaptive),
        ("W7_DoG", white_w7_dog),
    ]
    variant_names = [v[0] for v in variants]

    rgb_paths = sorted(glob.glob(os.path.join(args.rgb, "*.png")))
    if not rgb_paths:
        print(f"No RGB images found in {args.rgb}")
        return

    # Pre-load all frames, BEV warps, ground-truth BEVs, and fixed Yellow/Sobel masks once
    print(f"Loading and pre-warping {len(rgb_paths)} frames...")
    stems: List[str] = []
    bevs: List[np.ndarray] = []
    gts: List[np.ndarray] = []
    fixed_ys_masks: List[np.ndarray] = []  # yellow | sobel_v9

    for rgb_path in rgb_paths:
        stem = os.path.splitext(os.path.basename(rgb_path))[0]
        seg_path = os.path.join(args.seg, f"{stem}.png")
        if not os.path.exists(seg_path):
            continue
        img_bgr = cv2.imread(rgb_path)
        seg_img = cv2.imread(seg_path, cv2.IMREAD_UNCHANGED)
        if img_bgr is None or seg_img is None:
            continue

        bev_bgr = perspective.warp_to_bev(img_bgr)
        gt_persp = evaluator.extract_gt_mask(seg_img)
        gt_bev = evaluator.warp_gt_to_bev(
            gt_persp,
            perspective.homography_matrix,
            img_width=perspective.config.img_width,
            img_height=perspective.config.img_height,
        )
        yellow_mask = color_filter.extract_yellow_mask(bev_bgr)
        sobel_mask = color_filter.extract_sobel_mask(bev_bgr)
        ys_mask = (yellow_mask | sobel_mask).astype(np.uint8)

        stems.append(stem)
        bevs.append(bev_bgr)
        gts.append(gt_bev)
        fixed_ys_masks.append(ys_mask)

    # Create output directories
    comp_dir = os.path.join(args.output, "comparison_grids")
    os.makedirs(comp_dir, exist_ok=True)
    for name in variant_names:
        os.makedirs(os.path.join(args.output, name), exist_ok=True)

    # Key frames for 2x4 side-by-side comparison grids
    key_frames = {"000000", "000005", "000010", "000015", "000020", "000025", "000040", "000045"}
    # Frames 000009..000049 are pure white lane frames (000000..000008 are yellow box junction)
    white_frame_start = 9

    key_frame_preds: Dict[str, Dict[str, np.ndarray]] = {s: {} for s in key_frames}
    key_frame_metrics: Dict[str, Dict[str, FrameMetrics]] = {s: {} for s in key_frames}

    # Benchmark fixed baseline components once in memory (warp + yellow + sobel)
    t0 = time.perf_counter()
    for b in bevs:
        _ = color_filter.extract_yellow_mask(b)
        _ = color_filter.extract_sobel_mask(b)
    ys_latency_ms = (time.perf_counter() - t0) * 1000.0 / len(bevs)

    summary_rows = []
    print("\n" + "=" * 116)
    print("  8-WAY WHITE MASK ABLATION STUDY (50 FRAMES: 000000-000008 YELLOW GRID, 000009-000049 WHITE LANES)")
    print("=" * 116)
    print(
        f"{'Variant':<19} | {'White-Only (09-49) Micro':^25} | {'Full 50-Frame Combined (W|Y|S)':^34} | {'Latency (ms)':^18}"
    )
    print(
        f"{'':<19} | {'IoU':>8} {'Prec':>8} {'Rec':>7} | {'MacIoU':>7} {'MicIoU':>7} {'Prec':>7} {'Rec':>7} {'F1':>6} | {'White':>7} {'Filter':>8}"
    )
    print("-" * 116)

    for name, white_fn in variants:
        variant_dir = os.path.join(args.output, name)

        # 1. Clean in-memory latency measurement (warmup on frame 0, then time all 50 frames)
        _ = white_fn(bevs[0])
        t0 = time.perf_counter()
        white_masks = [white_fn(b) for b in bevs]
        white_lat_ms = (time.perf_counter() - t0) * 1000.0 / len(bevs)
        est_filter_ms = white_lat_ms + ys_latency_ms

        # 2. Evaluate standalone white mask (on frames 000009..000049) & full 50-frame combined
        w_tp = w_fp = w_fn = 0
        c_tp = c_fp = c_fn = 0
        comb_ious: List[float] = []
        csv_rows = []

        for idx, (stem, bev_bgr, gt_bev, w_mask, ys_mask) in enumerate(
            zip(stems, bevs, gts, white_masks, fixed_ys_masks)
        ):
            # Standalone white mask on white-lane frames (000009..000049)
            if idx >= white_frame_start:
                wm = evaluator.compute_metrics(w_mask, gt_bev)
                w_tp += wm.tp
                w_fp += wm.fp
                w_fn += wm.fn

            # Combined pipeline (white_i | yellow | sobel_v9) on all 50 frames
            combined = (w_mask | ys_mask).astype(np.uint8)
            cm = evaluator.compute_metrics(combined, gt_bev, latency_ms=est_filter_ms)
            c_tp += cm.tp
            c_fp += cm.fp
            c_fn += cm.fn
            comb_ious.append(cm.iou)

            csv_rows.append({
                "frame": stem,
                "tp": cm.tp,
                "fp": cm.fp,
                "fn": cm.fn,
                "iou": f"{cm.iou:.4f}",
                "precision": f"{cm.precision:.4f}",
                "recall": f"{cm.recall:.4f}",
                "f1_score": f"{cm.f1_score:.4f}",
            })

            # Save individual 2x2 overlay for every frame inside this variant's folder
            overlay = create_eval_overlay(bev_bgr, gt_bev, combined, cm, name, stem)
            cv2.imwrite(os.path.join(variant_dir, f"{stem}.png"), overlay)

            if stem in key_frames:
                key_frame_preds[stem][name] = combined
                key_frame_metrics[stem][name] = cm

        # Save per-variant CSV
        with open(os.path.join(variant_dir, "evaluation_metrics.csv"), "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=["frame", "tp", "fp", "fn", "iou", "precision", "recall", "f1_score"])
            writer.writeheader()
            writer.writerows(csv_rows)

        # Aggregate metrics
        w_iou = w_tp / max(w_tp + w_fp + w_fn, 1)
        w_prec = w_tp / max(w_tp + w_fp, 1)
        w_rec = w_tp / max(w_tp + w_fn, 1)

        c_mac_iou = float(np.mean(comb_ious))
        c_mic_iou = c_tp / max(c_tp + c_fp + c_fn, 1)
        c_prec = c_tp / max(c_tp + c_fp, 1)
        c_rec = c_tp / max(c_tp + c_fn, 1)
        c_f1 = 2.0 * c_prec * c_rec / max(c_prec + c_rec, 1e-9)

        print(
            f"{name:<19} | {w_iou:8.4f} {w_prec:8.4f} {w_rec:7.4f} | "
            f"{c_mac_iou:7.4f} {c_mic_iou:7.4f} {c_prec:7.4f} {c_rec:7.4f} {c_f1:6.4f} | "
            f"{white_lat_ms:6.2f}ms {est_filter_ms:6.2f}ms"
        )

        summary_rows.append({
            "variant": name,
            "white_only_micro_iou": f"{w_iou:.4f}",
            "white_only_micro_prec": f"{w_prec:.4f}",
            "white_only_micro_rec": f"{w_rec:.4f}",
            "comb_macro_iou": f"{c_mac_iou:.4f}",
            "comb_micro_iou": f"{c_mic_iou:.4f}",
            "comb_micro_prec": f"{c_prec:.4f}",
            "comb_micro_rec": f"{c_rec:.4f}",
            "comb_micro_f1": f"{c_f1:.4f}",
            "white_latency_ms": f"{white_lat_ms:.2f}",
            "est_filter_latency_ms": f"{est_filter_ms:.2f}",
        })

    print("=" * 116)

    # Generate 2x4 side-by-side comparison grids for key frames
    for idx, stem in enumerate(stems):
        if stem in key_frames:
            save_2x4_comparison_grid(
                os.path.join(comp_dir, f"compare_{stem}.png"),
                stem,
                bevs[idx],
                gts[idx],
                variant_names,
                key_frame_preds[stem],
                key_frame_metrics[stem],
            )

    summary_csv = os.path.join(args.output, "white_ablation_summary.csv")
    with open(summary_csv, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(summary_rows[0].keys()))
        writer.writeheader()
        writer.writerows(summary_rows)

    print(f"Saved master summary  -> {summary_csv}")
    print(f"Saved 8 variant dirs  -> {args.output}/<variant>/")
    print(f"Saved 2x4 comparisons -> {comp_dir}/")


if __name__ == "__main__":
    main()
