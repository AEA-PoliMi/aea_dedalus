"""
Round 2 Tuned White Mask Showdown (v11): Fixing the Exact Bottlenecks Found in v10.

Applies the two diagnostic fixes identified in v10_ablation_white:
    1. Replacing narrow Gaussian background (sigma=9.5 px) in W1/W7 with uniform box
       background (`cv2.blur` / `ADAPTIVE_THRESH_MEAN_C`) so the 15-px lane stripe does
       not self-cancel its own local background (and runs in O(1) SIMD time!).
    2. Pre-smoothing with 5x5 Gaussian blur before Morphological Top-Hat (`T6`/`T7`) so
       single dark asphalt pebbles (L~85) do not drag down the local morphological minimum.

Variants benchmarked across all 50 frames (with fixed v9 Yellow + CV_32F NMS Sobel):
    - T0_Baseline:             v9 hardcoded L >= 170
    - T1_Global_Adaptive:      Per-frame L >= road_median + 30
    - T2_CLAHE:                CLAHE (clip=2.0, 8x8) >= 175
    - T3_Adaptive_Mean:        cv2.adaptiveThreshold(MEAN_C, blockSize=61, C=-22)
    - T4_BoxDoG_61:            GaussianBlur(5x5) - BoxBlur(61x61) >= 22
    - T5_BoxDoG_81:            GaussianBlur(5x5) - BoxBlur(81x81) >= 25
    - T6_Smooth_TopHat_1D:     GaussianBlur(5x5) -> TopHat(51x1) >= 28
    - T7_Smooth_TopHat_Dual1D: GaussianBlur(5x5) -> max(TopHat(51x1), TopHat(1x51)) >= 28

Usage:
    python scripts/ablation_white_v2.py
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


_K_TOPHAT_H = cv2.getStructuringElement(cv2.MORPH_RECT, (51, 1))
_K_TOPHAT_V = cv2.getStructuringElement(cv2.MORPH_RECT, (1, 51))
_CLAHE = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))


def _extract_l_and_fill_fov(bev_bgr: np.ndarray) -> Tuple[np.ndarray, np.ndarray, int]:
    """Extracts HLS L-channel and fills black out-of-bounds BEV corners with road median."""
    hls = cv2.cvtColor(bev_bgr, cv2.COLOR_BGR2HLS)
    l_channel = hls[:, :, 1]
    valid_fov = l_channel > 0
    sub = l_channel[::8, ::8]
    sub_valid = sub[sub > 0]
    road_med = int(np.median(sub_valid)) if sub_valid.size > 0 else 125
    l_filled = l_channel.copy()
    l_filled[~valid_fov] = road_med
    return l_filled, valid_fov, road_med


def t0_baseline(bev_bgr: np.ndarray, cf: ColorLaneFilter) -> np.ndarray:
    return cf.extract_white_mask(bev_bgr)


def t1_global_adaptive(bev_bgr: np.ndarray) -> np.ndarray:
    hls = cv2.cvtColor(bev_bgr, cv2.COLOR_BGR2HLS)
    l_channel = hls[:, :, 1]
    sub = l_channel[::8, ::8]
    sub_valid = sub[sub > 0]
    road_med = int(np.median(sub_valid)) if sub_valid.size > 0 else 125
    thresh = min(road_med + 30, 250)
    return (l_channel >= thresh).astype(np.uint8)


def t2_clahe(bev_bgr: np.ndarray) -> np.ndarray:
    l_filled, valid_fov, _ = _extract_l_and_fill_fov(bev_bgr)
    l_eq = _CLAHE.apply(l_filled)
    return ((l_eq >= 175) & valid_fov).astype(np.uint8)


def t3_adaptive_mean(bev_bgr: np.ndarray) -> np.ndarray:
    l_filled, valid_fov, _ = _extract_l_and_fill_fov(bev_bgr)
    mask_255 = cv2.adaptiveThreshold(
        l_filled,
        maxValue=255,
        adaptiveMethod=cv2.ADAPTIVE_THRESH_MEAN_C,
        thresholdType=cv2.THRESH_BINARY,
        blockSize=61,
        C=-22,
    )
    return ((mask_255 > 0) & valid_fov).astype(np.uint8)


def t4_box_dog_61(bev_bgr: np.ndarray) -> np.ndarray:
    """Fast O(1) Box-Background DoG: Blur(5x5) - BoxBlur(61x61) >= 22."""
    l_filled, valid_fov, _ = _extract_l_and_fill_fov(bev_bgr)
    fg = cv2.GaussianBlur(l_filled, (5, 5), 0)
    bg = cv2.blur(l_filled, (61, 61))
    dog = cv2.subtract(fg, bg)
    return ((dog >= 22) & valid_fov).astype(np.uint8)


def t5_box_dog_81(bev_bgr: np.ndarray) -> np.ndarray:
    """Wider O(1) Box-Background DoG: Blur(5x5) - BoxBlur(81x81) >= 25."""
    l_filled, valid_fov, _ = _extract_l_and_fill_fov(bev_bgr)
    fg = cv2.GaussianBlur(l_filled, (5, 5), 0)
    bg = cv2.blur(l_filled, (81, 81))
    dog = cv2.subtract(fg, bg)
    return ((dog >= 25) & valid_fov).astype(np.uint8)


def t6_smooth_tophat_1d(bev_bgr: np.ndarray) -> np.ndarray:
    """Pre-smoothed 1D Horizontal Top-Hat: Blur(5x5) -> TopHat(51x1) >= 28."""
    l_filled, valid_fov, _ = _extract_l_and_fill_fov(bev_bgr)
    smooth = cv2.GaussianBlur(l_filled, (5, 5), 0)
    tophat = cv2.morphologyEx(smooth, cv2.MORPH_TOPHAT, _K_TOPHAT_H)
    return ((tophat >= 28) & valid_fov).astype(np.uint8)


def t7_smooth_tophat_dual1d(bev_bgr: np.ndarray) -> np.ndarray:
    """Pre-smoothed Dual-1D Top-Hat: Blur(5x5) -> max(TopHat_H, TopHat_V) >= 28."""
    l_filled, valid_fov, _ = _extract_l_and_fill_fov(bev_bgr)
    smooth = cv2.GaussianBlur(l_filled, (5, 5), 0)
    th_h = cv2.morphologyEx(smooth, cv2.MORPH_TOPHAT, _K_TOPHAT_H)
    th_v = cv2.morphologyEx(smooth, cv2.MORPH_TOPHAT, _K_TOPHAT_V)
    tophat = np.maximum(th_h, th_v)
    return ((tophat >= 28) & valid_fov).astype(np.uint8)


def save_2x4_comparison_grid(
    out_path: str,
    frame_name: str,
    bev_bgr: np.ndarray,
    gt_bev: np.ndarray,
    variant_names: List[str],
    variant_preds: Dict[str, np.ndarray],
    variant_metrics: Dict[str, FrameMetrics],
) -> None:
    font = cv2.FONT_HERSHEY_SIMPLEX
    panels = []
    for name in variant_names:
        pred = variant_preds[name]
        m = variant_metrics[name]
        conf = LaneEvaluator.create_confusion_overlay(pred, gt_bev)
        blended = cv2.addWeighted(bev_bgr, 0.35, conf, 0.85, 0.0)
        small = cv2.resize(blended, (480, 270), interpolation=cv2.INTER_AREA)
        cv2.putText(small, f"{name} ({frame_name})", (10, 22), font, 0.50, (255, 255, 255), 2, cv2.LINE_AA)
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

    cv2.imwrite(out_path, np.vstack((np.hstack(panels[:4]), np.hstack(panels[4:]))))


def create_eval_overlay(
    bev_bgr: np.ndarray,
    gt_bev: np.ndarray,
    pred_bev: np.ndarray,
    metrics: FrameMetrics,
    variant_name: str,
    frame_name: str,
) -> np.ndarray:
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


def _select_key_frames(stems: List[str], num_grids: int) -> set:
    """Selects evenly spaced representative frame stems across any dataset."""
    if not stems or num_grids <= 0:
        return set()
    if len(stems) <= num_grids:
        return set(stems)
    indices = np.linspace(0, len(stems) - 1, num_grids, dtype=int)
    return {stems[int(i)] for i in indices}


def main() -> None:
    parser = argparse.ArgumentParser(description="Run dataset-agnostic Round 2 tuned White Mask showdown (T0 -> T7).")
    parser.add_argument("--rgb", type=str, default="scripts/rgb", help="Directory containing RGB frames (*.png).")
    parser.add_argument("--seg", type=str, default="scripts/segmentation", help="Directory containing CARLA segmentation masks (*.png).")
    parser.add_argument("--output", type=str, default="scripts/output_images/v11_ablation_white_tuned", help="Output directory for CSVs and overlays.")
    parser.add_argument("--camera-info", type=str, default=None, help="Optional path to session camera_info.json (auto-detected beside --rgb if omitted).")
    parser.add_argument("--num-grids", type=int, default=8, help="Number of evenly spaced 2x4 comparison grids to save.")
    parser.add_argument("--white-start-idx", type=int, default=0, help="Optional start index for standalone white-only metrics (default: 0 = all frames).")
    parser.add_argument("--no-frame-images", action="store_true", help="Skip saving per-frame overlays (saves only CSVs and 2x4 grids).")
    args = parser.parse_args()

    cam_json = args.camera_info or os.path.join(os.path.dirname(os.path.abspath(args.rgb)), "camera_info.json")
    if os.path.exists(cam_json):
        print(f"Loading camera geometry from {cam_json}")
        perspective = PerspectiveTransformer.from_camera_info_json(cam_json)
    else:
        perspective = PerspectiveTransformer()
    color_filter = ColorLaneFilter()
    evaluator = LaneEvaluator()

    variants: List[Tuple[str, Callable[[np.ndarray], np.ndarray]]] = [
        ("T0_Baseline", lambda img: t0_baseline(img, color_filter)),
        ("T1_Global_Med30", t1_global_adaptive),
        ("T2_CLAHE", t2_clahe),
        ("T3_Adaptive_Mean", t3_adaptive_mean),
        ("T4_BoxDoG_61", t4_box_dog_61),
        ("T5_BoxDoG_81", t5_box_dog_81),
        ("T6_Smooth_TH1D", t6_smooth_tophat_1d),
        ("T7_Smooth_THDual", t7_smooth_tophat_dual1d),
    ]
    variant_names = [v[0] for v in variants]

    rgb_paths = sorted(glob.glob(os.path.join(args.rgb, "*.png")))
    if not rgb_paths:
        print(f"[ERROR] No PNG frames found in {args.rgb}")
        sys.exit(1)

    print(f"Loading and pre-warping {len(rgb_paths)} frames from {args.rgb}...")
    stems, bevs, gts, fixed_ys_masks = [], [], [], []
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
        gt_bev = evaluator.warp_gt_to_bev(
            evaluator.extract_gt_mask(seg_img),
            perspective.homography_matrix,
            img_width=perspective.config.img_width,
            img_height=perspective.config.img_height,
        )
        ys_mask = (color_filter.extract_yellow_mask(bev_bgr) | color_filter.extract_sobel_mask(bev_bgr)).astype(np.uint8)
        stems.append(stem)
        bevs.append(bev_bgr)
        gts.append(gt_bev)
        fixed_ys_masks.append(ys_mask)

    if not stems:
        print(f"[ERROR] No matching RGB/segmentation frame pairs found between {args.rgb} and {args.seg}")
        sys.exit(1)

    comp_dir = os.path.join(args.output, "comparison_grids")
    os.makedirs(comp_dir, exist_ok=True)
    for name in variant_names:
        os.makedirs(os.path.join(args.output, name), exist_ok=True)

    key_frames = _select_key_frames(stems, args.num_grids)
    key_frame_preds: Dict[str, Dict[str, np.ndarray]] = {s: {} for s in key_frames}
    key_frame_metrics: Dict[str, Dict[str, FrameMetrics]] = {s: {} for s in key_frames}

    _ = color_filter.extract_yellow_mask(bevs[0])
    _ = color_filter.extract_sobel_mask(bevs[0])
    t0 = time.perf_counter()
    for b in bevs:
        _ = color_filter.extract_yellow_mask(b)
        _ = color_filter.extract_sobel_mask(b)
    ys_latency_ms = (time.perf_counter() - t0) * 1000.0 / len(bevs)

    n_frames = len(stems)
    summary_rows = []
    print("\n" + "=" * 116)
    print(f"  ROUND 2 TUNED WHITE MASK SHOWDOWN ({n_frames} FRAMES, FIXED v9 YELLOW + SOBEL)")
    print("=" * 116)
    print(
        f"{'Variant':<19} | {'Standalone White Micro':^25} | {'Full Combined (W|Y|S)':^34} | {'Latency (ms)':^18}"
    )
    print(
        f"{'':<19} | {'IoU':>8} {'Prec':>8} {'Rec':>7} | {'MacIoU':>7} {'MicIoU':>7} {'Prec':>7} {'Rec':>7} {'F1':>6} | {'White':>7} {'Filter':>8}"
    )
    print("-" * 116)

    for name, white_fn in variants:
        variant_dir = os.path.join(args.output, name)
        _ = white_fn(bevs[0])
        t0 = time.perf_counter()
        white_masks = [white_fn(b) for b in bevs]
        white_lat_ms = (time.perf_counter() - t0) * 1000.0 / n_frames
        est_filter_ms = white_lat_ms + ys_latency_ms

        w_tp = w_fp = w_fn = 0
        c_tp = c_fp = c_fn = 0
        comb_ious: List[float] = []
        csv_rows = []

        for idx, (stem, bev_bgr, gt_bev, w_mask, ys_mask) in enumerate(
            zip(stems, bevs, gts, white_masks, fixed_ys_masks)
        ):
            if idx >= args.white_start_idx:
                wm = evaluator.compute_metrics(w_mask, gt_bev)
                w_tp += wm.tp
                w_fp += wm.fp
                w_fn += wm.fn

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
            if not args.no_frame_images:
                overlay = create_eval_overlay(bev_bgr, gt_bev, combined, cm, name, stem)
                cv2.imwrite(os.path.join(variant_dir, f"{stem}.png"), overlay)

            if stem in key_frames:
                key_frame_preds[stem][name] = combined
                key_frame_metrics[stem][name] = cm

        with open(os.path.join(variant_dir, "evaluation_metrics.csv"), "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=["frame", "tp", "fp", "fn", "iou", "precision", "recall", "f1_score"])
            writer.writeheader()
            writer.writerows(csv_rows)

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
            "n_frames": n_frames,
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

    summary_csv = os.path.join(args.output, "white_ablation_v2_summary.csv")
    with open(summary_csv, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(summary_rows[0].keys()))
        writer.writeheader()
        writer.writerows(summary_rows)
    print(f"Saved master summary  -> {summary_csv}")
    print(f"Saved 8 variant dirs  -> {args.output}/<variant>/")
    print(f"Saved 2x4 comparisons -> {comp_dir}/")


if __name__ == "__main__":
    main()
