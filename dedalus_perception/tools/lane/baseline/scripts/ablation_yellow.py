"""
8-Way Yellow Mask Ablation Study (Y0 -> Y7): Chrominance & Local Contrast Showdown.

Evaluates 8 physically distinct yellow lane isolation strategies while keeping the
White Mask and Sobel-X Mask fixed to the current `ColorLaneFilter` (v9) baseline.
Fully dataset-agnostic: works on any CARLA `--rgb` / `--seg` recording regardless
of frame numbering, weather condition, or yellow/white lane mix.

Variants benchmarked:
    - Y0_Baseline:       v9 hardcoded LAB B >= 140
    - Y1_LAB_MedOffset:  Per-frame road-median white-balanced LAB B >= max(med_B + 10, 136)
    - Y2_LAB_AB_Gate:    2D LAB (A, B) chromaticity gate (white-balanced B + upper A bound
                         to reject red/orange/brown distractors)
    - Y3_HSV_Yellow:     Shadow-invariant HSV gate (H in [15, 38], S >= 55, V >= 50)
    - Y4_NormYellowIdx:  Normalized Yellowness Index (R+G-2B)/(R+G+B+eps) >= 0.14
    - Y5_NYI_Adaptive:   White-balanced + shadow-invariant NYI >= max(med_NYI + 0.07, 0.12)
    - Y6_LAB_BoxDoG:     Isotropic local background subtraction Blur(5)-Box(61) >= 10 & B >= 136
    - Y7_LAB_DualTH:     Dual-1D Top-Hat Blur(5)->max(TH 51x1, TH 1x51) >= 12 & B >= 136

Usage:
    python scripts/ablation_yellow.py --rgb scripts/rgb --seg scripts/segmentation --output scripts/output_images/ablation_yellow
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


def _valid_fov_mask(bev_bgr: np.ndarray) -> np.ndarray:
    """Boolean mask of valid in-FOV BEV pixels (non-black warped region)."""
    return (bev_bgr[:, :, 0] > 0) | (bev_bgr[:, :, 1] > 0) | (bev_bgr[:, :, 2] > 0)


def _extract_lab_b_and_fill_fov(bev_bgr: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray, int, int]:
    """
    Converts BEV BGR to LAB, computes fast subsampled road medians for A and B,
    and fills black out-of-bounds BEV triangles with the road median B so local
    spatial filters never fire along the diagonal warp borders.
    """
    valid_fov = _valid_fov_mask(bev_bgr)
    lab = cv2.cvtColor(bev_bgr, cv2.COLOR_BGR2LAB)
    a_ch = lab[:, :, 1]
    b_ch = lab[:, :, 2]

    sub_valid = valid_fov[::8, ::8]
    sub_b = b_ch[::8, ::8][sub_valid]
    sub_a = a_ch[::8, ::8][sub_valid]
    road_med_b = int(np.median(sub_b)) if sub_b.size > 0 else 132
    road_med_a = int(np.median(sub_a)) if sub_a.size > 0 else 128

    b_filled = b_ch.copy()
    b_filled[~valid_fov] = road_med_b
    return a_ch, b_filled, valid_fov, road_med_a, road_med_b


def y0_baseline(bev_bgr: np.ndarray, cf: ColorLaneFilter) -> np.ndarray:
    """Y0: Current v9 hardcoded LAB B >= 140."""
    return cf.extract_yellow_mask(bev_bgr)


def y1_lab_med_offset(bev_bgr: np.ndarray) -> np.ndarray:
    """Y1: Road-median white-balanced LAB B >= max(road_med_B + 10, 136)."""
    valid_fov = _valid_fov_mask(bev_bgr)
    lab = cv2.cvtColor(bev_bgr, cv2.COLOR_BGR2LAB)
    b_ch = lab[:, :, 2]
    sub_b = b_ch[::8, ::8][valid_fov[::8, ::8]]
    road_med_b = int(np.median(sub_b)) if sub_b.size > 0 else 132
    thresh = min(max(road_med_b + 10, 136), 245)
    return ((b_ch >= thresh) & valid_fov).astype(np.uint8)


def y2_lab_ab_gate(bev_bgr: np.ndarray) -> np.ndarray:
    """Y2: Joint LAB (A, B) chromaticity gate rejecting warm red/orange/brown distractors."""
    valid_fov = _valid_fov_mask(bev_bgr)
    lab = cv2.cvtColor(bev_bgr, cv2.COLOR_BGR2LAB)
    a_ch = lab[:, :, 1]
    b_ch = lab[:, :, 2]
    sub_valid = valid_fov[::8, ::8]
    sub_b = b_ch[::8, ::8][sub_valid]
    sub_a = a_ch[::8, ::8][sub_valid]
    road_med_b = int(np.median(sub_b)) if sub_b.size > 0 else 132
    road_med_a = int(np.median(sub_a)) if sub_a.size > 0 else 128
    b_thresh = min(max(road_med_b + 10, 136), 245)
    a_max = min(road_med_a + 12, 146)
    a_min = max(road_med_a - 25, 100)
    return ((b_ch >= b_thresh) & (a_ch >= a_min) & (a_ch <= a_max) & valid_fov).astype(np.uint8)


def y3_hsv_yellow(bev_bgr: np.ndarray) -> np.ndarray:
    """Y3: Shadow-invariant HSV Hue + Saturation + Value yellow gate."""
    hsv = cv2.cvtColor(bev_bgr, cv2.COLOR_BGR2HSV)
    mask_255 = cv2.inRange(hsv, np.array([15, 55, 50], dtype=np.uint8), np.array([38, 255, 255], dtype=np.uint8))
    return (mask_255 > 0).astype(np.uint8)


def y4_norm_yellow_idx(bev_bgr: np.ndarray) -> np.ndarray:
    """Y4: Photometric Normalized Yellowness Index (R + G - 2B) / (R + G + B + eps)."""
    valid_fov = _valid_fov_mask(bev_bgr)
    b = bev_bgr[:, :, 0].astype(np.float32)
    g = bev_bgr[:, :, 1].astype(np.float32)
    r = bev_bgr[:, :, 2].astype(np.float32)
    denom = r + g + b + np.float32(1e-5)
    nyi = (r + g - np.float32(2.0) * b) / denom
    mask = (nyi >= np.float32(0.14)) & (r > b + np.float32(12.0)) & (g > b + np.float32(10.0)) & valid_fov
    return mask.astype(np.uint8)


def y5_nyi_adaptive(bev_bgr: np.ndarray) -> np.ndarray:
    """Y5: White-balanced + shadow-invariant Normalized Yellowness Index."""
    valid_fov = _valid_fov_mask(bev_bgr)
    b = bev_bgr[:, :, 0].astype(np.float32)
    g = bev_bgr[:, :, 1].astype(np.float32)
    r = bev_bgr[:, :, 2].astype(np.float32)
    denom = r + g + b + np.float32(1e-5)
    nyi = (r + g - np.float32(2.0) * b) / denom

    sub_valid = valid_fov[::8, ::8]
    sub_nyi = nyi[::8, ::8][sub_valid]
    road_med_nyi = float(np.median(sub_nyi)) if sub_nyi.size > 0 else 0.07
    thresh = np.float32(max(road_med_nyi + 0.07, 0.12))

    mask = (nyi >= thresh) & (r > b + np.float32(10.0)) & (g > b + np.float32(8.0)) & valid_fov
    return mask.astype(np.uint8)


def y6_lab_box_dog(bev_bgr: np.ndarray) -> np.ndarray:
    """Y6: Isotropic local Box-DoG on LAB B (Blur 5x5 - Box 61x61 >= 10) with neutral floor."""
    _, b_filled, valid_fov, _, _ = _extract_lab_b_and_fill_fov(bev_bgr)
    b_smooth = cv2.GaussianBlur(b_filled, (5, 5), 0)
    b_bg = cv2.blur(b_filled, (61, 61))
    diff = cv2.subtract(b_smooth, b_bg)
    return ((diff >= 10) & (b_filled >= 136) & valid_fov).astype(np.uint8)


def y7_lab_dual_tophat(bev_bgr: np.ndarray) -> np.ndarray:
    """Y7: Smoothed Dual-1D Top-Hat (51x1 & 1x51) on LAB B with neutral floor."""
    _, b_filled, valid_fov, _, _ = _extract_lab_b_and_fill_fov(bev_bgr)
    b_smooth = cv2.GaussianBlur(b_filled, (5, 5), 0)
    th_h = cv2.morphologyEx(b_smooth, cv2.MORPH_TOPHAT, _K_TOPHAT_H)
    th_v = cv2.morphologyEx(b_smooth, cv2.MORPH_TOPHAT, _K_TOPHAT_V)
    th_dual = cv2.max(th_h, th_v)
    return ((th_dual >= 12) & (b_filled >= 136) & valid_fov).astype(np.uint8)


def create_eval_overlay(
    bev_bgr: np.ndarray,
    gt_bev: np.ndarray,
    pred_mask: np.ndarray,
    metrics: FrameMetrics,
    variant_name: str,
    frame_stem: str,
) -> np.ndarray:
    """Creates a 2x2 TP (green) / FP (red) / FN (blue) evaluation quad matching ablation_white_v2."""
    gt_vis = cv2.cvtColor(gt_bev * 255, cv2.COLOR_GRAY2BGR)
    pred_vis = cv2.cvtColor(pred_mask * 255, cv2.COLOR_GRAY2BGR)
    conf = LaneEvaluator.create_confusion_overlay(pred_mask, gt_bev)
    blended = cv2.addWeighted(bev_bgr, 0.35, conf, 0.85, 0.0)

    font = cv2.FONT_HERSHEY_SIMPLEX
    lines = [
        f"{variant_name} | Frame: {frame_stem}",
        f"IoU: {metrics.iou:.3f} | F1: {metrics.f1_score:.3f}",
        f"Prec: {metrics.precision:.3f} | Rec: {metrics.recall:.3f}",
        "Green=TP  Red=FP  Blue=FN",
    ]
    for i, text in enumerate(lines):
        cv2.putText(blended, text, (15, 30 + i * 28), font, 0.65, (255, 255, 255), 2, cv2.LINE_AA)

    return np.vstack((np.hstack((bev_bgr, gt_vis)), np.hstack((pred_vis, blended))))


def save_2x4_comparison_grid(
    out_path: str,
    frame_stem: str,
    bev_bgr: np.ndarray,
    gt_bev: np.ndarray,
    variant_names: List[str],
    pred_masks: Dict[str, np.ndarray],
    metrics_by_variant: Dict[str, FrameMetrics],
) -> None:
    """Saves a 2x4 comparison montage (all 8 variants at half scale -> 1920x540)."""
    panels = []
    font = cv2.FONT_HERSHEY_SIMPLEX
    for name in variant_names:
        m = metrics_by_variant[name]
        conf = LaneEvaluator.create_confusion_overlay(pred_masks[name], gt_bev)
        blended = cv2.addWeighted(bev_bgr, 0.35, conf, 0.85, 0.0)
        panel = cv2.resize(blended, (480, 270), interpolation=cv2.INTER_AREA)
        cv2.rectangle(panel, (0, 0), (480, 48), (0, 0, 0), -1)
        cv2.putText(panel, name, (8, 19), font, 0.56, (0, 255, 255), 1, cv2.LINE_AA)
        cv2.putText(
            panel,
            f"IoU:{m.iou:.3f} P:{m.precision:.3f} R:{m.recall:.3f} FP:{m.fp}",
            (8, 40),
            font,
            0.46,
            (255, 255, 255),
            1,
            cv2.LINE_AA,
        )
        panels.append(panel)

    top_row = np.hstack(panels[:4])
    bot_row = np.hstack(panels[4:8])
    grid = np.vstack((top_row, bot_row))
    cv2.putText(
        grid,
        f"Frame {frame_stem} (Combined W|Y|S) | Green=TP  Red=FP  Blue=FN",
        (12, grid.shape[0] - 10),
        font,
        0.55,
        (255, 255, 255),
        1,
        cv2.LINE_AA,
    )
    cv2.imwrite(out_path, grid)


def _select_key_frames(stems: List[str], num_grids: int) -> set:
    """Selects evenly spaced representative frame stems across any dataset."""
    if not stems or num_grids <= 0:
        return set()
    if len(stems) <= num_grids:
        return set(stems)
    indices = np.linspace(0, len(stems) - 1, num_grids, dtype=int)
    return {stems[int(i)] for i in indices}


def main() -> None:
    parser = argparse.ArgumentParser(description="Run 8-way Yellow Mask ablation showdown (Y0 -> Y7).")
    parser.add_argument("--rgb", type=str, default="scripts/rgb", help="Directory containing RGB frames (*.png).")
    parser.add_argument("--seg", type=str, default="scripts/segmentation", help="Directory containing CARLA segmentation masks (*.png).")
    parser.add_argument("--output", type=str, default="scripts/output_images/ablation_yellow", help="Output directory for CSVs and overlays.")
    parser.add_argument("--camera-info", type=str, default=None, help="Optional path to session camera_info.json (auto-detected beside --rgb if omitted).")
    parser.add_argument("--num-grids", type=int, default=8, help="Number of evenly-spaced 2x4 comparison grids to save.")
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
        ("Y0_Baseline", lambda img: y0_baseline(img, color_filter)),
        ("Y1_LAB_MedOff", y1_lab_med_offset),
        ("Y2_LAB_AB_Gate", y2_lab_ab_gate),
        ("Y3_HSV_Yellow", y3_hsv_yellow),
        ("Y4_NormYellow", y4_norm_yellow_idx),
        ("Y5_NYI_Adapt", y5_nyi_adaptive),
        ("Y6_LAB_BoxDoG", y6_lab_box_dog),
        ("Y7_LAB_DualTH", y7_lab_dual_tophat),
    ]
    variant_names = [v[0] for v in variants]

    rgb_paths = sorted(glob.glob(os.path.join(args.rgb, "*.png")))
    if not rgb_paths:
        print(f"[ERROR] No PNG frames found in {args.rgb}")
        sys.exit(1)

    print(f"Loading and pre-warping {len(rgb_paths)} frames from {args.rgb}...")
    stems, bevs, gts, fixed_ws_masks = [], [], [], []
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
        ws_mask = (color_filter.extract_white_mask(bev_bgr) | color_filter.extract_sobel_mask(bev_bgr)).astype(np.uint8)
        stems.append(stem)
        bevs.append(bev_bgr)
        gts.append(gt_bev)
        fixed_ws_masks.append(ws_mask)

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

    # Measure fixed White + Sobel latency once across the dataset
    _ = color_filter.extract_white_mask(bevs[0])
    _ = color_filter.extract_sobel_mask(bevs[0])
    t0 = time.perf_counter()
    for b in bevs:
        _ = color_filter.extract_white_mask(b)
        _ = color_filter.extract_sobel_mask(b)
    ws_latency_ms = (time.perf_counter() - t0) * 1000.0 / len(bevs)

    summary_rows = []
    n_frames = len(stems)
    print("\n" + "=" * 124)
    print(f"  8-WAY YELLOW MASK ABLATION SHOWDOWN ({n_frames} FRAMES, FIXED v9 WHITE + SOBEL)")
    print("=" * 124)
    print(
        f"{'Variant':<17} | {'Standalone Yellow (All Frames)':^28} | {'Full Combined (W|Y|S)':^38} | {'Latency (ms)':^18}"
    )
    print(
        f"{'':<17} | {'Prec':>7} {'Rec':>7} {'TotalFP':>12} | {'MacIoU':>7} {'MicIoU':>7} {'Prec':>7} {'Rec':>7} {'F1':>6} | {'Yellow':>7} {'Filter':>8}"
    )
    print("-" * 124)

    for name, yellow_fn in variants:
        variant_dir = os.path.join(args.output, name)
        _ = yellow_fn(bevs[0])  # Warmup
        t0 = time.perf_counter()
        yellow_masks = [yellow_fn(b) for b in bevs]
        yellow_lat_ms = (time.perf_counter() - t0) * 1000.0 / n_frames
        est_filter_ms = yellow_lat_ms + ws_latency_ms

        y_tp = y_fp = y_fn = 0
        c_tp = c_fp = c_fn = 0
        comb_ious: List[float] = []
        csv_rows = []

        for stem, bev_bgr, gt_bev, y_mask, ws_mask in zip(stems, bevs, gts, yellow_masks, fixed_ws_masks):
            ym = evaluator.compute_metrics(y_mask, gt_bev)
            y_tp += ym.tp
            y_fp += ym.fp
            y_fn += ym.fn

            combined = (y_mask | ws_mask).astype(np.uint8)
            cm = evaluator.compute_metrics(combined, gt_bev, latency_ms=est_filter_ms)
            c_tp += cm.tp
            c_fp += cm.fp
            c_fn += cm.fn
            comb_ious.append(cm.iou)

            csv_rows.append({
                "frame": stem,
                "y_tp": ym.tp,
                "y_fp": ym.fp,
                "y_fn": ym.fn,
                "y_prec": f"{ym.precision:.4f}",
                "y_rec": f"{ym.recall:.4f}",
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
            writer = csv.DictWriter(
                f,
                fieldnames=[
                    "frame", "y_tp", "y_fp", "y_fn", "y_prec", "y_rec",
                    "tp", "fp", "fn", "iou", "precision", "recall", "f1_score",
                ],
            )
            writer.writeheader()
            writer.writerows(csv_rows)

        y_prec = y_tp / max(y_tp + y_fp, 1)
        y_rec = y_tp / max(y_tp + y_fn, 1)
        c_mac_iou = float(np.mean(comb_ious))
        c_mic_iou = c_tp / max(c_tp + c_fp + c_fn, 1)
        c_prec = c_tp / max(c_tp + c_fp, 1)
        c_rec = c_tp / max(c_tp + c_fn, 1)
        c_f1 = 2.0 * c_prec * c_rec / max(c_prec + c_rec, 1e-9)

        print(
            f"{name:<17} | {y_prec:7.4f} {y_rec:7.4f} {y_fp:12d} | "
            f"{c_mac_iou:7.4f} {c_mic_iou:7.4f} {c_prec:7.4f} {c_rec:7.4f} {c_f1:6.4f} | "
            f"{yellow_lat_ms:6.2f}ms {est_filter_ms:6.2f}ms"
        )
        summary_rows.append({
            "variant": name,
            "n_frames": n_frames,
            "yellow_micro_prec": f"{y_prec:.4f}",
            "yellow_micro_rec": f"{y_rec:.4f}",
            "yellow_total_fp": y_fp,
            "comb_macro_iou": f"{c_mac_iou:.4f}",
            "comb_micro_iou": f"{c_mic_iou:.4f}",
            "comb_micro_prec": f"{c_prec:.4f}",
            "comb_micro_rec": f"{c_rec:.4f}",
            "comb_micro_f1": f"{c_f1:.4f}",
            "yellow_latency_ms": f"{yellow_lat_ms:.2f}",
            "est_filter_latency_ms": f"{est_filter_ms:.2f}",
        })

    print("=" * 124)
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

    summary_csv = os.path.join(args.output, "yellow_ablation_summary.csv")
    with open(summary_csv, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(summary_rows[0].keys()))
        writer.writeheader()
        writer.writerows(summary_rows)
    print(f"Saved master summary  -> {summary_csv}")
    print(f"Saved 8 variant dirs  -> {args.output}/<variant>/")
    print(f"Saved 2x4 comparisons -> {comp_dir}/")


if __name__ == "__main__":
    main()
