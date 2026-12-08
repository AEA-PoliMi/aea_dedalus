"""
Standalone test, visualization, and evaluation script for `SlidingWindowDetector.detect()`
(longitudinal mask filtering -> column histogram anchors -> bottom-to-top sliding windows).

Saves per-frame visual diagnostics, a CSV summary, and prints:
    1. Per-frame left/right cluster pixel counts, active windows, vertical spans, and validity.
    2. Quantitative comparison (Precision / Recall / IoU / F1) of Raw v9 Mask vs. Sliding-Window
       Clustered Mask against CARLA semantic segmentation ground truth (`RoadLine` tag 24).
    3. Clean in-memory latency breakdown per sub-stage (`filter_longitudinal_mask`,
       `find_lane_anchors`, `trace_windows`, and total `detect`).

Usage:
    python scripts/test_sliding_window.py [--rgb scripts/rgb] [--seg scripts/segmentation]
        [--output scripts/output_images/output_sliding_window]
"""

import argparse
import csv
import glob
import os
import sys
import time
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

from lane_detection.color_filter import ColorLaneFilter
from lane_detection.evaluation import FrameMetrics, LaneEvaluator
from lane_detection.perspective import PerspectiveTransformer
from lane_detection.sliding_window import (
    LaneCluster,
    SlidingWindowConfig,
    SlidingWindowDetector,
    SlidingWindowResult,
)


def cluster_to_binary_mask(result: SlidingWindowResult, shape: Tuple[int, int]) -> np.ndarray:
    """Reconstructs a binary {0, 1} BEV mask containing only valid clustered left/right pixels."""
    out = np.zeros(shape, dtype=np.uint8)
    if result.left.valid:
        out[result.left.y_coords, result.left.x_coords] = 1
    if result.right.valid:
        out[result.right.y_coords, result.right.x_coords] = 1
    return out


def _draw_cluster_windows(
    canvas: np.ndarray,
    cluster: LaneCluster,
    pixel_color: Tuple[int, int, int],
) -> None:
    """Paints clustered pixels and draws all sliding window boxes for one lane."""
    if cluster.x_coords.size > 0:
        color = pixel_color if cluster.valid else (140, 100, 140)
        canvas[cluster.y_coords, cluster.x_coords] = color

    for box in cluster.windows:
        if box.recentered:
            rect_color = (60, 235, 90) if cluster.valid else (80, 120, 220)
            thickness = 2
        else:
            rect_color = (105, 105, 105)
            thickness = 1

        cv2.rectangle(canvas, (box.x_low, box.y_low), (box.x_high - 1, box.y_high - 1), rect_color, thickness)
        if box.pixel_count > 0:
            cv2.putText(
                canvas,
                str(box.pixel_count),
                (box.x_low + 4, box.y_low + 15),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.38,
                rect_color,
                1,
                cv2.LINE_AA,
            )


def render_sliding_window_diagnostic(
    bev_bgr: np.ndarray,
    raw_mask: np.ndarray,
    result: SlidingWindowResult,
    frame_name: str,
    sw_metrics: Optional[FrameMetrics],
    n_windows: int,
) -> np.ndarray:
    """Renders a 960x574 diagnostic image (34px status bar + 960x540 BEV sliding-window trace)."""
    h, w = raw_mask.shape

    # Background: 35% dimmed BEV context
    canvas = (bev_bgr.astype(np.float32) * 0.35).astype(np.uint8)

    # Pixels removed by longitudinal filter -> muted crimson
    removed_wide = (raw_mask > 0) & (result.longitudinal_mask == 0)
    canvas[removed_wide] = (55, 55, 165)

    # Surviving longitudinal pixels outside sliding windows -> muted gray
    canvas[result.longitudinal_mask > 0] = (125, 125, 125)

    # Subtle vertical centerline
    cv2.line(canvas, (w // 2, 0), (w // 2, h - 1), (80, 80, 80), 1)

    # Draw left (cyan) and right (orange) clusters + windows
    _draw_cluster_windows(canvas, result.left, pixel_color=(255, 220, 40))
    _draw_cluster_windows(canvas, result.right, pixel_color=(40, 185, 255))

    # Top header bar (external to BEV canvas so row 0 is never occluded)
    header_h = 34
    header = np.full((header_h, w, 3), 20, dtype=np.uint8)

    l = result.left
    r = result.right
    l_str = (
        f"L: {l.x_coords.size}px ({l.active_windows}/{n_windows}w, span={l.y_span_px})"
        if l.valid
        else f"L: NONE ({l.x_coords.size}px)"
    )
    r_str = (
        f"R: {r.x_coords.size}px ({r.active_windows}/{n_windows}w, span={r.y_span_px})"
        if r.valid
        else f"R: NONE ({r.x_coords.size}px)"
    )

    cv2.putText(header, frame_name, (10, 23), cv2.FONT_HERSHEY_SIMPLEX, 0.56, (235, 235, 235), 1, cv2.LINE_AA)
    cv2.putText(header, l_str, (145, 23), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (255, 220, 40), 1, cv2.LINE_AA)
    cv2.putText(header, r_str, (430, 23), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (40, 185, 255), 1, cv2.LINE_AA)

    if sw_metrics is not None:
        m_str = f"SW IoU={sw_metrics.iou:.3f} P={sw_metrics.precision:.3f} R={sw_metrics.recall:.3f}"
        cv2.putText(header, m_str, (705, 23), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (140, 255, 140), 1, cv2.LINE_AA)

    return np.vstack((header, canvas))


def _aggregate_metrics(metrics_list: List[FrameMetrics]) -> Dict[str, float]:
    tp = sum(m.tp for m in metrics_list)
    fp = sum(m.fp for m in metrics_list)
    fn = sum(m.fn for m in metrics_list)
    micro_prec = tp / (tp + fp) if (tp + fp) > 0 else 1.0
    micro_rec = tp / (tp + fn) if (tp + fn) > 0 else 1.0
    micro_iou = tp / (tp + fp + fn) if (tp + fp + fn) > 0 else 1.0
    micro_f1 = 2 * tp / (2 * tp + fp + fn) if (2 * tp + fp + fn) > 0 else 1.0
    macro_iou = float(np.mean([m.iou for m in metrics_list]))
    return {
        "macro_iou": macro_iou,
        "micro_iou": micro_iou,
        "micro_prec": micro_prec,
        "micro_rec": micro_rec,
        "micro_f1": micro_f1,
        "fp": float(fp),
        "fn": float(fn),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Test SlidingWindowDetector on CARLA BEV frames.")
    parser.add_argument("--rgb", type=str, default="scripts/rgb", help="Directory of RGB frames.")
    parser.add_argument("--seg", type=str, default="scripts/segmentation", help="Directory of CARLA segmentation GT.")
    parser.add_argument(
        "--output",
        type=str,
        default="scripts/output_images/output_sliding_window",
        help="Output directory for diagnostic images and CSV summary.",
    )
    parser.add_argument(
        "--camera-info",
        type=str,
        default=None,
        help="Optional path to session camera_info.json (auto-detected beside --rgb if omitted).",
    )
    parser.add_argument("--n-windows", type=int, default=9, help="Number of stacked sliding windows.")
    parser.add_argument("--margin", type=int, default=75, help="Sliding window half-width (px).")
    parser.add_argument("--minpix", type=int, default=50, help="Min pixels to recenter window.")
    parser.add_argument("--slope-gain", type=float, default=0.5, help="Damped slope prediction gain [0, 1].")
    parser.add_argument("--no-frame-images", action="store_true", help="Skip saving per-frame overlay PNGs.")
    args = parser.parse_args()

    rgb_paths = sorted(
        glob.glob(os.path.join(args.rgb, "*.png"))
        + glob.glob(os.path.join(args.rgb, "*.jpg"))
    )
    if not rgb_paths:
        print(f"No images found in: {args.rgb}")
        return

    os.makedirs(args.output, exist_ok=True)

    cam_json = args.camera_info or os.path.join(os.path.dirname(os.path.abspath(args.rgb)), "camera_info.json")
    if os.path.exists(cam_json):
        print(f"Loading camera geometry from {cam_json}")
        perspective = PerspectiveTransformer.from_camera_info_json(cam_json)
    else:
        perspective = PerspectiveTransformer()
    color_filter = ColorLaneFilter()
    evaluator = LaneEvaluator()
    sw_config = SlidingWindowConfig(
        n_windows=args.n_windows,
        window_margin=args.margin,
        minpix=args.minpix,
        slope_prediction_gain=args.slope_gain,
    )
    detector = SlidingWindowDetector(sw_config)

    rows = []
    raw_masks_cache: List[np.ndarray] = []
    raw_metrics_all: List[FrameMetrics] = []
    sw_metrics_all: List[FrameMetrics] = []
    raw_metrics_normal: List[FrameMetrics] = []
    sw_metrics_normal: List[FrameMetrics] = []
    raw_metrics_crosswalk: List[FrameMetrics] = []
    sw_metrics_crosswalk: List[FrameMetrics] = []
    valid_widths_m: List[float] = []

    print(
        f"Testing SlidingWindowDetector on {len(rgb_paths)} frames "
        f"(n_win={sw_config.n_windows}, margin={sw_config.window_margin}, "
        f"minpix={sw_config.minpix}, slope_gain={sw_config.slope_prediction_gain})"
    )
    print("-" * 124)
    print(
        f"{'Frame':<12} | {'L_px':>5} {'L_w':>4} {'L_sp':>4} {'L_ok':>4} | "
        f"{'R_px':>5} {'R_w':>4} {'R_sp':>4} {'R_ok':>4} | {'W_m':>5} | "
        f"{'GT_px':>6} {'Raw_P':>6} {'SW_P':>6} {'Raw_R':>6} {'SW_R':>6} {'SW_IoU':>6}"
    )
    print("-" * 124)

    left_valid_count = 0
    right_valid_count = 0
    both_valid_count = 0

    for rgb_path in rgb_paths:
        frame_name = os.path.basename(rgb_path)
        img_bgr = cv2.imread(rgb_path)
        if img_bgr is None:
            continue

        bev_bgr = perspective.warp_to_bev(img_bgr)
        raw_mask = color_filter.filter(bev_bgr)
        raw_masks_cache.append(raw_mask)

        result = detector.detect(raw_mask)
        if result.left.valid:
            left_valid_count += 1
        if result.right.valid:
            right_valid_count += 1

        width_m: Optional[float] = None
        if (
            result.left.valid
            and result.right.valid
            and result.left.base_x is not None
            and result.right.base_x is not None
        ):
            both_valid_count += 1
            width_m = (result.right.base_x - result.left.base_x) * perspective.xm_per_pix
            valid_widths_m.append(width_m)

        # Optional Ground Truth evaluation
        seg_path = os.path.join(args.seg, frame_name)
        raw_m: Optional[FrameMetrics] = None
        sw_m: Optional[FrameMetrics] = None
        gt_px = 0
        if os.path.isfile(seg_path):
            seg_img = cv2.imread(seg_path, cv2.IMREAD_UNCHANGED)
            if seg_img is not None:
                gt_persp = evaluator.extract_gt_mask(seg_img)
                gt_bev = evaluator.warp_gt_to_bev(
                    gt_persp,
                    perspective.homography_matrix,
                    perspective.config.img_width,
                    perspective.config.img_height,
                )
                gt_px = int(np.sum(gt_bev > 0))
                sw_mask = cluster_to_binary_mask(result, raw_mask.shape)
                raw_m = evaluator.compute_metrics(raw_mask, gt_bev)
                sw_m = evaluator.compute_metrics(sw_mask, gt_bev)
                raw_metrics_all.append(raw_m)
                sw_metrics_all.append(sw_m)
                if 1000 < gt_px <= 45000:
                    raw_metrics_normal.append(raw_m)
                    sw_metrics_normal.append(sw_m)
                elif gt_px > 45000:
                    raw_metrics_crosswalk.append(raw_m)
                    sw_metrics_crosswalk.append(sw_m)

        l = result.left
        r = result.right
        wm_str = f"{width_m:.2f}" if width_m is not None else "  -  "
        gt_str = f"{gt_px}" if raw_m else "   -  "
        rp_str = f"{raw_m.precision:.3f}" if raw_m else "  -  "
        sp_str = f"{sw_m.precision:.3f}" if sw_m else "  -  "
        rr_str = f"{raw_m.recall:.3f}" if raw_m else "  -  "
        sr_str = f"{sw_m.recall:.3f}" if sw_m else "  -  "
        si_str = f"{sw_m.iou:.3f}" if sw_m else "  -  "

        print(
            f"{frame_name:<12} | {l.x_coords.size:>5} {l.active_windows:>4} {l.y_span_px:>4} {str(l.valid):>4} | "
            f"{r.x_coords.size:>5} {r.active_windows:>4} {r.y_span_px:>4} {str(r.valid):>4} | {wm_str:>5} | "
            f"{gt_str:>6} {rp_str:>6} {sp_str:>6} {rr_str:>6} {sr_str:>6} {si_str:>6}"
        )

        rows.append({
            "frame": frame_name,
            "left_valid": int(l.valid),
            "left_base_x": l.base_x if l.base_x is not None else "",
            "left_px": int(l.x_coords.size),
            "left_active_win": l.active_windows,
            "left_total_win": len(l.windows),
            "left_y_span": l.y_span_px,
            "right_valid": int(r.valid),
            "right_base_x": r.base_x if r.base_x is not None else "",
            "right_px": int(r.x_coords.size),
            "right_active_win": r.active_windows,
            "right_total_win": len(r.windows),
            "right_y_span": r.y_span_px,
            "width_m": f"{width_m:.4f}" if width_m is not None else "",
            "gt_px": gt_px if raw_m else "",
            "raw_prec": f"{raw_m.precision:.4f}" if raw_m else "",
            "sw_prec": f"{sw_m.precision:.4f}" if sw_m else "",
            "raw_rec": f"{raw_m.recall:.4f}" if raw_m else "",
            "sw_rec": f"{sw_m.recall:.4f}" if sw_m else "",
            "raw_iou": f"{raw_m.iou:.4f}" if raw_m else "",
            "sw_iou": f"{sw_m.iou:.4f}" if sw_m else "",
        })

        if not args.no_frame_images:
            vis = render_sliding_window_diagnostic(
                bev_bgr, raw_mask, result, frame_name, sw_m, sw_config.n_windows
            )
            cv2.imwrite(os.path.join(args.output, frame_name), vis)

    # Clean in-memory latency breakdown (5 rounds across all cached masks)
    rounds = 5
    n_total = rounds * len(raw_masks_cache)

    t0 = time.perf_counter()
    filtered_cache: List[np.ndarray] = []
    for r_idx in range(rounds):
        for m in raw_masks_cache:
            fm = detector.filter_longitudinal_mask(m)
            if r_idx == 0:
                filtered_cache.append(fm)
    t1 = time.perf_counter()

    anchors_cache = []
    for r_idx in range(rounds):
        for fm in filtered_cache:
            anc = detector.find_lane_anchors(fm, already_filtered=True)
            if r_idx == 0:
                anchors_cache.append(anc)
    t2 = time.perf_counter()

    for _ in range(rounds):
        for fm, anc in zip(filtered_cache, anchors_cache):
            detector.trace_windows(fm, anc.left_x, anc.right_x)
    t3 = time.perf_counter()

    for _ in range(rounds):
        for m in raw_masks_cache:
            detector.detect(m)
    t4 = time.perf_counter()

    ms_filter = (t1 - t0) * 1000.0 / n_total
    ms_anchors = (t2 - t1) * 1000.0 / n_total
    ms_trace = (t3 - t2) * 1000.0 / n_total
    ms_detect = (t4 - t3) * 1000.0 / n_total

    # Write CSV summary
    csv_path = os.path.join(args.output, "sliding_window_summary.csv")
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)

    print("-" * 124)
    print(f"Summary ({len(raw_masks_cache)} frames):")
    print(
        f"  Valid clusters : Left={left_valid_count}/{len(raw_masks_cache)}, "
        f"Right={right_valid_count}/{len(raw_masks_cache)}, Both={both_valid_count}/{len(raw_masks_cache)}"
    )
    if valid_widths_m:
        print(
            f"  Base width (m) : mean={np.mean(valid_widths_m):.2f}, median={np.median(valid_widths_m):.2f}, "
            f"p10={np.percentile(valid_widths_m, 10):.2f}, p90={np.percentile(valid_widths_m, 90):.2f}, "
            f"min={np.min(valid_widths_m):.2f}, max={np.max(valid_widths_m):.2f}"
        )

    if raw_metrics_normal and sw_metrics_normal:
        rn = _aggregate_metrics(raw_metrics_normal)
        sn = _aggregate_metrics(sw_metrics_normal)
        print(f"  Normal Lane Frames (1,000 < GT_px <= 45,000, N={len(raw_metrics_normal)}) vs. CARLA RoadLine GT:")
        print(
            f"    Raw Mask    : Macro IoU={rn['macro_iou']:.4f} | Micro IoU={rn['micro_iou']:.4f} | "
            f"Prec={rn['micro_prec']:.4f} | Rec={rn['micro_rec']:.4f} | F1={rn['micro_f1']:.4f} | FP={int(rn['fp']):,}"
        )
        print(
            f"    SW Clustered: Macro IoU={sn['macro_iou']:.4f} | Micro IoU={sn['micro_iou']:.4f} | "
            f"Prec={sn['micro_prec']:.4f} | Rec={sn['micro_rec']:.4f} | F1={sn['micro_f1']:.4f} | FP={int(sn['fp']):,}"
        )

    if raw_metrics_crosswalk and sw_metrics_crosswalk:
        rc = _aggregate_metrics(raw_metrics_crosswalk)
        sc = _aggregate_metrics(sw_metrics_crosswalk)
        print(f"  Crosswalk / Dense Marking Frames (GT_px > 45,000, N={len(raw_metrics_crosswalk)}):")
        print(
            f"    Raw Mask    : Macro IoU={rc['macro_iou']:.4f} | Micro IoU={rc['micro_iou']:.4f} | "
            f"Prec={rc['micro_prec']:.4f} | Rec={rc['micro_rec']:.4f} | F1={rc['micro_f1']:.4f}"
        )
        print(
            f"    SW Clustered: Macro IoU={sc['macro_iou']:.4f} | Micro IoU={sc['micro_iou']:.4f} | "
            f"Prec={sc['micro_prec']:.4f} | Rec={sc['micro_rec']:.4f} | F1={sc['micro_f1']:.4f}"
        )

    if raw_metrics_all and sw_metrics_all:
        ra = _aggregate_metrics(raw_metrics_all)
        sa = _aggregate_metrics(sw_metrics_all)
        print(f"  All {len(raw_metrics_all)} Frames:")
        print(
            f"    Raw Mask    : Macro IoU={ra['macro_iou']:.4f} | Micro IoU={ra['micro_iou']:.4f} | "
            f"Prec={ra['micro_prec']:.4f} | Rec={ra['micro_rec']:.4f} | F1={ra['micro_f1']:.4f} | FP={int(ra['fp']):,}"
        )
        print(
            f"    SW Clustered: Macro IoU={sa['macro_iou']:.4f} | Micro IoU={sa['micro_iou']:.4f} | "
            f"Prec={sa['micro_prec']:.4f} | Rec={sa['micro_rec']:.4f} | F1={sa['micro_f1']:.4f} | FP={int(sa['fp']):,}"
        )

    print("  Clean In-Memory Latency Breakdown:")
    print(f"    1. filter_longitudinal_mask : {ms_filter:.3f} ms")
    print(f"    2. find_lane_anchors        : {ms_anchors:.3f} ms")
    print(f"    3. trace_windows            : {ms_trace:.3f} ms")
    print(f"    Total detect()              : {ms_detect:.3f} ms / frame")
    print(f"Saved diagnostic images & CSV to: {args.output}/")


if __name__ == "__main__":
    main()
