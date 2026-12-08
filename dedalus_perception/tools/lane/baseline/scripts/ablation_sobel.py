"""
Controlled Ablation Study for Adaptive Sobel-X Variants (S0 -> S5).

Dataset-agnostic: works on any CARLA `--rgb` / `--seg` recording regardless of
frame numbering or weather condition.

Evaluates each Sobel-X variant using:
    1. Standalone Sobel Boundary Metrics (Boundary Precision, Boundary Recall, Boundary F1,
       and Off-Edge FP against vertical ground-truth lane boundaries with +/- 1 px tolerance).
    2. Combined Pipeline Metrics (`white_mask | yellow_mask | sobel_mask` IoU, Precision,
       Recall, F1-Score, and Sobel latency in ms).

Stages tested (2x3 visual comparison panel):
    - S0_Linear_Raw:       v6 linear Sobel-X (3x3 blur, CV_32F, norm floor=180, thresh >= 80, NO NMS)
    - S1_Linear_NMS:       v9 baseline (same as S0 + SIMD 1x3 1D Horizontal NMS)
    - S2_Log_Raw:          Log-domain ln(I+1) Sobel-X (CV_32F, floor=1.44, thresh >= 80, NO NMS)
    - S3_Log_NMS:          Log-domain ln(I+1) Sobel-X + SIMD 1x3 1D Horizontal NMS (apples-to-apples v9 challenger)
    - S4_Log_MAD:          Log-domain Sobel-X + per-frame Median/MAD robust noise-floor threshold
    - S5_Log_MAD_NMS_Hyst: Log-domain Sobel-X + Median/MAD + 1D NMS + Hysteresis edge linking

Usage:
    python scripts/ablation_sobel.py --rgb scripts/rgb --seg scripts/segmentation --output scripts/output_images/ablation_sobel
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

from lane_detection.color_filter import ColorLaneFilter, ThresholdConfig
from lane_detection.evaluation import LaneEvaluator
from lane_detection.perspective import PerspectiveTransformer


_K_ERODE = np.ones((7, 7), dtype=np.uint8)
_K_NMS_H = np.ones((1, 3), dtype=np.uint8)


def _valid_interior_mask(gray: np.ndarray) -> np.ndarray:
    """Eroded valid BEV FOV mask excluding black (0) out-of-bounds warp borders."""
    valid_fov = (gray > 0).astype(np.uint8)
    return cv2.erode(valid_fov, _K_ERODE, iterations=1)


def sobel_s0_linear_raw(bev_bgr: np.ndarray, cf_raw: ColorLaneFilter) -> np.ndarray:
    """S0: Linear Sobel-X without NMS (v6 baseline)."""
    return cf_raw.extract_sobel_mask(bev_bgr)


def sobel_s1_linear_nms(bev_bgr: np.ndarray, cf_nms: ColorLaneFilter) -> np.ndarray:
    """S1: Linear Sobel-X with SIMD 1D Horizontal NMS (current v9 baseline)."""
    return cf_nms.extract_sobel_mask(bev_bgr)


def _compute_log_abs_sobel(bev_bgr: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """Shared fast CV_32F log-domain Sobel-X gradient magnitude inside valid BEV interior."""
    gray = cv2.cvtColor(bev_bgr, cv2.COLOR_BGR2GRAY)
    valid_interior = _valid_interior_mask(gray)
    blurred = cv2.GaussianBlur(gray, (3, 3), 0)
    log_img = np.log(blurred.astype(np.float32) + np.float32(1.0))
    sobelx = cv2.Sobel(log_img, cv2.CV_32F, 1, 0, ksize=3)
    abs_sobelx = np.abs(sobelx)
    abs_sobelx[valid_interior == 0] = 0.0
    return abs_sobelx, valid_interior


def sobel_s2_log_raw(bev_bgr: np.ndarray) -> np.ndarray:
    """S2: Log-domain Sobel-X (shadow/exposure-invariant relative gradient, no NMS)."""
    abs_sobelx, _ = _compute_log_abs_sobel(bev_bgr)
    max_val = float(abs_sobelx.max())
    if max_val <= 0.0:
        return np.zeros(abs_sobelx.shape, dtype=np.uint8)

    norm_denom = max(max_val, 1.44)
    scaled = (abs_sobelx * np.float32(255.0 / norm_denom)).astype(np.uint8)
    return (cv2.inRange(scaled, 80, 255) > 0).astype(np.uint8)


def sobel_s3_log_nms(bev_bgr: np.ndarray) -> np.ndarray:
    """S3: Log-domain Sobel-X + SIMD 1x3 1D Horizontal NMS (fair shadow/sunset challenger to v9)."""
    abs_sobelx, _ = _compute_log_abs_sobel(bev_bgr)
    max_val = float(abs_sobelx.max())
    if max_val <= 0.0:
        return np.zeros(abs_sobelx.shape, dtype=np.uint8)

    norm_denom = max(max_val, 1.44)
    scaled = (abs_sobelx * np.float32(255.0 / norm_denom)).astype(np.uint8)
    mask_255 = cv2.inRange(scaled, 80, 255)

    dilated_h = cv2.dilate(abs_sobelx, _K_NMS_H)
    is_peak = (abs_sobelx == dilated_h) & (abs_sobelx > 0.0)
    return ((mask_255 > 0) & is_peak).astype(np.uint8)


def sobel_s4_log_mad(bev_bgr: np.ndarray, k_sigma: float = 6.0) -> np.ndarray:
    """S4: Log-domain Sobel-X + per-frame Median/MAD robust noise-floor threshold."""
    abs_sobelx, valid_interior = _compute_log_abs_sobel(bev_bgr)
    valid_vals = abs_sobelx[valid_interior > 0]
    if valid_vals.size == 0:
        return np.zeros(abs_sobelx.shape, dtype=np.uint8)

    # Subsample 4x4 for fast, accurate robust statistics
    sub_vals = abs_sobelx[::4, ::4][valid_interior[::4, ::4] > 0]
    if sub_vals.size == 0:
        sub_vals = valid_vals
    med = float(np.median(sub_vals))
    mad = float(np.median(np.abs(sub_vals - med)))
    sigma = 1.4826 * mad
    thresh = max(med + k_sigma * sigma, 0.35)
    return (abs_sobelx >= thresh).astype(np.uint8)


def sobel_s5_log_mad_nms_hysteresis(
    bev_bgr: np.ndarray,
    k_high: float = 7.0,
    k_low: float = 4.0,
) -> np.ndarray:
    """S5: Log-domain Sobel-X + Median/MAD + SIMD 1D NMS + Hysteresis edge linking."""
    abs_sobelx, valid_interior = _compute_log_abs_sobel(bev_bgr)
    sub_vals = abs_sobelx[::4, ::4][valid_interior[::4, ::4] > 0]
    if sub_vals.size == 0:
        return np.zeros(abs_sobelx.shape, dtype=np.uint8)

    med = float(np.median(sub_vals))
    mad = float(np.median(np.abs(sub_vals - med)))
    sigma = 1.4826 * mad
    t_high = max(med + k_high * sigma, 0.45)
    t_low = max(med + k_low * sigma, 0.25)

    dilated_h = cv2.dilate(abs_sobelx, _K_NMS_H)
    is_peak = (abs_sobelx == dilated_h) & (abs_sobelx > 0.0)
    nms_grad = np.where(is_peak, abs_sobelx, np.float32(0.0))

    strong = nms_grad >= t_high
    weak = (nms_grad >= t_low).astype(np.uint8)
    num_labels, labels = cv2.connectedComponents(weak, connectivity=8)
    if num_labels <= 1:
        return np.zeros(abs_sobelx.shape, dtype=np.uint8)

    strong_labels = np.unique(labels[strong])
    strong_labels = strong_labels[strong_labels > 0]
    if strong_labels.size == 0:
        return np.zeros(abs_sobelx.shape, dtype=np.uint8)

    keep_lut = np.zeros(num_labels, dtype=np.uint8)
    keep_lut[strong_labels] = 1
    return keep_lut[labels]


def save_visual_panel(
    out_path: str,
    frame_name: str,
    gt_bev: np.ndarray,
    stage_names: List[str],
    stage_masks: Dict[str, np.ndarray],
    stage_edge_scores: Dict[str, Tuple[float, float, float]],
) -> None:
    """Saves a 2x3 visual comparison of standalone Sobel edges across all 6 stages."""
    gt_edges = LaneEvaluator.extract_vertical_boundaries(gt_bev)
    gt_band = cv2.dilate(gt_edges, np.ones((3, 3), dtype=np.uint8), iterations=1) > 0
    font = cv2.FONT_HERSHEY_SIMPLEX

    panels = []
    for name in stage_names:
        pred = stage_masks[name] > 0
        vis = np.zeros((*gt_bev.shape, 3), dtype=np.uint8)
        vis[gt_bev > 0] = (45, 45, 45)
        vis[pred & gt_band] = (0, 255, 0)
        vis[pred & (~gt_band)] = (0, 0, 255)

        panel = cv2.resize(vis, (640, 360), interpolation=cv2.INTER_NEAREST)
        p, r, f1 = stage_edge_scores[name]
        cv2.rectangle(panel, (0, 0), (640, 58), (0, 0, 0), -1)
        cv2.putText(panel, f"{name} ({frame_name})", (10, 22), font, 0.58, (0, 255, 255), 1, cv2.LINE_AA)
        cv2.putText(
            panel,
            f"Edge P:{p:.3f} R:{r:.3f} F1:{f1:.3f} | Green=True Red=FP",
            (10, 46),
            font,
            0.48,
            (255, 255, 255),
            1,
            cv2.LINE_AA,
        )
        panels.append(panel)

    grid = np.vstack((np.hstack(panels[:3]), np.hstack(panels[3:6])))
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
    parser = argparse.ArgumentParser(description="Run dataset-agnostic Sobel-X S0 -> S5 ablation study.")
    parser.add_argument("--rgb", type=str, default="scripts/rgb", help="Directory containing RGB frames (*.png).")
    parser.add_argument("--seg", type=str, default="scripts/segmentation", help="Directory containing CARLA segmentation masks (*.png).")
    parser.add_argument("--output", type=str, default="scripts/output_images/ablation_sobel", help="Output directory for CSVs and grids.")
    parser.add_argument("--camera-info", type=str, default=None, help="Optional path to session camera_info.json (auto-detected beside --rgb if omitted).")
    parser.add_argument("--num-grids", type=int, default=8, help="Number of evenly spaced 2x3 comparison grids to save.")
    args = parser.parse_args()

    cam_json = args.camera_info or os.path.join(os.path.dirname(os.path.abspath(args.rgb)), "camera_info.json")
    if os.path.exists(cam_json):
        print(f"Loading camera geometry from {cam_json}")
        perspective = PerspectiveTransformer.from_camera_info_json(cam_json)
    else:
        perspective = PerspectiveTransformer()
    cf_nms = ColorLaneFilter(ThresholdConfig(sobel_use_nms=True))
    cf_raw = ColorLaneFilter(ThresholdConfig(sobel_use_nms=False))
    evaluator = LaneEvaluator()

    stages: List[Tuple[str, Callable[[np.ndarray], np.ndarray]]] = [
        ("S0_Linear_Raw", lambda img: sobel_s0_linear_raw(img, cf_raw)),
        ("S1_Linear_NMS", lambda img: sobel_s1_linear_nms(img, cf_nms)),
        ("S2_Log_Raw", sobel_s2_log_raw),
        ("S3_Log_NMS", sobel_s3_log_nms),
        ("S4_Log_MAD", sobel_s4_log_mad),
        ("S5_Log_MAD_Hyst", sobel_s5_log_mad_nms_hysteresis),
    ]
    stage_names = [s[0] for s in stages]

    rgb_paths = sorted(glob.glob(os.path.join(args.rgb, "*.png")))
    if not rgb_paths:
        print(f"[ERROR] No PNG frames found in {args.rgb}")
        sys.exit(1)

    os.makedirs(args.output, exist_ok=True)

    print(f"Loading and pre-warping {len(rgb_paths)} frames from {args.rgb}...")
    stems, bevs, gts, color_masks = [], [], [], []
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
        c_mask = (cf_nms.extract_white_mask(bev_bgr) | cf_nms.extract_yellow_mask(bev_bgr)).astype(np.uint8)
        stems.append(stem)
        bevs.append(bev_bgr)
        gts.append(gt_bev)
        color_masks.append(c_mask)

    if not stems:
        print(f"[ERROR] No matching RGB/segmentation frame pairs found between {args.rgb} and {args.seg}")
        sys.exit(1)

    visual_frames = _select_key_frames(stems, args.num_grids)
    visual_masks: Dict[str, Dict[str, np.ndarray]] = {s: {} for s in visual_frames}
    visual_scores: Dict[str, Dict[str, Tuple[float, float, float]]] = {s: {} for s in visual_frames}

    n_frames = len(stems)
    gt_edges_list = [evaluator.extract_vertical_boundaries(g) for g in gts]

    rows = []
    print("\n" + "=" * 110)
    print(f"  SOBEL-X ABLATION STUDY ({n_frames} FRAMES) - STANDALONE BOUNDARY (+/-1 px) & COMBINED MASK IMPACT")
    print("=" * 110)
    print(
        f"{'Stage':<18} | {'Edge Prec':>9} {'Edge Rec':>9} {'Edge F1':>8} {'Off-Edge FP':>11} | "
        f"{'MacIoU':>7} {'MicIoU':>7} {'Comb P':>7} {'Comb R':>7} | {'Sobel ms':>8}"
    )
    print("-" * 110)

    for name, fn in stages:
        _ = fn(bevs[0])  # Warmup
        t0 = time.perf_counter()
        sobel_masks = [fn(b) for b in bevs]
        lat_ms = (time.perf_counter() - t0) * 1000.0 / n_frames

        edge_f1s: List[float] = []
        edge_tp_p = edge_fp = edge_tp_r = edge_fn = 0
        comb_ious: List[float] = []
        comb_tp = comb_fp = comb_fn = 0

        for stem, gt_bev, gt_edges, color_mask, sobel_mask in zip(
            stems, gts, gt_edges_list, color_masks, sobel_masks
        ):
            b_m = evaluator.compute_boundary_metrics(sobel_mask, gt_bev, tolerance_px=1, latency_ms=lat_ms)
            pred_band = cv2.dilate((sobel_mask > 0).astype(np.uint8), np.ones((3, 3), dtype=np.uint8), iterations=1) > 0
            tp_rec = int(np.sum((gt_edges > 0) & pred_band))

            edge_f1s.append(b_m.f1_score)
            edge_tp_p += b_m.tp
            edge_fp += b_m.fp
            edge_tp_r += tp_rec
            edge_fn += b_m.fn

            combined = (color_mask | sobel_mask).astype(np.uint8)
            c_m = evaluator.compute_metrics(combined, gt_bev)
            comb_ious.append(c_m.iou)
            comb_tp += c_m.tp
            comb_fp += c_m.fp
            comb_fn += c_m.fn

            if stem in visual_frames:
                visual_masks[stem][name] = sobel_mask
                visual_scores[stem][name] = (b_m.precision, b_m.recall, b_m.f1_score)

        e_prec = edge_tp_p / max(edge_tp_p + edge_fp, 1)
        e_rec = edge_tp_r / max(edge_tp_r + edge_fn, 1)
        e_f1 = 2.0 * e_prec * e_rec / max(e_prec + e_rec, 1e-9)

        c_mic_iou = comb_tp / max(comb_tp + comb_fp + comb_fn, 1)
        c_mac_iou = float(np.mean(comb_ious))
        c_prec = comb_tp / max(comb_tp + comb_fp, 1)
        c_rec = comb_tp / max(comb_tp + comb_fn, 1)

        print(
            f"{name:<18} | {e_prec:9.4f} {e_rec:9.4f} {e_f1:8.4f} {edge_fp:11d} | "
            f"{c_mac_iou:7.4f} {c_mic_iou:7.4f} {c_prec:7.4f} {c_rec:7.4f} | {lat_ms:7.2f}ms"
        )
        rows.append({
            "stage": name,
            "n_frames": n_frames,
            "edge_micro_prec": f"{e_prec:.4f}",
            "edge_micro_rec": f"{e_rec:.4f}",
            "edge_micro_f1": f"{e_f1:.4f}",
            "edge_macro_f1": f"{float(np.mean(edge_f1s)):.4f}",
            "edge_total_fp": edge_fp,
            "comb_macro_iou": f"{c_mac_iou:.4f}",
            "comb_micro_iou": f"{c_mic_iou:.4f}",
            "comb_micro_prec": f"{c_prec:.4f}",
            "comb_micro_rec": f"{c_rec:.4f}",
            "sobel_latency_ms": f"{lat_ms:.2f}",
        })

    print("=" * 110)
    for idx, stem in enumerate(stems):
        if stem in visual_frames:
            save_visual_panel(
                os.path.join(args.output, f"sobel_ablation_{stem}.png"),
                stem,
                gts[idx],
                stage_names,
                visual_masks[stem],
                visual_scores[stem],
            )

    csv_path = os.path.join(args.output, "sobel_ablation_summary.csv")
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)
    print(f"Saved CSV summary  -> {csv_path}")
    print(f"Saved visual grids -> {args.output}/")


if __name__ == "__main__":
    main()
