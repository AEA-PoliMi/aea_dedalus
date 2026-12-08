"""
Standalone diagnostic script to test `SlidingWindowDetector.find_lane_anchors()`
across CARLA RGB frames.

Generates per-frame diagnostic images combining:
    - Top (960x540): Dimmed BEV RGB + binary mask overlay, search bounds, y_start line,
      and detected left/right base anchors.
    - Bottom (960x180): Pixel-aligned column histograms (full-height vs. primary bottom slice),
      acceptance threshold line, and anchor peaks.

Usage:
    python scripts/test_lane_anchors.py [--input scripts/rgb] [--output scripts/output_images/output_anchors]
"""

import argparse
import csv
import glob
import os
import sys
import time
from typing import List, Optional

import cv2
import numpy as np

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

from lane_detection.color_filter import ColorLaneFilter
from lane_detection.perspective import PerspectiveTransformer
from lane_detection.sliding_window import LaneAnchors, SlidingWindowConfig, SlidingWindowDetector


def _draw_dashed_hline(img: np.ndarray, y: int, color: tuple, dash: int = 12, gap: int = 8) -> None:
    w = img.shape[1]
    for x in range(0, w, dash + gap):
        cv2.line(img, (x, y), (min(x + dash, w - 1), y), color, 1)


def _draw_dashed_vline(img: np.ndarray, x: int, y0: int, y1: int, color: tuple, thickness: int = 2) -> None:
    for y in range(y0, y1, 18):
        cv2.line(img, (x, y), (x, min(y + 10, y1)), color, thickness)


def render_anchor_diagnostic(
    bev_bgr: np.ndarray,
    raw_mask: np.ndarray,
    longitudinal_mask: np.ndarray,
    anchors: LaneAnchors,
    config: SlidingWindowConfig,
    xm_per_pix: float,
    frame_name: str,
) -> np.ndarray:
    """Renders a 960x720 diagnostic image (BEV + mask + anchors on top, histograms on bottom)."""
    h, w = raw_mask.shape

    # Top panel: 35% BEV context + crimson for rejected wide blobs + crisp white for kept longitudinal pixels
    top = (bev_bgr.astype(np.float32) * 0.35).astype(np.uint8)
    rejected = (raw_mask > 0) & (longitudinal_mask == 0)
    top[rejected] = (70, 70, 220)
    top[longitudinal_mask > 0] = (240, 240, 240)

    # Shade excluded outer/center regions subtly in dark red
    overlay = top.copy()
    l_start, l_end = anchors.left_bounds
    r_start, r_end = anchors.right_bounds
    if l_start > 0:
        overlay[:, :l_start] = (20, 20, 90)
    if r_end < w:
        overlay[:, r_end:] = (20, 20, 90)
    if l_end < r_start:
        overlay[:, l_end:r_start] = (20, 20, 90)
    top = cv2.addWeighted(top, 0.72, overlay, 0.28, 0.0)

    # Draw search band boundaries, midpoint, and bottom-slice line
    mid = w // 2
    cv2.line(top, (mid, 0), (mid, h - 1), (120, 120, 120), 1)
    cv2.line(top, (l_start, 0), (l_start, h - 1), (90, 90, 170), 1)
    cv2.line(top, (r_end, 0), (r_end, h - 1), (90, 90, 170), 1)
    if l_end < r_start:
        cv2.line(top, (l_end, 0), (l_end, h - 1), (90, 90, 170), 1)
        cv2.line(top, (r_start, 0), (r_start, h - 1), (90, 90, 170), 1)
    _draw_dashed_hline(top, anchors.y_start, (160, 160, 160))
    cv2.putText(
        top,
        f"y_start={anchors.y_start}",
        (8, max(16, anchors.y_start - 6)),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.45,
        (190, 190, 190),
        1,
        cv2.LINE_AA,
    )

    # Draw detected anchors on BEV panel
    left_color = (255, 220, 0) if not anchors.left_used_fallback else (255, 100, 255)   # Cyan vs Magenta (FB)
    right_color = (0, 180, 255) if not anchors.right_used_fallback else (255, 100, 255) # Orange vs Magenta (FB)

    if anchors.left_x is not None:
        if anchors.left_used_fallback:
            _draw_dashed_vline(top, anchors.left_x, 0, h - 1, left_color, 2)
        else:
            cv2.line(top, (anchors.left_x, anchors.y_start), (anchors.left_x, h - 1), left_color, 2)
            _draw_dashed_vline(top, anchors.left_x, 0, anchors.y_start, left_color, 1)
        cv2.circle(top, (anchors.left_x, h - 10), 6, left_color, -1)

    if anchors.right_x is not None:
        if anchors.right_used_fallback:
            _draw_dashed_vline(top, anchors.right_x, 0, h - 1, right_color, 2)
        else:
            cv2.line(top, (anchors.right_x, anchors.y_start), (anchors.right_x, h - 1), right_color, 2)
            _draw_dashed_vline(top, anchors.right_x, 0, anchors.y_start, right_color, 1)
        cv2.circle(top, (anchors.right_x, h - 10), 6, right_color, -1)

    # Status header bar
    l_tag = (
        f"L={anchors.left_x}px ({'FB, ' if anchors.left_used_fallback else ''}sup={anchors.left_support})"
        if anchors.left_x is not None
        else f"L=NONE (sup={anchors.left_support})"
    )
    r_tag = (
        f"R={anchors.right_x}px ({'FB, ' if anchors.right_used_fallback else ''}sup={anchors.right_support})"
        if anchors.right_x is not None
        else f"R=NONE (sup={anchors.right_support})"
    )
    if anchors.left_x is not None and anchors.right_x is not None:
        width_px = anchors.right_x - anchors.left_x
        w_tag = f"W={width_px}px ({width_px * xm_per_pix:.2f}m)"
    else:
        w_tag = "W=N/A"

    cv2.rectangle(top, (0, 0), (w, 30), (20, 20, 20), -1)
    cv2.putText(top, frame_name, (10, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (230, 230, 230), 1, cv2.LINE_AA)
    cv2.putText(top, l_tag, (165, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.55, left_color, 1, cv2.LINE_AA)
    cv2.putText(top, r_tag, (475, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.55, right_color, 1, cv2.LINE_AA)
    cv2.putText(top, w_tag, (780, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (140, 255, 140), 1, cv2.LINE_AA)

    # Bottom panel: Pixel-aligned column histograms
    plot_h = 180
    bottom = np.full((plot_h, w, 3), 24, dtype=np.uint8)

    # Shade excluded bands in histogram panel
    if l_start > 0:
        bottom[:, :l_start] = (24, 24, 52)
    if r_end < w:
        bottom[:, r_end:] = (24, 24, 52)
    if l_end < r_start:
        bottom[:, l_end:r_start] = (24, 24, 52)
    cv2.line(bottom, (mid, 0), (mid, plot_h - 1), (90, 90, 90), 1)

    # Normalize histogram curves to [0, plot_h - 28] using a consistent scale
    thresh_height = config.min_anchor_pixels / float(config.hist_smooth_kernel)
    max_val = max(
        float(anchors.histogram_full.max()),
        float(anchors.histogram_primary.max()),
        thresh_height * 2.0,
        1.0,
    )
    usable_h = plot_h - 26

    xs = np.arange(w, dtype=np.int32)
    ys_full = (plot_h - 1 - np.clip(anchors.histogram_full / max_val * usable_h, 0, usable_h)).astype(np.int32)
    ys_prim = (plot_h - 1 - np.clip(anchors.histogram_primary / max_val * usable_h, 0, usable_h)).astype(np.int32)

    # Fill full-height histogram in muted gray-blue
    poly_full = np.vstack((
        np.column_stack((xs, ys_full)),
        np.array([[w - 1, plot_h - 1], [0, plot_h - 1]], dtype=np.int32),
    ))
    cv2.fillPoly(bottom, [poly_full], (70, 75, 90))
    pts_full = np.column_stack((xs, ys_full)).reshape((-1, 1, 2))
    cv2.polylines(bottom, [pts_full], False, (150, 160, 185), 1)

    # Plot primary (bottom-half) histogram in bright green
    pts_prim = np.column_stack((xs, ys_prim)).reshape((-1, 1, 2))
    cv2.polylines(bottom, [pts_prim], False, (80, 240, 120), 2)

    # Draw minimum acceptance threshold line
    y_thresh = int(round(plot_h - 1 - min(thresh_height / max_val * usable_h, usable_h)))
    _draw_dashed_hline(bottom, y_thresh, (80, 80, 230), dash=8, gap=6)

    # Anchor lines in histogram panel
    if anchors.left_x is not None:
        cv2.line(bottom, (anchors.left_x, 0), (anchors.left_x, plot_h - 1), left_color, 2)
    if anchors.right_x is not None:
        cv2.line(bottom, (anchors.right_x, 0), (anchors.right_x, plot_h - 1), right_color, 2)

    legend = (
        f"Green=Primary[y>={anchors.y_start}]  Gray=Full[0:H]  "
        f"RedLine=MinThresh({config.min_anchor_pixels}px)  "
        f"RedPixels=Filtered(W>={config.max_stripe_width_px} or H<{config.min_stripe_height_px})"
    )
    cv2.putText(bottom, legend, (10, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (200, 200, 200), 1, cv2.LINE_AA)

    return np.vstack((top, bottom))


def main() -> None:
    parser = argparse.ArgumentParser(description="Test histogram lane anchor detection across CARLA RGB frames.")
    parser.add_argument("--input", type=str, default="scripts/rgb", help="Directory of RGB frames.")
    parser.add_argument(
        "--output",
        type=str,
        default="scripts/output_images/output_anchors",
        help="Output directory for diagnostic images and CSV summary.",
    )
    parser.add_argument("--max-stripe-width", type=int, default=45, help="Max horizontal stripe width (px); 0 disables.")
    parser.add_argument("--min-stripe-height", type=int, default=13, help="Min vertical stripe height (px); 0 disables.")
    parser.add_argument("--y-start-ratio", type=float, default=0.5, help="Primary histogram start row ratio.")
    parser.add_argument("--smooth-kernel", type=int, default=15, help="1D histogram smoothing width (px).")
    parser.add_argument("--outer-margin", type=float, default=0.15, help="Outer excluded horizontal margin ratio.")
    parser.add_argument("--center-margin", type=float, default=0.0, help="Center excluded half-width ratio.")
    parser.add_argument("--min-pixels", type=int, default=150, help="Minimum active pixels in strip to accept anchor.")
    parser.add_argument("--no-fallback", action="store_true", help="Disable full-height fallback on empty bottom slice.")
    args = parser.parse_args()

    image_paths = sorted(
        glob.glob(os.path.join(args.input, "*.png"))
        + glob.glob(os.path.join(args.input, "*.jpg"))
    )
    if not image_paths:
        print(f"No images found in: {args.input}")
        return

    os.makedirs(args.output, exist_ok=True)

    perspective = PerspectiveTransformer()
    color_filter = ColorLaneFilter()
    sw_config = SlidingWindowConfig(
        max_stripe_width_px=args.max_stripe_width,
        min_stripe_height_px=args.min_stripe_height,
        hist_y_start_ratio=args.y_start_ratio,
        hist_smooth_kernel=args.smooth_kernel,
        hist_outer_margin_ratio=args.outer_margin,
        hist_center_margin_ratio=args.center_margin,
        min_anchor_pixels=args.min_pixels,
        enable_full_height_fallback=not args.no_fallback,
    )
    detector = SlidingWindowDetector(sw_config)

    rows = []
    masks_cache: List[np.ndarray] = []

    print(
        f"Testing find_lane_anchors on {len(image_paths)} frames "
        f"(max_w={sw_config.max_stripe_width_px}, min_h={sw_config.min_stripe_height_px}, "
        f"y_start={sw_config.hist_y_start_ratio}, k={sw_config.hist_smooth_kernel}, "
        f"outer={sw_config.hist_outer_margin_ratio}, center={sw_config.hist_center_margin_ratio}, "
        f"min_px={sw_config.min_anchor_pixels}, fallback={sw_config.enable_full_height_fallback})"
    )
    print("-" * 102)
    print(
        f"{'Frame':<12} {'Left_X':>7} {'L_Sup':>6} {'L_FB':>5} | "
        f"{'Right_X':>7} {'R_Sup':>6} {'R_FB':>5} | {'Width_px':>8} {'Width_m':>8}"
    )
    print("-" * 102)

    both_found = 0
    left_found = 0
    right_found = 0
    left_fb_count = 0
    right_fb_count = 0
    widths_m: List[float] = []

    for path in image_paths:
        frame_name = os.path.basename(path)
        img_bgr = cv2.imread(path)
        if img_bgr is None:
            continue

        bev_bgr = perspective.warp_to_bev(img_bgr)
        binary_mask = color_filter.filter(bev_bgr)
        masks_cache.append(binary_mask)

        longitudinal_mask = detector.filter_longitudinal_mask(binary_mask)
        anchors = detector.find_lane_anchors(binary_mask)

        if anchors.left_x is not None:
            left_found += 1
        if anchors.right_x is not None:
            right_found += 1
        if anchors.left_used_fallback:
            left_fb_count += 1
        if anchors.right_used_fallback:
            right_fb_count += 1

        width_px: Optional[int] = None
        width_m: Optional[float] = None
        if anchors.left_x is not None and anchors.right_x is not None:
            both_found += 1
            width_px = anchors.right_x - anchors.left_x
            width_m = width_px * perspective.xm_per_pix
            widths_m.append(width_m)

        l_str = f"{anchors.left_x}" if anchors.left_x is not None else "NONE"
        r_str = f"{anchors.right_x}" if anchors.right_x is not None else "NONE"
        wpx_str = f"{width_px}" if width_px is not None else "-"
        wm_str = f"{width_m:.2f}" if width_m is not None else "-"

        print(
            f"{frame_name:<12} {l_str:>7} {anchors.left_support:>6} {str(anchors.left_used_fallback):>5} | "
            f"{r_str:>7} {anchors.right_support:>6} {str(anchors.right_used_fallback):>5} | "
            f"{wpx_str:>8} {wm_str:>8}"
        )

        rows.append({
            "frame": frame_name,
            "left_x": anchors.left_x if anchors.left_x is not None else "",
            "left_support": anchors.left_support,
            "left_fallback": int(anchors.left_used_fallback),
            "right_x": anchors.right_x if anchors.right_x is not None else "",
            "right_support": anchors.right_support,
            "right_fallback": int(anchors.right_used_fallback),
            "width_px": width_px if width_px is not None else "",
            "width_m": f"{width_m:.4f}" if width_m is not None else "",
        })

        vis = render_anchor_diagnostic(
            bev_bgr, binary_mask, longitudinal_mask, anchors, sw_config, perspective.xm_per_pix, frame_name
        )
        cv2.imwrite(os.path.join(args.output, frame_name), vis)

    # Clean in-memory latency benchmark (5 rounds over cached masks)
    rounds = 5
    t0 = time.perf_counter()
    for _ in range(rounds):
        for m in masks_cache:
            detector.find_lane_anchors(m)
    t1 = time.perf_counter()
    mean_ms = (t1 - t0) * 1000.0 / (rounds * len(masks_cache))

    # Write CSV summary
    csv_path = os.path.join(args.output, "anchors_summary.csv")
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)

    print("-" * 102)
    print(f"Summary ({len(masks_cache)} frames):")
    print(f"  Left detected : {left_found}/{len(masks_cache)} (fallback used: {left_fb_count})")
    print(f"  Right detected: {right_found}/{len(masks_cache)} (fallback used: {right_fb_count})")
    print(f"  Both detected : {both_found}/{len(masks_cache)}")
    if widths_m:
        print(
            f"  Lane width (m): mean={np.mean(widths_m):.2f}, median={np.median(widths_m):.2f}, "
            f"min={np.min(widths_m):.2f}, max={np.max(widths_m):.2f}"
        )
    print(f"  Clean latency : {mean_ms:.3f} ms / frame")
    print(f"Saved diagnostic images & CSV to: {args.output}/")


if __name__ == "__main__":
    main()
