"""
Standalone test script to verify Bird's-Eye View (IPM) and Color/Gradient Thresholding
on a set of CARLA RGB camera frames.

Usage:
    python scripts/test_bev_and_filter.py [--input scripts/rgb] [--output scripts/output_images/output_mask]
"""

import argparse
import glob
import os
import sys

import cv2
import numpy as np

# Ensure package root is importable when running from repo root
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

from lane_detection.color_filter import ColorLaneFilter
from lane_detection.perspective import PerspectiveTransformer


def draw_trapezoid(img_bgr: np.ndarray, src_points: np.ndarray) -> np.ndarray:
    """Draws the 4-point source trapezoid overlay on a copy of the perspective image."""
    vis = img_bgr.copy()
    pts = src_points.astype(np.int32).reshape((-1, 1, 2))
    cv2.polylines(vis, [pts], isClosed=True, color=(0, 255, 0), thickness=2)
    for x, y in src_points.astype(np.int32):
        cv2.circle(vis, (int(x), int(y)), radius=5, color=(0, 0, 255), thickness=-1)
    return vis


def process_frame(
    img_bgr: np.ndarray,
    perspective: PerspectiveTransformer,
    color_filter: ColorLaneFilter,
) -> np.ndarray:
    """
    Runs the first two stages of the pipeline (Perspective -> BEV -> Binary Mask)
    and returns a 2x2 diagnostic composite image:
        [ Top-Left: Original + Trapezoid | Top-Right: Warped BEV RGB ]
        [ Bottom-Left: White/Yellow/Sobel RGB channels | Bottom-Right: Final Binary Mask ]
    """
    # 1. Draw projected road ROI trapezoid on original image
    orig_vis = draw_trapezoid(img_bgr, perspective.src_points)

    # 2. Warp to Bird's-Eye View (BEV)
    bev_bgr = perspective.warp_to_bev(img_bgr)

    # 3. Extract individual and combined masks on BEV image
    white_mask = color_filter.extract_white_mask(bev_bgr) * 255
    yellow_mask = color_filter.extract_yellow_mask(bev_bgr) * 255
    sobel_mask = color_filter.extract_sobel_mask(bev_bgr) * 255
    combined_mask = color_filter.filter(bev_bgr) * 255

    # Stack individual masks into a color diagnostic image (B=Sobel, G=Yellow, R=White)
    multimodal_vis = cv2.merge([sobel_mask, yellow_mask, white_mask])
    combined_bgr = cv2.cvtColor(combined_mask, cv2.COLOR_GRAY2BGR)

    top_row = np.hstack((orig_vis, bev_bgr))
    bottom_row = np.hstack((multimodal_vis, combined_bgr))
    return np.vstack((top_row, bottom_row))


def main() -> None:
    parser = argparse.ArgumentParser(description="Test IPM Bird's-Eye View and ColorLaneFilter on CARLA images.")
    parser.add_argument(
        "--input",
        type=str,
        default="scripts/rgb",
        help="Path to a single image file or a directory of images (.png / .jpg).",
    )
    parser.add_argument(
        "--output",
        type=str,
        default="scripts/output_images/output_mask",
        help="Directory where diagnostic output images will be saved.",
    )
    args = parser.parse_args()

    perspective = PerspectiveTransformer()
    color_filter = ColorLaneFilter()

    if os.path.isdir(args.input):
        image_paths = sorted(
            glob.glob(os.path.join(args.input, "*.png"))
            + glob.glob(os.path.join(args.input, "*.jpg"))
        )
    else:
        image_paths = [args.input]

    if not image_paths:
        print(f"No images found at: {args.input}")
        return

    os.makedirs(args.output, exist_ok=True)
    print(f"Processing {len(image_paths)} image(s) -> saving results to '{args.output}/'...")

    for path in image_paths:
        img_bgr = cv2.imread(path)
        if img_bgr is None:
            print(f"Warning: could not read {path}, skipping.")
            continue

        diagnostic = process_frame(img_bgr, perspective, color_filter)
        out_name = os.path.basename(path)
        out_path = os.path.join(args.output, out_name)
        cv2.imwrite(out_path, diagnostic)

    print("Done!")


if __name__ == "__main__":
    main()
