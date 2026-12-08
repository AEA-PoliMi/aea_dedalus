"""
Spatial Clustering & Lane Instance Separation Module (Histogram + Sliding Windows).

Part of the DEDALUS Perception Stack (CARLA Town10HD -> Yahboom ROSMASTER R2).
Converts the unlabeled binary Bird's-Eye View (BEV) road-marking mask produced by
`ColorLaneFilter` (or a future road-marking neural network) into separated longitudinal
left and right lane pixel instances ready for RANSAC polynomial fitting.

Pipeline inside `SlidingWindowDetector.detect(binary_mask)`:
    1. `filter_longitudinal_mask`: Removes wide horizontal blobs (road spots, stop lines,
       crossbars) and flat residual slivers via separable 1D morphology.
    2. `find_lane_anchors`: Column histogram projection + left/right base x-anchor detection
       (with per-side full-height fallback for upper-half dashed lanes).
    3. `trace_windows`: Bottom-to-top sliding window pixel extraction with recentering,
       damped slope prediction on curves, border-exit termination, and span validation.
"""

from dataclasses import dataclass
from typing import List, Optional, Tuple
import cv2
import numpy as np


@dataclass
class SlidingWindowConfig:
    """Configuration for longitudinal mask filtering, anchor detection, and sliding windows."""
    # Step 1: Pre-histogram longitudinal filtering (removes wide horizontal blobs & flat slivers)
    max_stripe_width_px: int = 45            # Horizontal runs >= this width (px) are removed (0 disables)
    min_stripe_height_px: int = 13           # Vertical opening height (px, ~0.25 m) for flat rims/speckles (0 disables)

    # Step 2: Column histogram anchor detection
    hist_y_start_ratio: float = 0.5          # Start row fraction for primary bottom slice [H*ratio : H]
    hist_smooth_kernel: int = 15             # 1D box smoothing width in px (~1 painted stripe width at 120 px/m)
    hist_outer_margin_ratio: float = 0.15    # Exclude far off-road columns (<15% and >85% of BEV width)
    hist_center_margin_ratio: float = 0.0    # Optional exclusion half-width around W/2 (0.0 = standard L/R split)
    min_anchor_pixels: int = 150             # Min active pixels in the kernel-wide vertical strip to accept an anchor
    enable_full_height_fallback: bool = True # Fallback to full BEV height [0:H] if bottom slice is empty on one side

    # Step 3: Bottom-to-top sliding window traversal
    n_windows: int = 9                       # Number of vertical windows stacked from bottom to top (60 px each at H=540)
    window_margin: int = 75                  # Window half-width in px (+/-75 px = +/-0.625 m at 120 px/m)
    minpix: int = 50                         # Minimum active pixels inside a window to recenter the next box
    slope_prediction_gain: float = 0.5       # Damped lookahead factor for lateral step on curves (0.0 disables)
    min_lane_pixels: int = 200               # Minimum total clustered pixels to accept a lane instance
    min_lane_y_span_px: int = 35             # Minimum vertical span max(y)-min(y) (~0.67 m) to accept a lane


@dataclass
class LaneAnchors:
    """Output of column-histogram lane anchor detection on a binary BEV mask."""
    left_x: Optional[int]
    right_x: Optional[int]
    left_support: int               # Active pixel count in the kernel-wide strip around left_x
    right_support: int              # Active pixel count in the kernel-wide strip around right_x
    left_used_fallback: bool        # True if left_x was recovered using the full-height histogram
    right_used_fallback: bool       # True if right_x was recovered using the full-height histogram
    y_start: int                    # Top row index of the primary bottom histogram slice
    histogram_primary: np.ndarray   # 1D float32 smoothed column height over [y_start : H]
    histogram_full: np.ndarray      # 1D float32 smoothed column height over [0 : H]
    left_bounds: Tuple[int, int]    # [x_min, x_max) column interval searched for left anchor
    right_bounds: Tuple[int, int]   # [x_min, x_max) column interval searched for right anchor


@dataclass
class WindowBox:
    """Geometry and pixel statistics for one sliding window box."""
    x_low: int
    y_low: int
    x_high: int
    y_high: int
    center_x: int
    pixel_count: int
    recentered: bool


@dataclass
class LaneCluster:
    """Separated pixel instance and window trace for a single lane boundary."""
    x_coords: np.ndarray            # 1D int32 BEV column coordinates (u')
    y_coords: np.ndarray            # 1D int32 BEV row coordinates (v')
    windows: List[WindowBox]        # Traversed window boxes (bottom to top)
    base_x: Optional[int]           # Initial anchor x from histogram
    active_windows: int             # Windows with pixel_count >= minpix
    y_span_px: int                  # max(y) - min(y) vertical coverage (0 if empty)
    valid: bool                     # True if cluster passes min_lane_pixels and min_lane_y_span_px


@dataclass
class SlidingWindowResult:
    """Complete lane-instance clustering result ready for RANSAC polynomial fitting."""
    left: LaneCluster
    right: LaneCluster
    anchors: LaneAnchors
    longitudinal_mask: np.ndarray   # 2D uint8 {0, 1} filtered longitudinal mask


class SlidingWindowDetector:
    """
    Classical Histogram + Sliding Window detector that separates an unlabeled
    binary BEV road-marking mask into distinct longitudinal left and right lane instances.
    """

    def __init__(self, config: Optional[SlidingWindowConfig] = None):
        self.config = config if config is not None else SlidingWindowConfig()
        self._validate_config()
        k = max(1, int(self.config.hist_smooth_kernel))
        self._smooth_kernel = np.ones(k, dtype=np.float32)
        if self.config.max_stripe_width_px > 0:
            self._wide_open_kernel: Optional[np.ndarray] = np.ones(
                (1, int(self.config.max_stripe_width_px)), dtype=np.uint8
            )
        else:
            self._wide_open_kernel = None
        if self.config.min_stripe_height_px > 1:
            self._tall_open_kernel: Optional[np.ndarray] = np.ones(
                (int(self.config.min_stripe_height_px), 1), dtype=np.uint8
            )
        else:
            self._tall_open_kernel = None

    def _validate_config(self) -> None:
        """Validates configuration bounds."""
        cfg = self.config
        if cfg.max_stripe_width_px < 0:
            raise ValueError(f"max_stripe_width_px must be >= 0, got {cfg.max_stripe_width_px}.")
        if cfg.min_stripe_height_px < 0:
            raise ValueError(f"min_stripe_height_px must be >= 0, got {cfg.min_stripe_height_px}.")
        if not (0.0 <= cfg.hist_y_start_ratio < 1.0):
            raise ValueError(f"hist_y_start_ratio must be in [0.0, 1.0), got {cfg.hist_y_start_ratio}.")
        if cfg.hist_smooth_kernel < 1:
            raise ValueError(f"hist_smooth_kernel must be >= 1, got {cfg.hist_smooth_kernel}.")
        if not (0.0 <= cfg.hist_outer_margin_ratio < 0.5):
            raise ValueError(f"hist_outer_margin_ratio must be in [0.0, 0.5), got {cfg.hist_outer_margin_ratio}.")
        if not (0.0 <= cfg.hist_center_margin_ratio < 0.5):
            raise ValueError(f"hist_center_margin_ratio must be in [0.0, 0.5), got {cfg.hist_center_margin_ratio}.")
        if cfg.hist_outer_margin_ratio + cfg.hist_center_margin_ratio >= 0.5:
            raise ValueError(
                "hist_outer_margin_ratio + hist_center_margin_ratio must be < 0.5 "
                f"(got {cfg.hist_outer_margin_ratio} + {cfg.hist_center_margin_ratio})."
            )
        if cfg.min_anchor_pixels < 1:
            raise ValueError(f"min_anchor_pixels must be >= 1, got {cfg.min_anchor_pixels}.")
        if cfg.n_windows < 1:
            raise ValueError(f"n_windows must be >= 1, got {cfg.n_windows}.")
        if cfg.window_margin < 1:
            raise ValueError(f"window_margin must be >= 1, got {cfg.window_margin}.")
        if cfg.minpix < 1:
            raise ValueError(f"minpix must be >= 1, got {cfg.minpix}.")
        if not (0.0 <= cfg.slope_prediction_gain <= 1.0):
            raise ValueError(f"slope_prediction_gain must be in [0.0, 1.0], got {cfg.slope_prediction_gain}.")
        if cfg.min_lane_pixels < 1:
            raise ValueError(f"min_lane_pixels must be >= 1, got {cfg.min_lane_pixels}.")
        if cfg.min_lane_y_span_px < 0:
            raise ValueError(f"min_lane_y_span_px must be >= 0, got {cfg.min_lane_y_span_px}.")

    def _validate_mask(self, binary_mask: np.ndarray) -> np.ndarray:
        """Validates a 2D binary mask and returns a uint8 {0, 1} array without copying if already {0, 1}."""
        if binary_mask is None or binary_mask.size == 0:
            raise ValueError("Input binary mask is None or empty.")
        if binary_mask.ndim != 2:
            raise ValueError(f"Expected a 2D binary mask (HxW), got shape {binary_mask.shape}.")
        if binary_mask.dtype == np.uint8 and int(binary_mask.max()) <= 1:
            return binary_mask
        return (binary_mask > 0).astype(np.uint8)

    def filter_longitudinal_mask(self, binary_mask: np.ndarray) -> np.ndarray:
        """
        Isolates longitudinal lane candidates from a general road-marking binary mask
        using two fast 1D separable morphological filters:
            1. Binary 1D horizontal top-hat (`1 x max_stripe_width_px`): deletes wide horizontal
               structures (road debris spots, stop lines, manhole covers, horizontal crossbars).
            2. 1D vertical opening (`min_stripe_height_px x 1`): removes flat top/bottom oval rims
               left by step 1 and isolated asphalt speckles without eroding thin 1-px vertical
               Sobel edges or steep curves.

        Args:
            binary_mask: 2D binary BEV road-marking mask (HxW, values {0, 1} or {0, 255}).

        Returns:
            Filtered 2D binary mask (uint8, HxW, values {0, 1}) containing longitudinal candidates.
        """
        filtered = self._validate_mask(binary_mask)

        if self._wide_open_kernel is not None:
            wide_blobs = cv2.morphologyEx(filtered, cv2.MORPH_OPEN, self._wide_open_kernel)
            filtered = cv2.subtract(filtered, wide_blobs)

        if self._tall_open_kernel is not None:
            filtered = cv2.morphologyEx(filtered, cv2.MORPH_OPEN, self._tall_open_kernel)

        return filtered

    def _compute_strip_sum(self, raw_hist: np.ndarray) -> np.ndarray:
        """
        Convolves a 1D column histogram with a flat box kernel of width `hist_smooth_kernel`.
        Each entry `strip_sum[x]` equals the total number of active pixels inside the
        vertical strip of width `k` centered at column `x`.
        """
        hist_f32 = raw_hist.astype(np.float32)
        if self._smooth_kernel.size == 1:
            return hist_f32
        return np.convolve(hist_f32, self._smooth_kernel, mode='same')

    def _select_side_anchor(
        self,
        strip_primary: np.ndarray,
        strip_full: np.ndarray,
        bounds: Tuple[int, int],
        allow_fallback: bool,
    ) -> Tuple[Optional[int], int, bool]:
        """
        Finds the strongest column peak within `[x_start, x_end)` on the primary bottom slice.
        If support is below `min_anchor_pixels` and `allow_fallback` is True, retries on the
        full-height histogram (useful when a dashed lane has an empty gap in the bottom half).
        """
        x_start, x_end = bounds
        primary_slice = strip_primary[x_start:x_end]
        best_rel = int(np.argmax(primary_slice))
        best_support = int(round(float(primary_slice[best_rel])))

        if best_support >= self.config.min_anchor_pixels:
            return x_start + best_rel, best_support, False

        if allow_fallback:
            full_slice = strip_full[x_start:x_end]
            full_rel = int(np.argmax(full_slice))
            full_support = int(round(float(full_slice[full_rel])))
            if full_support >= self.config.min_anchor_pixels:
                return x_start + full_rel, full_support, True
            return None, full_support, False

        return None, best_support, False

    def find_lane_anchors(
        self,
        binary_mask: np.ndarray,
        already_filtered: bool = False,
    ) -> LaneAnchors:
        """
        Detects left and right base x-coordinates for sliding windows using a 1D column
        histogram projection on the longitudinal-filtered Bird's-Eye View binary mask.

        Args:
            binary_mask: 2D binary BEV road-marking mask (HxW, values {0, 1} or {0, 255}).
            already_filtered: If True, skips `filter_longitudinal_mask()` (used by `detect()`
                to avoid filtering the mask twice).

        Returns:
            LaneAnchors containing detected `left_x` / `right_x` (or None if undetected),
            pixel support counts, fallback flags, smoothed histograms, and search bounds.
        """
        mask_01 = self._validate_mask(binary_mask) if already_filtered else self.filter_longitudinal_mask(binary_mask)
        h, w = mask_01.shape

        y_start = int(round(h * self.config.hist_y_start_ratio))
        y_start = min(max(0, y_start), h - 1)

        # Fast SIMD vertical column projections via OpenCV cv2.reduce
        raw_primary = cv2.reduce(mask_01[y_start:, :], 0, cv2.REDUCE_SUM, dtype=cv2.CV_32S)[0]
        if y_start == 0:
            raw_full = raw_primary
        else:
            raw_top = cv2.reduce(mask_01[:y_start, :], 0, cv2.REDUCE_SUM, dtype=cv2.CV_32S)[0]
            raw_full = raw_primary + raw_top

        # 1D box convolution -> exact active pixel count in a k-px vertical strip
        strip_primary = self._compute_strip_sum(raw_primary)
        strip_full = strip_primary if y_start == 0 else self._compute_strip_sum(raw_full)

        k_float = float(self._smooth_kernel.size)
        hist_primary = strip_primary / k_float
        hist_full = strip_full / k_float

        # Left and right horizontal search corridors
        mid = w // 2
        outer_margin = int(round(w * self.config.hist_outer_margin_ratio))
        center_margin = int(round(w * self.config.hist_center_margin_ratio))

        left_bounds = (outer_margin, mid - center_margin)
        right_bounds = (mid + center_margin, w - outer_margin)

        # Peak detection per side (with optional full-height fallback for upper dashes)
        allow_fallback = self.config.enable_full_height_fallback and (y_start > 0)
        left_x, left_support, left_fb = self._select_side_anchor(
            strip_primary, strip_full, left_bounds, allow_fallback
        )
        right_x, right_support, right_fb = self._select_side_anchor(
            strip_primary, strip_full, right_bounds, allow_fallback
        )

        return LaneAnchors(
            left_x=left_x,
            right_x=right_x,
            left_support=left_support,
            right_support=right_support,
            left_used_fallback=left_fb,
            right_used_fallback=right_fb,
            y_start=y_start,
            histogram_primary=hist_primary,
            histogram_full=hist_full,
            left_bounds=left_bounds,
            right_bounds=right_bounds,
        )

    def _trace_single_lane(
        self,
        mask_01: np.ndarray,
        base_x: Optional[int],
    ) -> LaneCluster:
        """
        Traces one lane boundary from bottom to top using stacked rectangular windows.

        For each window:
            - Slices only the local `[y_low:y_high, x_low:x_high]` patch (fast L1-cache access).
            - Collects all active pixel coordinates inside the box.
            - If pixel_count >= `minpix`: recenters on mean x, updates lateral velocity `dx`,
              and shifts the next window center by `mean_x + slope_prediction_gain * velocity_x`.
            - If pixel_count < `minpix` (dashed gap): coasts smoothly while damping `velocity_x`.
            - Stops early if the predicted center exits `[0, W)` (sharp curves leaving the FOV).
        """
        empty_arr = np.empty(0, dtype=np.int32)
        if base_x is None:
            return LaneCluster(
                x_coords=empty_arr,
                y_coords=empty_arr,
                windows=[],
                base_x=None,
                active_windows=0,
                y_span_px=0,
                valid=False,
            )

        h, w = mask_01.shape
        n_win = self.config.n_windows
        margin = self.config.window_margin
        minpix = self.config.minpix
        gain = self.config.slope_prediction_gain

        current_x = float(base_x)
        prev_valid_center: Optional[float] = None
        prev_valid_win_idx: int = 0
        velocity_x = 0.0

        x_chunks: List[np.ndarray] = []
        y_chunks: List[np.ndarray] = []
        windows: List[WindowBox] = []
        active_windows = 0

        for win_idx in range(n_win):
            # Stop climbing if a sharp curve has exited the left or right BEV border
            if current_x < 0.0 or current_x >= float(w):
                break

            # Exact integer partition of [0, h] from bottom (win_idx=0) to top (win_idx=n_win-1)
            y_high = h - (win_idx * h) // n_win
            y_low = h - ((win_idx + 1) * h) // n_win

            center_int = int(round(current_x))
            x_low = max(0, center_int - margin)
            x_high = min(w, center_int + margin)
            if x_low >= x_high or y_low >= y_high:
                break

            patch = mask_01[y_low:y_high, x_low:x_high]
            rel_y, rel_x = np.nonzero(patch)
            count = int(rel_x.size)
            recentered = count >= minpix

            windows.append(WindowBox(
                x_low=x_low,
                y_low=y_low,
                x_high=x_high,
                y_high=y_high,
                center_x=center_int,
                pixel_count=count,
                recentered=recentered,
            ))

            if count > 0:
                abs_x = rel_x.astype(np.int32) + x_low
                abs_y = rel_y.astype(np.int32) + y_low
                x_chunks.append(abs_x)
                y_chunks.append(abs_y)

            if recentered:
                active_windows += 1
                mean_x = float(np.mean(abs_x))
                if prev_valid_center is not None:
                    win_gap = max(1, win_idx - prev_valid_win_idx)
                    step_dx = float(np.clip((mean_x - prev_valid_center) / win_gap, -margin, margin))
                    velocity_x = 0.5 * velocity_x + 0.5 * step_dx
                prev_valid_center = mean_x
                prev_valid_win_idx = win_idx
                current_x = mean_x + gain * velocity_x
            else:
                # Coast across dashed gaps while damping lateral velocity so boxes don't drift away
                velocity_x *= 0.5
                current_x += gain * velocity_x

        if x_chunks:
            x_coords = np.concatenate(x_chunks)
            y_coords = np.concatenate(y_chunks)
            y_span_px = int(y_coords.max() - y_coords.min())
        else:
            x_coords = empty_arr
            y_coords = empty_arr
            y_span_px = 0

        valid = (
            x_coords.size >= self.config.min_lane_pixels
            and y_span_px >= self.config.min_lane_y_span_px
        )

        return LaneCluster(
            x_coords=x_coords,
            y_coords=y_coords,
            windows=windows,
            base_x=base_x,
            active_windows=active_windows,
            y_span_px=y_span_px,
            valid=valid,
        )

    def trace_windows(
        self,
        binary_mask: np.ndarray,
        left_base_x: Optional[int],
        right_base_x: Optional[int],
    ) -> Tuple[LaneCluster, LaneCluster]:
        """
        Extracts separate left and right lane pixel clusters by marching stacked sliding
        windows bottom-to-top from the given base anchors.

        Args:
            binary_mask: 2D binary BEV mask (typically the longitudinal-filtered mask).
            left_base_x: Base column anchor for the left lane (or None if absent).
            right_base_x: Base column anchor for the right lane (or None if absent).

        Returns:
            Tuple `(left_cluster, right_cluster)` of `LaneCluster` objects.
        """
        mask_01 = self._validate_mask(binary_mask)
        left_cluster = self._trace_single_lane(mask_01, left_base_x)
        right_cluster = self._trace_single_lane(mask_01, right_base_x)
        return left_cluster, right_cluster

    def detect(self, binary_mask: np.ndarray) -> SlidingWindowResult:
        """
        Full spatial clustering pipeline:
            1. `filter_longitudinal_mask()` -> isolate longitudinal lane candidates once.
            2. `find_lane_anchors()` -> detect left & right base x-anchors.
            3. `trace_windows()` -> extract separate left & right lane pixel clusters.

        Args:
            binary_mask: 2D binary BEV road-marking mask (HxW, values {0, 1} or {0, 255}).

        Returns:
            SlidingWindowResult with `left` and `right` `LaneCluster`s, `anchors`, and `longitudinal_mask`.
        """
        longitudinal_mask = self.filter_longitudinal_mask(binary_mask)
        anchors = self.find_lane_anchors(longitudinal_mask, already_filtered=True)
        left_cluster, right_cluster = self.trace_windows(
            longitudinal_mask, anchors.left_x, anchors.right_x
        )
        return SlidingWindowResult(
            left=left_cluster,
            right=right_cluster,
            anchors=anchors,
            longitudinal_mask=longitudinal_mask,
        )
