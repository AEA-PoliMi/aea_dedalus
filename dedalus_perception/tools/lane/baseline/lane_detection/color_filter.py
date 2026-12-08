"""
Color and Edge Thresholding Module for Lane Detection.

Part of the DEDALUS Perception Stack (CARLA Town10HD -> Yahboom ROSMASTER R2).
This module isolates lane markings from asphalt and ambient noise using:
1. HLS Color Space (L-channel) for white markings.
2. LAB Color Space (B-channel) for yellow markings.
3. Sobel-X spatial derivative for longitudinal road edges.
"""

from dataclasses import dataclass
from typing import Optional
import cv2
import numpy as np


@dataclass
class ThresholdConfig:
    """Threshold parameters for color and gradient isolation on Bird's-Eye View (BEV) road images."""
    # White markings: HLS (Hue, Lightness, Saturation)
    hls_l_min: int = 170
    hls_l_max: int = 255

    # Yellow markings: LAB (Luminance, A: Green-Red, B: Blue-Yellow)
    lab_b_min: int = 140
    lab_b_max: int = 255

    # Edge features: Sobel-X on Gaussian-smoothed grayscale BEV road ROI
    sobel_blur_kernel: int = 3
    sobel_kernel: int = 3
    sobel_thresh_min: int = 80
    sobel_thresh_max: int = 255
    sobel_norm_floor: float = 180.0
    sobel_use_nms: bool = True


class ColorLaneFilter:
    """
    Multimodal threshold filter combining color spaces (HLS, LAB)
    and spatial derivatives (Sobel-x) to produce a clean binary lane mask.
    """

    def __init__(self, config: Optional[ThresholdConfig] = None):
        self.config = config if config is not None else ThresholdConfig()
        erode_size = self.config.sobel_blur_kernel + self.config.sobel_kernel + 1
        self._erode_kernel = np.ones((erode_size, erode_size), dtype=np.uint8)
        self._nms_kernel = np.ones((1, 3), dtype=np.uint8)

    def _validate_image(self, img_bgr: np.ndarray) -> None:
        """Validates that the input is a non-empty 3-channel BGR image."""
        if img_bgr is None or img_bgr.size == 0:
            raise ValueError("Input image is None or empty.")
        if img_bgr.ndim != 3 or img_bgr.shape[2] != 3:
            raise ValueError(f"Expected a 3-channel BGR image (HxWx3), got shape {img_bgr.shape}.")

    def extract_white_mask(self, img_bgr: np.ndarray) -> np.ndarray:
        """
        Isolates white lane markings using the L (Lightness) channel of the HLS color space.
        
        The L-channel captures pure surface luminance while being resilient to variations
        in color saturation and moderate shadows.
        
        Args:
            img_bgr: Input BGR image (uint8, HxWx3).
            
        Returns:
            Binary mask (uint8, HxW) with 1 for candidate white lane pixels and 0 elsewhere.
        """
        self._validate_image(img_bgr)

        # Step 1: Convert BGR image to HLS color space
        hls = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2HLS)
        
        # Step 2: Extract Lightness channel (channel index 1 in OpenCV HLS)
        l_channel = hls[:, :, 1]
        
        # Step 3: Apply min/max thresholding -> binary {0, 1}
        mask_255 = cv2.inRange(l_channel, self.config.hls_l_min, self.config.hls_l_max)
        white_mask = (mask_255 > 0).astype(np.uint8)
        
        return white_mask

    def extract_yellow_mask(self, img_bgr: np.ndarray) -> np.ndarray:
        """
        Isolates yellow lane markings using the B (blue-yellow) channel of the LAB color space.
        
        In 8-bit OpenCV LAB, neutral gray/white sits at B = 128, blue is < 128, and yellow is > 128.
        High B-channel values isolate yellow chromaticity while ignoring white sun glare or headlights.
        
        Args:
            img_bgr: Input BGR image (uint8, HxWx3).
            
        Returns:
            Binary mask (uint8, HxW) with 1 for candidate yellow lane pixels and 0 elsewhere.
        """
        self._validate_image(img_bgr)

        # Step 1: Convert BGR image to CIE LAB color space
        lab = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2LAB)

        # Step 2: Extract B channel (channel index 2 in OpenCV LAB)
        b_channel = lab[:, :, 2]

        # Step 3: Apply min/max thresholding -> binary {0, 1}
        mask_255 = cv2.inRange(b_channel, self.config.lab_b_min, self.config.lab_b_max)
        yellow_mask = (mask_255 > 0).astype(np.uint8)

        return yellow_mask

    def extract_sobel_mask(self, img_bgr: np.ndarray) -> np.ndarray:
        """
        Isolates high-contrast vertical lane boundaries using the Sobel-X gradient operator.
        
        Computes the 1st-order horizontal derivative (dx=1, dy=0) in 32-bit float (CV_32F)
        to capture both dark-to-bright (left edge) and bright-to-dark (right edge) transitions,
        optionally applies SIMD 1D Horizontal Non-Maximum Suppression via 1x3 dilation, then
        normalizes the magnitude to [0, 255] and thresholds into {0, 1}.
        
        Args:
            img_bgr: Input BGR image (uint8, HxWx3).
            
        Returns:
            Binary mask (uint8, HxW) with 1 for strong horizontal gradient pixels and 0 elsewhere.
        """
        self._validate_image(img_bgr)

        # Step 1: Convert BGR image to grayscale
        gray = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2GRAY)

        # Mask out the artificial step at the black (0) out-of-bounds BEV warp borders
        # before smoothing/differentiating (combined receptive field = blur + sobel)
        valid_fov = (gray > 0).astype(np.uint8)
        valid_interior = cv2.erode(valid_fov, self._erode_kernel, iterations=1)

        # Step 2: Apply Gaussian blur (3x3 default) to suppress high-frequency asphalt grain
        k_blur = self.config.sobel_blur_kernel
        blurred = cv2.GaussianBlur(gray, (k_blur, k_blur), 0) if k_blur > 1 else gray

        # Step 3: Compute Sobel derivative along X-axis in 32-bit float (SIMD-friendly, half cache footprint)
        sobelx = cv2.Sobel(blurred, cv2.CV_32F, 1, 0, ksize=self.config.sobel_kernel)
        abs_sobelx = np.abs(sobelx)
        abs_sobelx[valid_interior == 0] = 0.0

        # Step 4: Normalize gradient magnitude to 8-bit [0, 255] with a minimum floor
        # so empty asphalt frames do not amplify low-level grain noise up to 255.
        max_val = float(abs_sobelx.max())
        if max_val <= 0.0:
            return np.zeros_like(gray, dtype=np.uint8)

        norm_denom = max(max_val, self.config.sobel_norm_floor)
        scale = np.float32(255.0 / norm_denom)
        scaled_sobel = (abs_sobelx * scale).astype(np.uint8)

        # Step 5: Apply min/max thresholding -> binary {0, 1}
        mask_255 = cv2.inRange(scaled_sobel, self.config.sobel_thresh_min, self.config.sobel_thresh_max)

        # Optional 1D Horizontal Non-Maximum Suppression (NMS) via OpenCV SIMD 1x3 dilation:
        # Thins blurred Sobel edges to exact 1-px horizontal peaks without extra full-frame copies.
        if self.config.sobel_use_nms:
            dilated_h = cv2.dilate(abs_sobelx, self._nms_kernel)
            is_peak = (abs_sobelx == dilated_h) & (abs_sobelx > 0.0)
            sobel_mask = ((mask_255 > 0) & is_peak).astype(np.uint8)
        else:
            sobel_mask = (mask_255 > 0).astype(np.uint8)

        return sobel_mask

    def filter(self, img_bgr: np.ndarray) -> np.ndarray:
        """
        Combines white, yellow, and Sobel masks via bitwise OR into a final binary mask (0 or 1).
        
        Args:
            img_bgr: Input BGR image (uint8, HxWx3).
            
        Returns:
            Combined binary mask (uint8, HxW) with 1 for lane markings and 0 for background.
        """
        self._validate_image(img_bgr)

        white_mask = self.extract_white_mask(img_bgr)
        yellow_mask = self.extract_yellow_mask(img_bgr)
        sobel_mask = self.extract_sobel_mask(img_bgr)

        # Fuse multimodal binary masks ({0, 1}) using bitwise OR
        combined_mask = (white_mask | yellow_mask | sobel_mask).astype(np.uint8)

        return combined_mask
