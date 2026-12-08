"""
Unit tests for ColorLaneFilter.
"""

import pytest
from lane_detection.color_filter import ColorLaneFilter, ThresholdConfig


def test_default_config():
    """Verify default threshold parameters match DEDALUS BEV baseline specs."""
    config = ThresholdConfig()
    assert config.hls_l_min == 170
    assert config.hls_l_max == 255
    assert config.lab_b_min == 140
    assert config.lab_b_max == 255
    assert config.sobel_blur_kernel == 3
    assert config.sobel_kernel == 3
    assert config.sobel_thresh_min == 80
    assert config.sobel_thresh_max == 255
    assert config.sobel_norm_floor == 180.0
    assert config.sobel_use_nms is True
