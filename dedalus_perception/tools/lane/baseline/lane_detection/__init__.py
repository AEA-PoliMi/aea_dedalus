"""
lane_detection package for CARLA Town10HD perception baseline.
"""

from .color_filter import ColorLaneFilter, ThresholdConfig
from .evaluation import CARLA_ROADLINE_TAG, FrameMetrics, LaneEvaluator
from .perspective import PerspectiveConfig, PerspectiveTransformer
from .sliding_window import (
    LaneAnchors,
    LaneCluster,
    SlidingWindowConfig,
    SlidingWindowDetector,
    SlidingWindowResult,
    WindowBox,
)

__all__ = [
    'CARLA_ROADLINE_TAG',
    'ColorLaneFilter',
    'FrameMetrics',
    'LaneAnchors',
    'LaneCluster',
    'LaneEvaluator',
    'PerspectiveConfig',
    'PerspectiveTransformer',
    'SlidingWindowConfig',
    'SlidingWindowDetector',
    'SlidingWindowResult',
    'ThresholdConfig',
    'WindowBox',
]
