"""
Semantic Segmentation Benchmarking & Evaluation Module.

Part of the DEDALUS Perception Stack (CARLA 0.9.16 -> Yahboom ROSMASTER R2).
Evaluates binary lane masks against CARLA's `sensor.camera.semantic_segmentation`
ground truth (RoadLine tag = 24), computing:
- True Positives (TP), False Positives (FP), False Negatives (FN)
- Intersection over Union (IoU / Jaccard Index)
- Precision, Recall, and F1-Score
- Per-frame computational latency (ms)
"""

from dataclasses import dataclass
import cv2
import numpy as np


# CARLA 0.9.16 semantic segmentation tag for painted road markings ("RoadLine")
CARLA_ROADLINE_TAG: int = 24


@dataclass
class FrameMetrics:
    """Pixel-level segmentation metrics for a single frame or aggregated dataset."""
    tp: int
    fp: int
    fn: int
    iou: float
    precision: float
    recall: float
    f1_score: float
    latency_ms: float = 0.0


class LaneEvaluator:
    """
    Computes pixel-level segmentation metrics (IoU, Precision, Recall, F1)
    comparing predicted BEV binary masks against CARLA semantic ground truth.
    """

    def __init__(self, roadline_tag: int = CARLA_ROADLINE_TAG):
        self.roadline_tag = roadline_tag

    def extract_gt_mask(self, seg_img: np.ndarray) -> np.ndarray:
        """
        Extracts the binary ground-truth mask {0, 1} for road lines from a CARLA
        semantic segmentation frame.
        
        Supports both single-channel class ID images (saved by 01_registra.py)
        and 3-channel BGR CARLA raw segmentation images (where class ID is in the Red channel).
        """
        if seg_img is None or seg_img.size == 0:
            raise ValueError("Segmentation image is None or empty.")

        if seg_img.ndim == 3:
            class_map = seg_img[:, :, 2]
        else:
            class_map = seg_img

        gt_mask = (class_map == self.roadline_tag).astype(np.uint8)
        return gt_mask

    @staticmethod
    def warp_gt_to_bev(
        gt_persp_mask: np.ndarray,
        homography_matrix: np.ndarray,
        img_width: int = 960,
        img_height: int = 540,
    ) -> np.ndarray:
        """
        Warps the perspective ground-truth binary mask into Bird's-Eye View (BEV)
        using nearest-neighbor interpolation (`cv2.INTER_NEAREST`) to preserve exact binary labels.
        """
        gt_bev = cv2.warpPerspective(
            gt_persp_mask,
            homography_matrix,
            (img_width, img_height),
            flags=cv2.INTER_NEAREST,
        )
        return (gt_bev > 0).astype(np.uint8)

    @staticmethod
    def compute_metrics(
        pred_mask: np.ndarray,
        gt_mask: np.ndarray,
        latency_ms: float = 0.0,
    ) -> FrameMetrics:
        """
        Computes TP, FP, FN, IoU, Precision, Recall, and F1-Score between a predicted
        binary mask {0, 1} and a ground-truth binary mask {0, 1}.
        """
        pred_bool = pred_mask > 0
        gt_bool = gt_mask > 0

        tp = int(np.sum(pred_bool & gt_bool))
        fp = int(np.sum(pred_bool & (~gt_bool)))
        fn = int(np.sum((~pred_bool) & gt_bool))

        union = tp + fp + fn
        # If both ground truth and prediction have zero lane pixels, IoU is 1.0
        iou = float(tp / union) if union > 0 else 1.0

        precision = float(tp / (tp + fp)) if (tp + fp) > 0 else (1.0 if fn == 0 else 0.0)
        recall = float(tp / (tp + fn)) if (tp + fn) > 0 else 1.0

        if (precision + recall) > 0.0:
            f1_score = float(2.0 * precision * recall / (precision + recall))
        else:
            f1_score = 0.0

        return FrameMetrics(
            tp=tp,
            fp=fp,
            fn=fn,
            iou=iou,
            precision=precision,
            recall=recall,
            f1_score=f1_score,
            latency_ms=latency_ms,
        )

    @staticmethod
    def extract_vertical_boundaries(gt_mask: np.ndarray) -> np.ndarray:
        """
        Extracts 1-pixel-wide vertical boundaries of ground-truth lane markings.

        A ground-truth lane pixel is a vertical boundary pixel if either its immediate
        left or immediate right neighbor is background (0). This matches the exact
        physical edges targeted by the horizontal Sobel-X derivative operator.
        """
        gt_bool = gt_mask > 0
        left_bg = np.ones_like(gt_bool)
        left_bg[:, 1:] = ~gt_bool[:, :-1]
        right_bg = np.ones_like(gt_bool)
        right_bg[:, :-1] = ~gt_bool[:, 1:]
        return (gt_bool & (left_bg | right_bg)).astype(np.uint8)

    @staticmethod
    def compute_boundary_metrics(
        pred_edges: np.ndarray,
        gt_mask: np.ndarray,
        tolerance_px: int = 1,
        latency_ms: float = 0.0,
    ) -> FrameMetrics:
        """
        Evaluates a standalone edge mask (e.g., Sobel-X) against the vertical boundaries
        of the ground-truth lane mask with a symmetric spatial tolerance (+/- tolerance_px).

        Returns a FrameMetrics where:
            - precision: fraction of predicted edge pixels within +/- tolerance_px of a true edge
            - recall:    fraction of true vertical edge pixels matched within +/- tolerance_px
            - f1_score:  harmonic mean of boundary precision and recall
            - tp/fp/fn:  pixel counts (tp=matched pred edges, fp=off-edge pred pixels, fn=missed GT edges)
        """
        gt_edges = LaneEvaluator.extract_vertical_boundaries(gt_mask)
        pred_bool = pred_edges > 0
        gt_bool = gt_edges > 0

        if tolerance_px > 0:
            ksize = 2 * tolerance_px + 1
            kernel = np.ones((ksize, ksize), dtype=np.uint8)
            gt_band = cv2.dilate(gt_edges, kernel, iterations=1) > 0
            pred_band = cv2.dilate(pred_bool.astype(np.uint8), kernel, iterations=1) > 0
        else:
            gt_band = gt_bool
            pred_band = pred_bool

        tp_prec = int(np.sum(pred_bool & gt_band))
        fp = int(np.sum(pred_bool & (~gt_band)))
        tp_rec = int(np.sum(gt_bool & pred_band))
        fn = int(np.sum(gt_bool & (~pred_band)))

        n_pred = tp_prec + fp
        n_gt = tp_rec + fn
        precision = float(tp_prec / n_pred) if n_pred > 0 else (1.0 if n_gt == 0 else 0.0)
        recall = float(tp_rec / n_gt) if n_gt > 0 else 1.0
        f1_score = float(2.0 * precision * recall / (precision + recall)) if (precision + recall) > 0.0 else 0.0

        union = tp_prec + fp + fn
        iou = float(tp_prec / union) if union > 0 else 1.0

        return FrameMetrics(
            tp=tp_prec,
            fp=fp,
            fn=fn,
            iou=iou,
            precision=precision,
            recall=recall,
            f1_score=f1_score,
            latency_ms=latency_ms,
        )

    @staticmethod
    def create_confusion_overlay(pred_mask: np.ndarray, gt_mask: np.ndarray) -> np.ndarray:
        """
        Creates a color-coded BGR confusion image (uint8, HxWx3):
            - Green (0, 255, 0): True Positives (TP - correctly detected lane pixels)
            - Red   (0, 0, 255): False Positives (FP - noise / non-lane detected as lane)
            - Blue  (255, 0, 0): False Negatives (FN - missed ground-truth lane pixels)
        """
        pred_bool = pred_mask > 0
        gt_bool = gt_mask > 0

        overlay = np.zeros((*pred_mask.shape[:2], 3), dtype=np.uint8)
        overlay[pred_bool & gt_bool] = (0, 255, 0)       # Green = TP
        overlay[pred_bool & (~gt_bool)] = (0, 0, 255)    # Red   = FP
        overlay[(~pred_bool) & gt_bool] = (255, 0, 0)    # Blue  = FN
        return overlay
