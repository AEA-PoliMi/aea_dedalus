"""
Perspective Transformation & Camera Geometry Module (IPM / Bird's-Eye View).

Part of the DEDALUS Perception Stack (CARLA -> Yahboom ROSMASTER R2).

Coordinate Conventions (ROS REP-103 & OpenCV Pinhole Standard):
    1. Vehicle `base_link` frame {b} (right-handed, ROS REP-103):
        - X_b: Forward (toward the front of the car)
        - Y_b: Left (along the rear wheel axle, from right to left)
        - Z_b: Up (vertical; flat road surface is the plane Z_b = 0)

    2. Camera Optical frame {c} (right-handed, ROS *_optical_frame / OpenCV):
        - Z_c: Forward along the camera optical axis
        - X_c: Horizontal, from left to right in the image
        - Y_c: Downward in the image (completing the right-handed system: Y_c = Z_c x X_c)

Pipeline:
    1. Build 3x3 pinhole intrinsic matrix K and extrinsic transform (R_b^c, t_b^c).
    2. Build exact planar homography H_{ground->img} = K [r1, r2, t_b^c] and its inverse
       H_{img->ground} for mapping between road coordinates (X_road, Y_road, 0) and pixels (u, v).
    3. Compute X_nearest automatically by back-projecting the bottom-center pixel (W/2, H)
       into `base_link` via H_{img->ground}.
    4. Define the metric road ROI [X_nearest, X_far] x [-Y_half, +Y_half] in `base_link`,
       project its 4 corners into the undistorted image (`src_points`), and compute the
       Image <-> BEV homography (H, H_inv) mapping `src_points` to the standard BEV rectangle
       `dst_points` spanning [W/4, 3W/4] x [0, H].
    5. Optionally apply lens undistortion (`enable_undistort=False` in CARLA, True on real R2)
       and warp frames into Bird's-Eye View (`warp_to_bev`).
"""

from dataclasses import dataclass
import json
from typing import Any, Optional, Tuple
import cv2
import numpy as np


@dataclass
class PerspectiveConfig:
    """Configuration for camera intrinsics, extrinsics, undistortion, and road ROI."""
    # Camera resolution & horizontal FOV (shared DEDALUS CARLA setup: comune.py / camera_info.json)
    img_width: int = 960
    img_height: int = 540
    fov_deg: float = 90.0

    # Camera mounting extrinsics in ROS `base_link` (origin on ground under rear axle: X forward, Y left, Z up).
    # In CARLA Tesla Model 3: cam_x_from_center = +1.5 m, base_link_from_center = -1.471 m -> cam_x = 2.971 m.
    cam_x: float = 2.971         # Forward from base_link origin (m)
    cam_y: float = 0.0           # Left from base_link origin (m)
    cam_z: float = 1.5           # Height above ground plane Z_b = 0 (m)
    cam_pitch_deg: float = -8.0  # CARLA pitch convention: negative = tilted downward by 8 deg

    # Undistortion switch (False in CARLA simulation, True on physical Yahboom R2)
    enable_undistort: bool = False
    dist_coeffs: Tuple[float, float, float, float, float] = (0.0, 0.0, 0.0, 0.0, 0.0)

    # Metric Road ROI in `base_link` (Z_road = 0):
    # X_nearest is computed automatically from pixel (W/2, H) (~4.94 m in base_link, ~1.96 m ahead of camera).
    # X_far = 15.0 m gives >10 m of longitudinal road span (10.06 m) with crisp pixel density.
    # Y_half = 2.0 m encloses the ~3.64 m lane width while staying inside the 90 deg near-field FOV.
    roi_x_far: float = 15.0
    roi_y_half: float = 2.0

    # Standard BEV horizontal margin ratio (0.25 -> dst_u in [W/4, 3W/4] = [240, 720])
    bev_x_margin_ratio: float = 0.25

    @classmethod
    def from_camera_info_json(cls, json_path: str, **overrides: Any) -> "PerspectiveConfig":
        """
        Loads camera intrinsics and extrinsics directly from a DEDALUS session `camera_info.json`
        and converts CARLA vehicle-center coordinates (x forward, y RIGHT, z up) into
        ROS `base_link` rear-axle coordinates (x forward, y LEFT, z up).
        """
        with open(json_path, "r", encoding="utf-8") as f:
            data = json.load(f)

        cam_x_center = float(data["cam_x_from_center"])
        cam_y_center = float(data.get("cam_y_from_center", 0.0))
        base_link_center = float(data["base_link_from_center"])

        params: dict[str, Any] = {
            "img_width": int(data["width"]),
            "img_height": int(data["height"]),
            "fov_deg": float(data["fov_deg"]),
            "cam_x": cam_x_center - base_link_center,
            "cam_y": -cam_y_center,  # CARLA y-right -> ROS base_link y-left
            "cam_z": float(data["cam_z"]),
            "cam_pitch_deg": float(data["cam_pitch_deg"]),
        }
        params.update(overrides)
        return cls(**params)


class PerspectiveTransformer:
    """
    Unified Inverse Perspective Mapping (IPM) transformer derived directly from
    camera intrinsics (K), extrinsics (R_b^c, t_b^c), and a metric road ROI in `base_link`.
    """

    def __init__(self, config: Optional[PerspectiveConfig] = None):
        self.config = config if config is not None else PerspectiveConfig()

        # 1. Intrinsics & distortion coefficients
        self.camera_matrix: np.ndarray = self.compute_intrinsic_matrix()
        self.dist_coeffs: np.ndarray = np.array(self.config.dist_coeffs, dtype=np.float64)

        # 2. Extrinsics: base_link {b} -> camera_optical_frame {c}
        self.rotation_b_to_c, self.translation_b_to_c = self.compute_extrinsic_matrices()

        # 3. Planar ground (Z_b = 0) <-> undistorted image homographies
        self.h_ground_to_img, self.h_img_to_ground = self.compute_ground_homography()

        # 4. Automatic road ROI & Image <-> BEV homographies
        self.x_nearest: float = 0.0
        self.roi_corners_road: np.ndarray = np.empty((4, 2), dtype=np.float64)
        self.src_points: np.ndarray = np.empty((4, 2), dtype=np.float32)
        self.dst_points: np.ndarray = np.empty((4, 2), dtype=np.float32)
        self.xm_per_pix: float = 0.0
        self.ym_per_pix: float = 0.0
        self.homography_matrix, self.inv_homography_matrix = self.compute_bev_homography()

    @classmethod
    def from_camera_info_json(cls, json_path: str, **overrides: Any) -> "PerspectiveTransformer":
        """Convenience constructor loading camera geometry directly from a session `camera_info.json`."""
        cfg = PerspectiveConfig.from_camera_info_json(json_path, **overrides)
        return cls(cfg)

    def compute_intrinsic_matrix(self) -> np.ndarray:
        """
        Computes the 3x3 pinhole camera intrinsic matrix K:
            fx = fy = W / (2 * tan(FOV / 2))
            cx = W / 2, cy = H / 2
        """
        fov_rad = np.deg2rad(self.config.fov_deg)
        fx = self.config.img_width / (2.0 * np.tan(fov_rad / 2.0))
        fy = fx
        cx = self.config.img_width / 2.0
        cy = self.config.img_height / 2.0

        return np.array([
            [fx, 0.0, cx],
            [0.0, fy, cy],
            [0.0, 0.0, 1.0],
        ], dtype=np.float64)

    def compute_extrinsic_matrices(self) -> Tuple[np.ndarray, np.ndarray]:
        """
        Computes the rigid transformation (R_b^c, t_b^c) from ROS `base_link` {b}
        (X forward, Y left, Z up) to OpenCV `camera_optical_frame` {c}
        (X right, Y down, Z forward along optical axis):
            P_c = R_b^c * P_b + t_b^c = R_b^c * (P_b - t_cam^b)

        Returns:
            (R_b^c of shape (3, 3), t_b^c of shape (3, 1)) in float64.
        """
        # Downward tilt angle alpha > 0 (CARLA pitch=-8 deg -> alpha=+8 deg = ROS pitch around +Y_b)
        alpha = np.deg2rad(-self.config.cam_pitch_deg)
        cos_a = float(np.cos(alpha))
        sin_a = float(np.sin(alpha))

        # Rows of R_b^c are the unit axes of {c} expressed in {b}:
        #   x_c^(b) = [ 0,     -1,  0    ]  (Right = -Y_b)
        #   y_c^(b) = [-sin a,  0, -cos a]  (Down, pitched backward by alpha)
        #   z_c^(b) = [ cos a,  0, -sin a]  (Optical forward, pitched downward by alpha)
        r_b_to_c = np.array([
            [0.0, -1.0, 0.0],
            [-sin_a, 0.0, -cos_a],
            [cos_a, 0.0, -sin_a],
        ], dtype=np.float64)

        t_cam_in_b = np.array([
            [self.config.cam_x],
            [self.config.cam_y],
            [self.config.cam_z],
        ], dtype=np.float64)

        t_b_to_c = -r_b_to_c @ t_cam_in_b
        return r_b_to_c, t_b_to_c

    def compute_ground_homography(self) -> Tuple[np.ndarray, np.ndarray]:
        """
        Computes the exact 3x3 planar homography between the road plane (Z_b = 0) in `base_link`
        and the undistorted camera image plane:
            s * [u, v, 1]^T = K * [r1, r2, t_b^c] * [X_road, Y_road, 1]^T

        Returns:
            (H_ground_to_img, H_img_to_ground), each of shape (3, 3) float64.
        """
        extrinsic_ground = np.column_stack((
            self.rotation_b_to_c[:, 0],
            self.rotation_b_to_c[:, 1],
            self.translation_b_to_c[:, 0],
        ))
        h_ground_to_img = self.camera_matrix @ extrinsic_ground
        h_img_to_ground = np.linalg.inv(h_ground_to_img)
        return h_ground_to_img, h_img_to_ground

    def road_to_image(self, road_points_xy: np.ndarray) -> np.ndarray:
        """
        Projects 2D road points (X_road, Y_road) on plane Z_b = 0 in `base_link` (meters)
        into undistorted camera pixel coordinates (u, v).

        Args:
            road_points_xy: Array of shape (N, 2) with columns [X_road, Y_road] in meters.

        Returns:
            Array of shape (N, 2) with pixel coordinates [u, v] in float32.
        """
        pts = np.asarray(road_points_xy, dtype=np.float64)
        ones = np.ones((pts.shape[0], 1), dtype=np.float64)
        homog_road = np.hstack((pts, ones))  # (N, 3)

        homog_img = (self.h_ground_to_img @ homog_road.T).T  # (N, 3)
        w = homog_img[:, 2:3]
        if np.any(w <= 0.0):
            raise ValueError("One or more road points lie behind or on the camera focal plane (Z_c <= 0).")

        uv = homog_img[:, :2] / w
        return uv.astype(np.float32)

    def image_to_road(self, image_points_uv: np.ndarray) -> np.ndarray:
        """
        Back-projects undistorted camera pixel coordinates (u, v) onto the flat road plane
        (Z_b = 0) in `base_link` coordinates (X_road, Y_road) in meters.

        Args:
            image_points_uv: Array of shape (N, 2) with pixel coordinates [u, v].

        Returns:
            Array of shape (N, 2) with road coordinates [X_road, Y_road] in meters (float64).
        """
        pts = np.asarray(image_points_uv, dtype=np.float64)
        ones = np.ones((pts.shape[0], 1), dtype=np.float64)
        homog_img = np.hstack((pts, ones))  # (N, 3)

        homog_road = (self.h_img_to_ground @ homog_img.T).T  # (N, 3)
        w = homog_road[:, 2:3]
        if np.any(np.abs(w) < 1e-9):
            raise ValueError("One or more image pixels lie on the horizon line and cannot project to Z_b = 0.")

        xy_road = homog_road[:, :2] / w
        return xy_road.astype(np.float64)

    def compute_bev_homography(self) -> Tuple[np.ndarray, np.ndarray]:
        """
        Derives the Image <-> BEV homography matrices from the road ROI in `base_link`:
            1. Back-projects bottom-center pixel (W/2, H) to find X_nearest in `base_link`.
            2. Defines the 4 road ROI corners on [X_nearest, roi_x_far] x [-roi_y_half, +roi_y_half].
            3. Projects those 4 road corners to undistorted image pixels (`src_points`).
            4. Maps `src_points` to the standard BEV destination rectangle (`dst_points`):
               [W/4, 3W/4] x [0, H].
            5. Computes H (image -> BEV), H_inv (BEV -> image), and metric scales (xm_per_pix, ym_per_pix).
        """
        w = float(self.config.img_width)
        h = float(self.config.img_height)

        # Step 1: Compute X_nearest from bottom-center pixel (W/2, H)
        bottom_center_px = np.array([[w / 2.0, h]], dtype=np.float64)
        nearest_road_pt = self.image_to_road(bottom_center_px)[0]
        self.x_nearest = float(nearest_road_pt[0])

        x_far = float(self.config.roi_x_far)
        y_half = float(self.config.roi_y_half)
        if x_far <= self.x_nearest:
            raise ValueError(
                f"roi_x_far ({x_far:.2f} m) must be greater than X_nearest ({self.x_nearest:.2f} m)."
            )

        # Step 2: 4 ROI corners in `base_link` (X forward, Y left)
        # Order: [Bottom-Left, Bottom-Right, Top-Right, Top-Left]
        self.roi_corners_road = np.array([
            [self.x_nearest, +y_half],  # Near-Left  -> BEV Bottom-Left
            [self.x_nearest, -y_half],  # Near-Right -> BEV Bottom-Right
            [x_far,          -y_half],  # Far-Right  -> BEV Top-Right
            [x_far,          +y_half],  # Far-Left   -> BEV Top-Left
        ], dtype=np.float64)

        # Step 3: Project the 4 road ROI corners into undistorted camera image pixels
        self.src_points = self.road_to_image(self.roi_corners_road)

        # Step 4: Standard BEV destination rectangle ([W/4, 3W/4] x [0, H])
        margin_x = w * self.config.bev_x_margin_ratio
        dst_left = margin_x
        dst_right = w - margin_x
        self.dst_points = np.array([
            [dst_left,  h],    # Bottom-Left  (240, 540)
            [dst_right, h],    # Bottom-Right (720, 540)
            [dst_right, 0.0],  # Top-Right    (720, 0)
            [dst_left,  0.0],  # Top-Left     (240, 0)
        ], dtype=np.float32)

        # Step 5: Compute spatial scale factors (meters per BEV pixel)
        self.xm_per_pix = (2.0 * y_half) / (dst_right - dst_left)
        self.ym_per_pix = (x_far - self.x_nearest) / h

        # Step 6: Compute Image <-> BEV homography matrices via DLT
        h_img_to_bev = cv2.getPerspectiveTransform(self.src_points, self.dst_points)
        h_bev_to_img = cv2.getPerspectiveTransform(self.dst_points, self.src_points)
        return h_img_to_bev, h_bev_to_img

    def bev_to_road(self, bev_points_uv: np.ndarray) -> np.ndarray:
        """
        Converts BEV pixel coordinates (u', v') directly into ROS `base_link` road
        coordinates (X_road, Y_road) in meters:
            X_road = roi_x_far - v' * ym_per_pix
            Y_road = (W / 2 - u') * xm_per_pix
        """
        pts = np.asarray(bev_points_uv, dtype=np.float64)
        u_bev = pts[:, 0]
        v_bev = pts[:, 1]

        x_road = self.config.roi_x_far - v_bev * self.ym_per_pix
        y_road = (self.config.img_width / 2.0 - u_bev) * self.xm_per_pix
        return np.column_stack((x_road, y_road))

    def undistort(self, img_bgr: np.ndarray) -> np.ndarray:
        """
        Applies radial and tangential lens undistortion if enabled.

        In CARLA simulation, `enable_undistort` defaults to False (zero-cost bypass).
        On the physical Yahboom ROSMASTER R2, set `enable_undistort=True` with calibrated
        distortion coefficients.
        """
        if not self.config.enable_undistort:
            return img_bgr

        return cv2.undistort(img_bgr, self.camera_matrix, self.dist_coeffs)

    def warp_to_bev(self, img_bgr: np.ndarray) -> np.ndarray:
        """
        Undistorts (if enabled) and transforms a perspective camera frame into a
        top-down Bird's-Eye View (BEV) image using bilinear interpolation.
        """
        if img_bgr is None or img_bgr.size == 0:
            raise ValueError("Input image is None or empty.")

        undistorted = self.undistort(img_bgr)
        dsize = (self.config.img_width, self.config.img_height)
        return cv2.warpPerspective(
            undistorted,
            self.homography_matrix,
            dsize,
            flags=cv2.INTER_LINEAR,
        )

    def warp_to_perspective(self, bev_img: np.ndarray) -> np.ndarray:
        """
        Projects a Bird's-Eye View image or overlay back into the undistorted camera
        perspective frame using H_inv.
        """
        if bev_img is None or bev_img.size == 0:
            raise ValueError("Input BEV image is None or empty.")

        dsize = (self.config.img_width, self.config.img_height)
        return cv2.warpPerspective(
            bev_img,
            self.inv_homography_matrix,
            dsize,
            flags=cv2.INTER_LINEAR,
        )
