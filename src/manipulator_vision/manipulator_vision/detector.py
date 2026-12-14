from dataclasses import dataclass
from typing import List, Optional, Tuple

import cv2
import numpy as np
import yaml


@dataclass
class VisionConfig:
    """Camera, HSV color filter, and 4-point planar calibration parameters."""
    camera_index: int
    frame_width: int
    frame_height: int
    hsv_lower: Tuple[int, int, int]
    hsv_upper: Tuple[int, int, int]
    min_area_px: float
    target_z_m: float
    pixel_corners: List[Tuple[float, float]]
    world_corners_m: List[Tuple[float, float]]

    @classmethod
    def from_yaml(cls, yaml_path: str) -> 'VisionConfig':
        """Load vision configuration from YAML file."""
        with open(yaml_path, 'r', encoding='utf-8') as file:
            data = yaml.safe_load(file)['vision_params']
        return cls(
            camera_index=int(data['camera_index']),
            frame_width=int(data['frame_width']),
            frame_height=int(data['frame_height']),
            hsv_lower=tuple(int(v) for v in data['hsv_lower']),  # type: ignore[arg-type]
            hsv_upper=tuple(int(v) for v in data['hsv_upper']),  # type: ignore[arg-type]
            min_area_px=float(data['min_area_px']),
            target_z_m=float(data['target_z_m']),
            pixel_corners=[(float(p[0]), float(p[1])) for p in data['pixel_corners']],
            world_corners_m=[(float(w[0]), float(w[1])) for w in data['world_corners_m']],
        )


@dataclass
class DetectionResult:
    """Output of single-frame HSV color detection and coordinate mapping."""
    detected: bool
    pixel_uv: Optional[Tuple[int, int]]
    world_xyz: Optional[Tuple[float, float, float]]
    area_px: float
    annotated_frame: np.ndarray


class ColorTargetDetector:
    """Detects a colored target in BGR frames and maps its centroid to robot (x, y, z)."""

    def __init__(self, config: VisionConfig) -> None:
        self.cfg = config
        src_pts = np.array(self.cfg.pixel_corners, dtype=np.float32)
        dst_pts = np.array(self.cfg.world_corners_m, dtype=np.float32)
        self.homography_matrix: np.ndarray = cv2.getPerspectiveTransform(src_pts, dst_pts)
        self._morph_kernel = np.ones((5, 5), np.uint8)

    def pixel_to_world(self, u: float, v: float) -> Tuple[float, float, float]:
        """Map pixel coordinate (u, v) to robot base_link frame (x, y, z) in meters."""
        pt_uv = np.array([[[u, v]]], dtype=np.float32)
        pt_xy = cv2.perspectiveTransform(pt_uv, self.homography_matrix)
        x_m = float(pt_xy[0, 0, 0])
        y_m = float(pt_xy[0, 0, 1])
        return (x_m, y_m, self.cfg.target_z_m)

    def process_frame(self, frame: np.ndarray) -> DetectionResult:
        """Run HSV thresholding, find largest contour, and draw debug overlays."""
        annotated = frame.copy()

        # Draw calibrated workspace boundary polygon in yellow
        poly_pts = np.array(self.cfg.pixel_corners, dtype=np.int32).reshape((-1, 1, 2))
        cv2.polylines(annotated, [poly_pts], isClosed=True, color=(0, 255, 255), thickness=2)

        # Preprocess and convert BGR -> HSV
        blurred = cv2.GaussianBlur(frame, (7, 7), 0)
        hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)

        lower = np.array(self.cfg.hsv_lower, dtype=np.uint8)
        upper = np.array(self.cfg.hsv_upper, dtype=np.uint8)
        mask = cv2.inRange(hsv, lower, upper)

        # Remove small speckles and fill holes inside object mask
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self._morph_kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self._morph_kernel)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return DetectionResult(False, None, None, 0.0, annotated)

        largest = max(contours, key=cv2.contourArea)
        area = float(cv2.contourArea(largest))
        if area < self.cfg.min_area_px:
            return DetectionResult(False, None, None, area, annotated)

        moments = cv2.moments(largest)
        if moments['m00'] == 0.0:
            return DetectionResult(False, None, None, area, annotated)

        u = int(moments['m10'] / moments['m00'])
        v = int(moments['m01'] / moments['m00'])
        x_m, y_m, z_m = self.pixel_to_world(float(u), float(v))

        # Draw detection contour, centroid dot, and real-world coordinate label
        cv2.drawContours(annotated, [largest], -1, (0, 255, 0), 2)
        cv2.circle(annotated, (u, v), 6, (0, 0, 255), -1)
        label = f'XYZ: ({x_m:.3f}, {y_m:.3f}, {z_m:.3f}) m'
        cv2.putText(
            annotated,
            label,
            (max(10, u - 90), max(25, v - 15)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (0, 255, 0),
            2,
        )

        return DetectionResult(
            detected=True,
            pixel_uv=(u, v),
            world_xyz=(x_m, y_m, z_m),
            area_px=area,
            annotated_frame=annotated,
        )
