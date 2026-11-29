"""Front camera model: fisheye intrinsics plus the downward mount tilt."""

from dataclasses import dataclass

import cv2
import numpy as np

from drone_vision.vision_lib import CALIB_HEIGHT, CALIB_WIDTH, FISHEYE_D, FISHEYE_K

SIM_TILT_DEG = 50.0   # measured from the horizon in sim frames
REAL_TILT_DEG = 60.0  # DD24-B spec


@dataclass(frozen=True)
class CameraModel:
    K: np.ndarray
    D: np.ndarray
    width: int
    height: int
    tilt: float  # rad, positive = pointing down

    @classmethod
    def front(cls, tilt_deg=SIM_TILT_DEG):
        """The front camera, using the calibration in vision_lib."""
        return cls(FISHEYE_K, FISHEYE_D, CALIB_WIDTH, CALIB_HEIGHT, float(np.deg2rad(tilt_deg)))

    def undistort_normalized(self, pixels):
        """Raw fisheye pixels (N, 2) -> undistorted normalized coordinates (N, 2)."""
        pts = np.asarray(pixels, dtype=np.float64).reshape(-1, 1, 2)
        if len(pts) == 0:
            return np.empty((0, 2))
        return cv2.fisheye.undistortPoints(pts, self.K, self.D.reshape(4, 1)).reshape(-1, 2)
