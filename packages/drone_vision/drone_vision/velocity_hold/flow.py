"""Horizontal velocity from the camera, by tracking the floor between frames.

Camera model and floor geometry first, then the estimator.
"""

from dataclasses import dataclass

import cv2
import numpy as np

from drone_vision.vision_lib import CALIB_HEIGHT, CALIB_WIDTH, FISHEYE_D, FISHEYE_K

SIM_TILT_DEG = 50.0  # measured from the horizon in sim frames; the real DD24-B is 60


@dataclass(frozen=True)
class CameraModel:
    K: np.ndarray
    D: np.ndarray
    width: int
    height: int
    tilt: float  # rad, positive = pointing down

    @classmethod
    def front(cls, tilt_deg=SIM_TILT_DEG, width=CALIB_WIDTH, height=CALIB_HEIGHT):
        """The front camera, with the vision_lib calibration scaled to the frame size."""
        K = FISHEYE_K.copy()
        K[0] *= width / CALIB_WIDTH    # fx, cx
        K[1] *= height / CALIB_HEIGHT  # fy, cy
        return cls(K, FISHEYE_D, width, height, float(np.deg2rad(tilt_deg)))

    def rays(self, pixels):
        """Raw fisheye pixels (N, 2) -> unit rays (N, 3) in the camera frame."""
        pts = np.asarray(pixels, dtype=np.float64).reshape(-1, 1, 2)
        if len(pts) == 0:
            return np.empty((0, 3))
        return rays_from_normalized(cv2.fisheye.undistortPoints(pts, self.K, self.D.reshape(4, 1)))


MIN_DEPRESSION = np.deg2rad(2.0)  # rays closer to the horizon than this are rejected

# Camera optical frame -> body frame, for a camera looking straight ahead
_OPTICAL_TO_BODY = np.array([
    [0.0, 0.0, 1.0],
    [-1.0, 0.0, 0.0],
    [0.0, -1.0, 0.0],
])


def rot_x(angle):
    """Rotation about the forward axis (positive = right side down)."""
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def rot_y(angle):
    """Rotation about the left axis (positive = nose down)."""
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def camera_to_level(camera_tilt, roll=0.0, pitch=0.0):
    """Rotation from camera directions to the level frame (body without roll and pitch)."""
    return rot_y(pitch) @ rot_x(roll) @ rot_y(camera_tilt) @ _OPTICAL_TO_BODY


def rays_from_normalized(points):
    """Undistorted normalized image points (N, 2) -> unit rays (N, 3) in the camera frame."""
    pts = np.asarray(points, dtype=float).reshape(-1, 2)
    rays = np.column_stack([pts, np.ones(len(pts))])
    return rays / np.linalg.norm(rays, axis=1, keepdims=True)


def intersect_floor(rays, height, camera_tilt, roll=0.0, pitch=0.0, min_depression=MIN_DEPRESSION):
    """Floor points (N, 2) in the level frame, plus a mask of rays that hit the floor.

    Rays at or near the horizon are rejected (NaN), since their distance blows up.
    """
    if height <= 0.0:
        raise ValueError(f"height must be positive, got {height}")

    # Ray directions in the level frame
    d = np.asarray(rays, dtype=float).reshape(-1, 3) @ camera_to_level(camera_tilt, roll, pitch).T

    # Keep rays pointing clearly below the horizon
    depression = np.arctan2(-d[:, 2], np.hypot(d[:, 0], d[:, 1]))
    ok = depression > min_depression

    # Scale each ray until it drops by `height`
    points = np.full((len(d), 2), np.nan)
    points[ok] = d[ok, :2] * (height / -d[ok, 2])[:, None]
    return points, ok


@dataclass(frozen=True)
class FlowResult:
    valid: bool
    vx: float = 0.0        # m/s forward
    vy: float = 0.0        # m/s left
    yaw_rate: float = 0.0  # rad/s, positive = turning left
    num_inliers: int = 0


@dataclass
class FlowConfig:
    max_corners: int = 200
    quality_level: float = 0.01
    min_distance_px: int = 8
    lk_window_px: int = 21
    fb_max_error_px: float = 1.0
    min_depression_deg: float = 20.0      # ignore floor too close to the horizon
    shadow_box: tuple = (0.35, 0.80, 0.65, 1.0)  # x0, y0, x1, y1 as image fractions
    ransac_threshold_m: float = 0.01
    min_inliers: int = 20
    min_height_m: float = 0.10
    max_speed_mps: float = 2.0

    @classmethod
    def for_reduced(cls, reduce=1):
        """Settings for a picture decoded at 1/reduce size.

        The half-size picture keeps the same floor area in a quarter of the
        pixels, so corners may sit closer together and the back-track check
        tightens with the pixel size.
        """
        if reduce == 1:
            return cls()
        return cls(min_distance_px=4, lk_window_px=15, fb_max_error_px=0.5)


class FlowEstimator:
    def __init__(self, camera, config=None):
        self.camera = camera
        self.config = config or FlowConfig()
        self._mask = self._floor_mask()
        self._prev = None  # (gray, time, height, roll, pitch)

    def forget(self):
        """Drop the previous frame, so the next one starts a new pair."""
        self._prev = None

    def update(self, gray, time, height, roll=0.0, pitch=0.0):
        """Feed one grayscale frame; returns the velocity since the previous frame."""
        prev, self._prev = self._prev, (gray, time, height, roll, pitch)
        if prev is None:
            return FlowResult(False)

        prev_gray, prev_time, prev_height, prev_roll, prev_pitch = prev
        dt = time - prev_time
        cfg = self.config
        if dt <= 0 or min(height, prev_height) < cfg.min_height_m:
            return FlowResult(False)

        # Track floor features from the previous frame into this one
        p0, p1 = self._track(prev_gray, gray)
        if len(p0) < cfg.min_inliers:
            return FlowResult(False)

        # Same points, in metres on the floor, for each frame
        f0, ok0 = self._to_floor(p0, prev_height, prev_roll, prev_pitch)
        f1, ok1 = self._to_floor(p1, height, roll, pitch)
        ok = ok0 & ok1
        f0, f1 = f0[ok], f1[ok]
        if len(f0) < cfg.min_inliers:
            return FlowResult(False)

        # Rigid 2D shift of the floor between frames
        M, inliers = cv2.estimateAffinePartial2D(
            f0, f1, method=cv2.RANSAC, ransacReprojThreshold=cfg.ransac_threshold_m)
        n_in = int(inliers.sum()) if inliers is not None else 0
        if M is None or n_in < cfg.min_inliers:
            return FlowResult(False, num_inliers=n_in)

        # The floor moves opposite to the drone
        vx, vy = -M[0, 2] / dt, -M[1, 2] / dt
        yaw_rate = -np.arctan2(M[1, 0], M[0, 0]) / dt
        valid = np.hypot(vx, vy) <= cfg.max_speed_mps
        return FlowResult(bool(valid), float(vx), float(vy), float(yaw_rate), n_in)

    def _floor_mask(self):
        """Pixels that see floor clearly below the horizon (drone level), minus the drone's shadow."""
        cam, cfg = self.camera, self.config
        ys, xs = np.mgrid[0:cam.height, 0:cam.width]
        down = -(cam.rays(np.column_stack([xs.ravel(), ys.ravel()])) @ camera_to_level(cam.tilt).T)[:, 2]
        mask = (down > np.sin(np.deg2rad(cfg.min_depression_deg))).reshape(cam.height, cam.width)
        mask = mask.astype(np.uint8) * 255

        x0, y0, x1, y1 = cfg.shadow_box
        mask[int(y0 * cam.height):int(y1 * cam.height), int(x0 * cam.width):int(x1 * cam.width)] = 0
        return mask

    def _track(self, prev_gray, gray):
        """Corners in the previous frame and where they moved to, forward-backward checked."""
        cfg = self.config
        p0 = cv2.goodFeaturesToTrack(prev_gray, cfg.max_corners, cfg.quality_level,
                                     cfg.min_distance_px, mask=self._mask)
        if p0 is None:
            return np.empty((0, 2)), np.empty((0, 2))

        lk = {"winSize": (cfg.lk_window_px, cfg.lk_window_px), "maxLevel": 3}
        p1, st1, _ = cv2.calcOpticalFlowPyrLK(prev_gray, gray, p0, None, **lk)
        back, st2, _ = cv2.calcOpticalFlowPyrLK(gray, prev_gray, p1, None, **lk)
        fb_error = np.linalg.norm((p0 - back).reshape(-1, 2), axis=1)
        good = (st1.ravel() == 1) & (st2.ravel() == 1) & (fb_error < cfg.fb_max_error_px)
        return p0.reshape(-1, 2)[good], p1.reshape(-1, 2)[good]

    def _to_floor(self, pixels, height, roll, pitch):
        points, ok = intersect_floor(self.camera.rays(pixels), height, self.camera.tilt, roll, pitch)
        return points.astype(np.float32), ok
