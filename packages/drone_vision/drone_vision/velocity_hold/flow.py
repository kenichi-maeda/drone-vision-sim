"""Horizontal velocity from the camera, by tracking the floor between frames."""

from dataclasses import dataclass

import cv2
import numpy as np

from drone_vision.velocity_hold.floor import camera_to_level, intersect_floor, rays_from_normalized


@dataclass(frozen=True)
class FlowResult:
    valid: bool
    vx: float = 0.0        # m/s forward
    vy: float = 0.0        # m/s left
    yaw_rate: float = 0.0  # rad/s, positive = turning left
    num_tracked: int = 0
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


class FlowEstimator:
    def __init__(self, camera, config=None):
        self.camera = camera
        self.config = config or FlowConfig()
        self._rays = self._pixel_rays()
        self._prev = None  # (gray, time, height, roll, pitch)

    def reset(self):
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
        p0, p1 = self._track(prev_gray, gray, self._floor_mask(prev_roll, prev_pitch))
        if len(p0) < cfg.min_inliers:
            return FlowResult(False, num_tracked=len(p0))

        # Same points, in metres on the floor, for each frame
        f0, ok0 = self._to_floor(p0, prev_height, prev_roll, prev_pitch)
        f1, ok1 = self._to_floor(p1, height, roll, pitch)
        ok = ok0 & ok1
        f0, f1 = f0[ok], f1[ok]
        if len(f0) < cfg.min_inliers:
            return FlowResult(False, num_tracked=len(p0))

        # Rigid 2D shift of the floor between frames
        M, inliers = cv2.estimateAffinePartial2D(
            f0, f1, method=cv2.RANSAC, ransacReprojThreshold=cfg.ransac_threshold_m)
        n_in = int(inliers.sum()) if inliers is not None else 0
        if M is None or n_in < cfg.min_inliers:
            return FlowResult(False, num_tracked=len(p0), num_inliers=n_in)

        # The floor moves opposite to the drone
        vx, vy = -M[0, 2] / dt, -M[1, 2] / dt
        yaw_rate = -np.arctan2(M[1, 0], M[0, 0]) / dt
        valid = np.hypot(vx, vy) <= cfg.max_speed_mps
        return FlowResult(bool(valid), float(vx), float(vy), float(yaw_rate), len(p0), n_in)

    def _pixel_rays(self):
        """Camera-frame ray for every pixel, on a 4x coarser grid (used for masking)."""
        cam = self.camera
        xs, ys = np.meshgrid(np.arange(0, cam.width, 4) + 2.0, np.arange(0, cam.height, 4) + 2.0)
        pixels = np.column_stack([xs.ravel(), ys.ravel()])
        rays = rays_from_normalized(cam.undistort_normalized(pixels))
        return rays.reshape(xs.shape + (3,))

    def _floor_mask(self, roll, pitch):
        """Pixels that see floor clearly below the horizon, minus the drone's shadow."""
        cam, cfg = self.camera, self.config
        down = -(self._rays @ camera_to_level(cam.tilt, roll, pitch).T)[..., 2]
        coarse = (down > np.sin(np.deg2rad(cfg.min_depression_deg))).astype(np.uint8) * 255
        mask = cv2.resize(coarse, (cam.width, cam.height), interpolation=cv2.INTER_NEAREST)

        x0, y0, x1, y1 = cfg.shadow_box
        mask[int(y0 * cam.height):int(y1 * cam.height), int(x0 * cam.width):int(x1 * cam.width)] = 0
        return mask

    def _track(self, prev_gray, gray, mask):
        """Corners in the previous frame and where they moved to, forward-backward checked."""
        cfg = self.config
        p0 = cv2.goodFeaturesToTrack(prev_gray, cfg.max_corners, cfg.quality_level,
                                     cfg.min_distance_px, mask=mask)
        if p0 is None:
            return np.empty((0, 2)), np.empty((0, 2))

        lk = dict(winSize=(cfg.lk_window_px, cfg.lk_window_px), maxLevel=3)
        p1, st1, _ = cv2.calcOpticalFlowPyrLK(prev_gray, gray, p0, None, **lk)
        back, st2, _ = cv2.calcOpticalFlowPyrLK(gray, prev_gray, p1, None, **lk)
        fb_error = np.linalg.norm((p0 - back).reshape(-1, 2), axis=1)
        good = (st1.ravel() == 1) & (st2.ravel() == 1) & (fb_error < cfg.fb_max_error_px)
        return p0.reshape(-1, 2)[good], p1.reshape(-1, 2)[good]

    def _to_floor(self, pixels, height, roll, pitch):
        rays = rays_from_normalized(self.camera.undistort_normalized(pixels))
        points, ok = intersect_floor(rays, height, self.camera.tilt, roll, pitch)
        return points.astype(np.float32), ok
