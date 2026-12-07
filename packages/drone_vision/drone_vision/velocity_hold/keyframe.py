"""Position from the camera by comparing each frame with a saved reference frame (a keyframe).

The flow in flow.py compares each frame with the one before and adds the steps up, so its errors
pile up. This compares each frame directly with a reference, so a drone hovering near the
reference gets its offset without that build-up. When too few reference points are left in view
(a big move or turn) it takes a new reference, carrying the position over: errors only add up at
those switches. Built only from flow.py's pieces; flow.py itself is unchanged.
"""

from dataclasses import dataclass, replace
from math import atan2, cos, hypot, sin

import cv2
import numpy as np

from drone_vision.velocity_hold.flow import FlowConfig, FlowEstimator, intersect_floor


@dataclass(frozen=True)
class KeyframeResult:
    valid: bool               # position and heading measured this frame
    x: float = 0.0            # m forward of the lock spot, in the heading at the first reference
    y: float = 0.0            # m left of the lock spot
    yaw: float = 0.0          # rad turned left since the first reference
    vel_valid: bool = False   # velocity below is from two measured frames
    vx: float = 0.0           # m/s forward, in the drone's current heading (like FlowResult)
    vy: float = 0.0           # m/s left
    yaw_rate: float = 0.0     # rad/s
    num_inliers: int = 0
    rekeyed: bool = False     # a new reference was taken on this frame


class KeyframeTracker:
    """Pose of the drone relative to where the first reference frame was taken."""

    def __init__(self, camera, config=None, min_fraction=0.4, min_points=30):
        self.camera = camera
        self.config = config or FlowConfig()
        self.min_fraction = min_fraction    # new reference when fewer than this share of points remain...
        self.min_points = min_points        # ...or fewer than this many
        self._mask = FlowEstimator(camera, self.config)._mask  # same floor mask as the flow
        self._key = None        # (gray, reference pixels, their floor points) of the current reference
        self._guess = None      # where the reference points were last seen, to help the tracking
        self._key_pose = (0.0, 0.0, 0.0)   # pose at which the current reference was taken
        self._last = None       # (time, x, y, yaw) of the last measured pose, for the velocity
        self.rekeys = 0

    def reset(self):
        """Forget everything: the next frame becomes the new lock spot."""
        self.__init__(self.camera, self.config, self.min_fraction, self.min_points)

    def update(self, gray, time, height, roll=0.0, pitch=0.0):
        """Feed one grayscale frame; returns the pose relative to the lock spot."""
        if height < self.config.min_height_m:
            return KeyframeResult(False)
        if self._key is None:
            pose = self._last[1:] if self._last else (0.0, 0.0, 0.0)
            return self._new_reference(gray, height, roll, pitch, pose, time, rekeyed=self._last is not None)

        key_gray, key_px, key_floor = self._key
        cur_px, keep = self._track(key_gray, gray, key_px)
        cur_floor, ok = self._to_floor(cur_px, height, roll, pitch)
        keep &= ok
        n = int(keep.sum())
        if n < self.config.min_inliers:
            return self._lost(gray, height, roll, pitch, time)

        # Rigid fit: reference floor points -> where they are now, in the drone's level frame
        M, inliers = cv2.estimateAffinePartial2D(
            key_floor[keep], cur_floor[keep], method=cv2.RANSAC,
            ransacReprojThreshold=self.config.ransac_threshold_m)
        n_in = int(inliers.sum()) if inliers is not None else 0
        if M is None or n_in < self.config.min_inliers:
            return self._lost(gray, height, roll, pitch, time)

        # The floor moves opposite to the drone: undo the fit to get the drone's move since the reference
        dyaw = -atan2(M[1, 0], M[0, 0])
        c, s = cos(dyaw), sin(dyaw)
        tx = c * -M[0, 2] - s * -M[1, 2]
        ty = s * -M[0, 2] + c * -M[1, 2]
        kx, ky, kyaw = self._key_pose
        x = kx + cos(kyaw) * tx - sin(kyaw) * ty
        y = ky + sin(kyaw) * tx + cos(kyaw) * ty
        yaw = kyaw + dyaw

        self._guess = np.where(keep[:, None], cur_px, self._guess)  # lost points keep their last good spot
        result = self._result(time, x, y, yaw, n_in)
        if n_in < max(self.min_points, self.min_fraction * len(key_px)):  # reference leaving the view
            self._new_reference(gray, height, roll, pitch, (x, y, yaw), time, rekeyed=True)
            return replace(result, rekeyed=True)
        return result

    # --- helpers -----------------------------------------------------------------

    def _result(self, time, x, y, yaw, n_in):
        """Pose plus the velocity since the last measured pose, turned into the current heading."""
        vel = (False, 0.0, 0.0, 0.0)
        if self._last is not None and time > self._last[0]:
            lt, lx, ly, lyaw = self._last
            dt = time - lt
            wx, wy = (x - lx) / dt, (y - ly) / dt
            vx, vy = cos(yaw) * wx + sin(yaw) * wy, -sin(yaw) * wx + cos(yaw) * wy
            vel = (hypot(vx, vy) <= self.config.max_speed_mps, vx, vy, (yaw - lyaw) / dt)
        self._last = (time, x, y, yaw)
        return KeyframeResult(True, x, y, yaw, *vel, n_in)

    def _new_reference(self, gray, height, roll, pitch, pose, time, rekeyed):
        px = cv2.goodFeaturesToTrack(gray, self.config.max_corners, self.config.quality_level,
                                     self.config.min_distance_px, mask=self._mask)
        if px is None:
            self._key = None
            return KeyframeResult(False)
        px = px.reshape(-1, 2)
        floor, ok = self._to_floor(px, height, roll, pitch)
        if ok.sum() < self.config.min_inliers:
            self._key = None
            return KeyframeResult(False)
        self._key = (gray, px[ok], floor[ok])
        self._guess = px[ok].copy()
        self._key_pose = pose
        if rekeyed:
            self.rekeys += 1
        if self._last is None:
            self._last = (time, *pose)
        return KeyframeResult(True, *pose, num_inliers=int(ok.sum()), rekeyed=rekeyed)

    def _lost(self, gray, height, roll, pitch, time):
        """Too few reference points matched: start a new reference from the last known pose."""
        pose = self._last[1:] if self._last else (0.0, 0.0, 0.0)
        result = self._new_reference(gray, height, roll, pitch, pose, time, rekeyed=True)
        return KeyframeResult(False, *pose, rekeyed=result.rekeyed)

    def _track(self, key_gray, gray, key_px):
        """Where the reference corners are in this frame, forward-backward checked."""
        cfg = self.config
        lk = {"winSize": (cfg.lk_window_px, cfg.lk_window_px), "maxLevel": 3}
        p0 = key_px.reshape(-1, 1, 2).astype(np.float32)
        guess = self._guess.reshape(-1, 1, 2).astype(np.float32)
        p1, st1, _ = cv2.calcOpticalFlowPyrLK(key_gray, gray, p0, guess.copy(),
                                              flags=cv2.OPTFLOW_USE_INITIAL_FLOW, **lk)
        back, st2, _ = cv2.calcOpticalFlowPyrLK(gray, key_gray, p1, p0.copy(),
                                                flags=cv2.OPTFLOW_USE_INITIAL_FLOW, **lk)
        fb_error = np.linalg.norm((p0 - back).reshape(-1, 2), axis=1)
        good = (st1.ravel() == 1) & (st2.ravel() == 1) & (fb_error < cfg.fb_max_error_px)
        return p1.reshape(-1, 2), good

    def _to_floor(self, pixels, height, roll, pitch):
        points, ok = intersect_floor(self.camera.rays(pixels), height, self.camera.tilt, roll, pitch)
        return points.astype(np.float32), ok
