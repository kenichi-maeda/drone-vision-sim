"""Where camera rays hit a flat floor, for a camera tilted down on a tilting drone."""

import numpy as np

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


def intersect_floor(rays, height, camera_tilt, roll=0.0, pitch=0.0,
                    min_depression=np.deg2rad(2.0)):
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


def bearing_and_distance(floor_point):
    """(bearing, distance) to a level-frame floor point; bearing positive to the left."""
    x, y = float(floor_point[0]), float(floor_point[1])
    return float(np.arctan2(y, x)), float(np.hypot(x, y))
