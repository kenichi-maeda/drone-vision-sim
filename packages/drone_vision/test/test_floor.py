import numpy as np
import pytest

from drone_vision.velocity_hold.floor import (
    bearing_and_distance,
    camera_to_level,
    intersect_floor,
    rays_from_normalized,
)

CENTER = rays_from_normalized(np.array([[0.0, 0.0]]))


def test_untilted_camera_looks_forward():
    forward = camera_to_level(0.0) @ np.array([0.0, 0.0, 1.0])
    np.testing.assert_allclose(forward, [1.0, 0.0, 0.0], atol=1e-12)


def test_image_right_is_body_right():
    right = camera_to_level(0.0) @ np.array([1.0, 0.0, 0.0])
    np.testing.assert_allclose(right, [0.0, -1.0, 0.0], atol=1e-12)  # FLU: right = -y


def test_center_ray_hits_floor_at_h_over_tan_tilt():
    points, ok = intersect_floor(CENTER, height=1.0, camera_tilt=np.deg2rad(60))
    assert ok[0]
    np.testing.assert_allclose(points[0], [1.0 / np.tan(np.deg2rad(60)), 0.0], atol=1e-9)


def test_distance_scales_with_height():
    p1, _ = intersect_floor(CENTER, 0.5, np.deg2rad(45))
    p2, _ = intersect_floor(CENTER, 1.0, np.deg2rad(45))
    np.testing.assert_allclose(p2, 2 * p1)


def test_body_pitch_adds_to_mount_tilt():
    a, _ = intersect_floor(CENTER, 1.0, np.deg2rad(30), pitch=np.deg2rad(30))
    b, _ = intersect_floor(CENTER, 1.0, np.deg2rad(60))
    np.testing.assert_allclose(a, b, atol=1e-9)


def test_rays_above_horizon_rejected():
    up = rays_from_normalized(np.array([[0.0, -5.0]]))  # far above the optical axis
    points, ok = intersect_floor(up, 1.0, np.deg2rad(20))
    assert not ok[0]
    assert np.isnan(points[0]).all()


def test_point_right_of_center_lands_right():
    ray = rays_from_normalized(np.array([[0.2, 0.0]]))
    points, ok = intersect_floor(ray, 1.0, np.deg2rad(60))
    assert ok[0] and points[0, 1] < 0.0  # FLU y left, so right is negative


def test_bearing_and_distance():
    bearing, distance = bearing_and_distance(np.array([1.0, 1.0]))
    assert bearing == pytest.approx(np.pi / 4)
    assert distance == pytest.approx(np.sqrt(2))


def test_rejects_nonpositive_height():
    with pytest.raises(ValueError):
        intersect_floor(CENTER, 0.0, 0.5)
