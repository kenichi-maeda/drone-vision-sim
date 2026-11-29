import numpy as np
import pytest

from drone_vision.velocity_hold.camera_model import CameraModel


@pytest.fixture
def camera():
    return CameraModel.front(tilt_deg=50.0)


def test_tilt_in_radians(camera):
    assert camera.tilt == pytest.approx(np.deg2rad(50.0))


def test_principal_point_undistorts_to_zero(camera):
    n = camera.undistort_normalized([[camera.K[0, 2], camera.K[1, 2]]])
    np.testing.assert_allclose(n, [[0.0, 0.0]], atol=1e-9)


def test_points_right_of_center_stay_right(camera):
    n = camera.undistort_normalized([[400.0, camera.K[1, 2]]])
    assert n[0, 0] > 0.0 and n[0, 1] == pytest.approx(0.0, abs=1e-9)


def test_empty_input():
    assert CameraModel.front().undistort_normalized(np.empty((0, 2))).shape == (0, 2)
