import cv2
import numpy as np
import pytest
from drone_vision.velocity_hold.flow import (
    CameraModel,
    FlowConfig,
    FlowEstimator,
    camera_to_level,
    intersect_floor,
    rays_from_normalized,
)


@pytest.fixture(scope="module")
def camera():
    return CameraModel.front(tilt_deg=50.0)


def test_principal_point_looks_straight_ahead(camera):
    ray = camera.rays([[camera.K[0, 2], camera.K[1, 2]]])
    np.testing.assert_allclose(ray, [[0.0, 0.0, 1.0]], atol=1e-9)


def test_points_right_of_center_stay_right(camera):
    ray = camera.rays([[400.0, camera.K[1, 2]]])
    assert ray[0, 0] > 0.0 and ray[0, 1] == pytest.approx(0.0, abs=1e-9)


def test_empty_input():
    assert CameraModel.front().rays(np.empty((0, 2))).shape == (0, 3)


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


def test_rejects_nonpositive_height():
    with pytest.raises(ValueError):
        intersect_floor(CENTER, 0.0, 0.5)


DT = 0.1
HEIGHT = 0.5
FLOOR_M = 8.0          # textured floor size
FLOOR_RES = 0.005      # m per texture pixel


def speckle_floor(rng, size):
    """Random speckle, like carpet."""
    noise = cv2.GaussianBlur(rng.random((size, size)).astype(np.float32), (0, 0), 3)
    return cv2.normalize(noise, None, 0, 255, cv2.NORM_MINMAX).astype(np.uint8)


def scribble_floor(rng, size):
    """Dark curvy pen strokes on a light floor, like the real flying space."""
    tex = np.full((size, size), 230, np.uint8)
    for _ in range(800):
        point = rng.uniform(0, size, 2)
        heading = rng.uniform(0, 2 * np.pi)
        stroke = [point.copy()]
        for _ in range(25):
            heading += rng.normal(0, 0.35)
            point += 6 * np.array([np.cos(heading), np.sin(heading)])
            stroke.append(point.copy())
        cv2.polylines(tex, [np.int32(stroke)], False, int(rng.integers(20, 90)),
                      int(rng.integers(2, 4)), cv2.LINE_AA)
    return tex


@pytest.fixture(scope="module", params=["speckle", "scribble"])
def floor(request):
    rng = np.random.default_rng(0)
    size = int(FLOOR_M / FLOOR_RES)
    make = speckle_floor if request.param == "speckle" else scribble_floor
    return make(rng, size)


@pytest.fixture(scope="module")
def pixel_rays(camera):
    xs, ys = np.meshgrid(np.arange(camera.width) + 0.5, np.arange(camera.height) + 0.5)
    rays = camera.rays(np.column_stack([xs.ravel(), ys.ravel()]))
    return rays


def render(camera, floor, rays, x=0.0, y=0.0, yaw=0.0, height=HEIGHT, roll=0.0, pitch=0.0):
    """Camera image for a drone at (x, y, yaw), looking at the textured floor."""
    d = rays @ camera_to_level(camera.tilt, roll, pitch).T
    hits = d[:, 2] < -1e-6
    scale = np.where(hits, height / -np.minimum(d[:, 2], -1e-6), 0.0)
    fwd, left = d[:, 0] * scale, d[:, 1] * scale

    # Drone frame -> world frame, then world metres -> texture pixels
    wx = x + np.cos(yaw) * fwd - np.sin(yaw) * left
    wy = y + np.sin(yaw) * fwd + np.cos(yaw) * left
    u = (wx + FLOOR_M / 2) / FLOOR_RES
    v = (wy + FLOOR_M / 2) / FLOOR_RES
    u[~hits], v[~hits] = -1, -1  # sky

    shape = (camera.height, camera.width)
    return cv2.remap(floor, u.reshape(shape).astype(np.float32), v.reshape(shape).astype(np.float32),
                     cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=255)


def run(camera, floor, rays, start, end, **attitude):
    est = FlowEstimator(camera)
    assert not est.update(render(camera, floor, rays, **start, **attitude), 0.0, HEIGHT, **attitude).valid
    return est.update(render(camera, floor, rays, **end, **attitude), DT, HEIGHT, **attitude)


def test_hovering_still(camera, floor, pixel_rays):
    r = run(camera, floor, pixel_rays, {}, {})
    assert r.valid
    assert abs(r.vx) < 0.02 and abs(r.vy) < 0.02


def test_moving_forward(camera, floor, pixel_rays):
    r = run(camera, floor, pixel_rays, {}, {"x": 0.04})
    assert r.valid
    assert r.vx == pytest.approx(0.4, rel=0.1) and abs(r.vy) < 0.04


def test_moving_left(camera, floor, pixel_rays):
    r = run(camera, floor, pixel_rays, {}, {"y": 0.03})
    assert r.valid
    assert r.vy == pytest.approx(0.3, rel=0.1) and abs(r.vx) < 0.04


def test_turning_left(camera, floor, pixel_rays):
    r = run(camera, floor, pixel_rays, {}, {"yaw": np.deg2rad(3)})
    assert r.valid
    assert r.yaw_rate == pytest.approx(np.deg2rad(3) / DT, rel=0.2)
    assert abs(r.vx) < 0.05 and abs(r.vy) < 0.05


def test_tilted_drone_moving_forward(camera, floor, pixel_rays):
    r = run(camera, floor, pixel_rays, {}, {"x": 0.04}, roll=np.deg2rad(3), pitch=np.deg2rad(5))
    assert r.valid
    assert r.vx == pytest.approx(0.4, rel=0.1) and abs(r.vy) < 0.04


def test_invalid_when_too_low(camera, floor, pixel_rays):
    est = FlowEstimator(camera)
    img = render(camera, floor, pixel_rays)
    est.update(img, 0.0, 0.05)
    assert not est.update(img, DT, 0.05).valid


def test_invalid_on_blank_floor(camera):
    est = FlowEstimator(camera)
    blank = np.full((camera.height, camera.width), 128, np.uint8)
    est.update(blank, 0.0, HEIGHT)
    assert not est.update(blank, DT, HEIGHT).valid


# birdie measures flow on the half-size picture, at 0.30 m and about 15 frames a second.
BIRDIE_HEIGHT = 0.30
BIRDIE_DT = 1.0 / 15.0


def run_half(camera, floor, rays, end, start=None):
    """The same flight seen through the half-size picture with birdie's settings."""
    half = CameraModel.front(50.0, camera.width // 2, camera.height // 2)
    est = FlowEstimator(half, FlowConfig.for_reduced(2))

    def picture(pose):
        full = render(camera, floor, rays, height=BIRDIE_HEIGHT, **pose)
        return cv2.resize(full, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)

    assert not est.update(picture(start or {}), 0.0, BIRDIE_HEIGHT).valid
    return est, est.update(picture(end), BIRDIE_DT, BIRDIE_HEIGHT)


def test_half_size_hovering_still(camera, floor, pixel_rays):
    _, r = run_half(camera, floor, pixel_rays, {})
    assert r.valid and r.num_inliers >= 40
    assert abs(r.vx) < 0.02 and abs(r.vy) < 0.02


def test_half_size_measures_the_approach_speed(camera, floor, pixel_rays):
    _, r = run_half(camera, floor, pixel_rays, {"x": 0.15 * BIRDIE_DT})
    assert r.valid
    assert r.vx == pytest.approx(0.15, abs=0.02) and abs(r.vy) < 0.02


def test_half_size_measures_a_slide_to_the_left(camera, floor, pixel_rays):
    _, r = run_half(camera, floor, pixel_rays, {"y": 0.30 * BIRDIE_DT})
    assert r.valid
    assert r.vy == pytest.approx(0.30, abs=0.03) and abs(r.vx) < 0.03


def test_half_size_follows_the_search_turn(camera, floor, pixel_rays):
    _, r = run_half(camera, floor, pixel_rays, {"yaw": 0.45 * BIRDIE_DT})
    assert r.valid
    assert r.yaw_rate == pytest.approx(0.45, rel=0.2)
    assert abs(r.vx) < 0.03 and abs(r.vy) < 0.03


def test_forget_starts_a_new_pair(camera, floor, pixel_rays):
    est, r = run_half(camera, floor, pixel_rays, {"x": 0.01})
    assert r.valid
    est.forget()
    img = cv2.resize(render(camera, floor, pixel_rays, height=BIRDIE_HEIGHT), None, fx=0.5, fy=0.5)
    assert not est.update(img, 2 * BIRDIE_DT, BIRDIE_HEIGHT).valid
    assert est.update(img, 3 * BIRDIE_DT, BIRDIE_HEIGHT).valid
