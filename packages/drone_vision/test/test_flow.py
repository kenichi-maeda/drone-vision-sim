import cv2
import numpy as np
import pytest

from drone_vision.velocity_hold.camera_model import CameraModel
from drone_vision.velocity_hold.floor import camera_to_level, rays_from_normalized
from drone_vision.velocity_hold.flow import FlowEstimator

DT = 0.1
HEIGHT = 0.5
FLOOR_M = 8.0          # textured floor size
FLOOR_RES = 0.005      # m per texture pixel


@pytest.fixture(scope="module")
def camera():
    return CameraModel.front(tilt_deg=50.0)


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
    rays = rays_from_normalized(camera.undistort_normalized(np.column_stack([xs.ravel(), ys.ravel()])))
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
