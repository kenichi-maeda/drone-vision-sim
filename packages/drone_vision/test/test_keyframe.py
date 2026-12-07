"""Keyframe tracker on synthetic fisheye frames of a textured floor (renderer from test_flow.py).

Camera as on birdie: tilted 60 deg, half-size picture. Each test moves a virtual drone over the
floor and checks the position the tracker reports against the true one.
"""

import numpy as np
import pytest
from test_flow import render, scribble_floor, speckle_floor

from drone_vision.velocity_hold.flow import CameraModel, FlowConfig
from drone_vision.velocity_hold.keyframe import KeyframeTracker

HEIGHT = 0.25
FLOOR_PX = int(8.0 / 0.005)   # same floor size and resolution as test_flow


@pytest.fixture(scope="module")
def camera():
    return CameraModel.front(60.0, 240, 320)


@pytest.fixture(scope="module")
def rays(camera):
    xs, ys = np.meshgrid(np.arange(camera.width) + 0.5, np.arange(camera.height) + 0.5)
    return camera.rays(np.column_stack([xs.ravel(), ys.ravel()]))


@pytest.fixture(scope="module", params=["speckle", "scribble"])
def floor(request):
    rng = np.random.default_rng(1)
    return (speckle_floor if request.param == "speckle" else scribble_floor)(rng, FLOOR_PX)


def fly_path(camera, floor, rays, path, dt=0.1):
    """Feed one frame per (x, y, yaw) pose; returns the tracker and its last result."""
    tracker = KeyframeTracker(camera, FlowConfig.for_reduced(2))
    result = None
    for i, (x, y, yaw) in enumerate(path):
        img = render(camera, floor, rays, x=x, y=y, yaw=yaw, height=HEIGHT)
        result = tracker.update(img, i * dt, HEIGHT)
    return tracker, result


def steps(start, end, n):
    return [tuple(start[k] + (end[k] - start[k]) * i / n for k in range(3)) for i in range(n + 1)]


def test_reads_a_forward_move(camera, floor, rays):
    _, r = fly_path(camera, floor, rays, steps((0, 0, 0), (0.10, 0, 0), 5))
    assert r.valid
    assert r.x == pytest.approx(0.10, abs=0.01) and abs(r.y) < 0.01


def test_reads_a_move_to_the_left(camera, floor, rays):
    _, r = fly_path(camera, floor, rays, steps((0, 0, 0), (0, 0.10, 0), 5))
    assert r.valid
    assert r.y == pytest.approx(0.10, abs=0.01) and abs(r.x) < 0.01


def test_reads_a_turn(camera, floor, rays):
    _, r = fly_path(camera, floor, rays, steps((0, 0, 0), (0, 0, np.deg2rad(20)), 5))
    assert r.valid
    assert np.rad2deg(r.yaw) == pytest.approx(20, abs=1.5)
    assert np.hypot(r.x, r.y) < 0.02


def test_jitter_around_the_spot_does_not_drift(camera, floor, rays):
    rng = np.random.default_rng(2)
    path = [(0, 0, 0)] + [(*rng.uniform(-0.03, 0.03, 2), rng.uniform(-0.03, 0.03)) for _ in range(60)] + [(0, 0, 0)]
    _, r = fly_path(camera, floor, rays, path)
    assert r.valid
    assert np.hypot(r.x, r.y) < 0.01     # back at the spot reads ~0 after 60 frames of wobble
    assert abs(np.rad2deg(r.yaw)) < 1.0


def test_wander_away_and_back(camera, floor, rays):
    path = steps((0, 0, 0), (0.25, 0.10, 0), 25) + steps((0.25, 0.10, 0), (0, 0, 0), 25)[1:]
    _, r = fly_path(camera, floor, rays, path)
    assert r.valid
    assert np.hypot(r.x, r.y) < 0.02


def test_takes_new_references_on_a_long_move(camera, floor, rays):
    tracker, r = fly_path(camera, floor, rays, steps((0, 0, 0), (0.6, 0, 0), 30))
    assert tracker.rekeys >= 1
    assert r.valid
    assert r.x == pytest.approx(0.6, rel=0.08)


def test_velocity_matches_a_steady_drift(camera, floor, rays):
    _, r = fly_path(camera, floor, rays, steps((0, 0, 0), (0.12, 0, 0), 6))   # 0.02 m per 0.1 s
    assert r.vel_valid
    assert r.vx == pytest.approx(0.2, rel=0.15) and abs(r.vy) < 0.04


def test_too_low_is_invalid(camera, floor, rays):
    tracker = KeyframeTracker(camera, FlowConfig.for_reduced(2))
    img = render(camera, floor, rays, height=0.05)
    assert not tracker.update(img, 0.0, 0.05).valid
