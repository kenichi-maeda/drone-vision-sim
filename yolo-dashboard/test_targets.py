"""Offline checks of the flight-target picker in server.py (no drone, no model).

Run from the repo root:  python3 -m pytest yolo-dashboard/test_targets.py
It needs the page's Python packages (OpenCV, NumPy, PyTorch, Ultralytics, websocket-client).
"""

import importlib
import os
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))


@pytest.fixture
def server(monkeypatch):
    monkeypatch.setenv("DV_OBJECTS", "rubber duck,stop sign")
    monkeypatch.setenv("DV_TARGET", "rubber duck")
    monkeypatch.setenv("DV_STOP_H", "stop sign:90")
    monkeypatch.setenv("DV_ROBOT", "birdiedrone")
    monkeypatch.setenv("DV_MAX_FRAME_AGE_MS", "0")
    import server as module
    return importlib.reload(module)


def record(server, name, height, truncated=False):
    rel = {"truncated": truncated}
    return {"name": name, "height": height, "relative": rel}


def test_settings_come_from_the_environment(server):
    assert server.TOPIC == "/birdiedrone/camera_node/image/compressed"
    assert server.HEIGHT_TOPIC == "/birdiedrone/altitude_node/altitude"
    assert server.MAX_FRAME_AGE_MS == 0
    assert server.current_target() == "rubber duck"


def test_each_object_has_its_own_stopping_size(server):
    assert server.stop_h("rubber duck") == 64
    assert server.stop_h("stop sign") == 90
    assert server.stop_h("anything else") == server.STOP_H_DEFAULT
    assert server.min_h("stop sign") == 68  # three quarters of its stop size
    assert server.duck_flight_range(record(server, "stop sign", 60)) == "too far"
    assert server.duck_flight_range(record(server, "stop sign", 80)) == "in range"
    assert server.duck_flight_range(record(server, "stop sign", 95)) == "close"
    assert server.duck_flight_range(record(server, "rubber duck", 70)) == "close"
    assert server.duck_flight_range(record(server, "stop sign", 80, truncated=True)) == "at the edge"


def test_a_typed_name_the_detector_does_not_know_is_added(server):
    before = server.open_names_version
    assert server.canonical_target("Traffic Cone") == "traffic cone"
    assert "traffic cone" in server.OPEN_NAMES
    assert server.open_names_version == before + 1
    assert server.canonical_target("duckie") == "rubber duck"  # alias
    assert server.canonical_target("red") == "red"  # a color stays a color
    assert server.canonical_target("") == ""  # empty goes back to the default target
    assert server.canonical_target("<script>") is None


def test_the_lock_is_on_the_typed_target_only(server):
    import numpy as np

    frame = np.zeros((480, 640, 3), dtype=np.uint8)
    objects = [{"name": "stop sign", "conf": 0.9, "x": 10, "y": 10, "w": 40, "h": 40}]
    duck, held = server.duck_from_lock(frame, objects, [], "rubber duck")
    assert duck is None  # a stop sign is not the duck
    sign, held = server.duck_from_lock(frame, objects, [], "stop sign")
    assert sign["name"] == "stop sign" and not held
    sign, held = server.duck_from_lock(frame, [], [], "stop sign")
    assert sign["name"] == "stop sign" and held  # one missed detector frame holds the last box
    gone, _ = server.duck_from_lock(frame, [], [], "rubber duck")
    assert gone is None  # a lock on the old target never steers toward the new one
