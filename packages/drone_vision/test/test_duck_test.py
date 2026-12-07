"""Duck mission against the birdie model with a fake detector (a duck at a fixed spot on the floor)."""

from math import atan2, degrees, hypot

import fake_ros

fake_ros.install()
from drone_vision.velocity_hold.duck_test import DuckTest

TRIM = (0.012, -0.008)


def fly(tmp_path, duck_xy=(0.0, 1.0), argv=(), seconds=90, **detector):
    cam = fake_ros.flow_camera()
    duck = fake_ros.duck_detector(duck_xy, **detector) if duck_xy is not None else (lambda d, t: None)
    seen = []

    def feed(drone, t):
        cam(drone, t)
        duck(drone, t)
        seen.append((drone.node.task, drone.node.freeze_i, drone.node.v_des))

    d = fake_ros.Drone(DuckTest, argv, tmp_path, trim=TRIM)
    d.run(camera=feed, seconds=seconds)
    d.trace = seen
    return d


def tasks(drone):
    out = []
    for task, _, _ in drone.trace:
        if not out or out[-1] != task:
            out.append(task)
    return out


def test_finds_faces_and_creeps_the_set_distance(tmp_path):
    start = (0.0, 1.2)                                 # 1.2 m to the left
    d = fly(tmp_path, duck_xy=start)
    assert tasks(d)[:5] == ["settle", "search", "center", "approach", "stop"]
    assert d.phases[-1] == "done" and d.logged("crept") and d.logged("set distance")
    bearing = degrees(atan2(start[1] - d.y, start[0] - d.x))
    assert abs(degrees(d.yaw) - bearing) < 10          # facing the duck at the end
    assert 0.2 < 1.2 - hypot(start[0] - d.x, start[1] - d.y) < 0.45   # got about 0.3 m closer


def test_stops_on_close_before_the_set_distance(tmp_path):
    d = fly(tmp_path, duck_xy=(0.0, 0.55), close_m=0.4)
    assert d.logged("duck is close")
    assert not d.logged("set distance")


def test_ignore_close_uses_the_distance(tmp_path):
    d = fly(tmp_path, duck_xy=(0.0, 0.9), close_m=0.75, argv=["--ignore-close"])
    assert d.logged("set distance") and not d.logged("duck is close")


def test_no_duck_means_a_full_circle_then_down(tmp_path):
    d = fly(tmp_path, duck_xy=None, seconds=80)
    assert d.logged("full circle and no duck")
    assert "approach" not in tasks(d)
    assert d.phases[-1] == "done"


def test_losing_the_duck_during_the_approach_stops(tmp_path):
    probe = fly(tmp_path, duck_xy=(0.0, 1.2))
    start = next(i for i, (task, _, _) in enumerate(probe.trace) if task == "approach") * probe.dt
    d = fly(tmp_path, duck_xy=(0.0, 1.2), off_from=start + 1.0)
    assert d.logged("lost for 1 s during the approach")


def test_creeps_forward_only_while_approaching(tmp_path):
    d = fly(tmp_path, duck_xy=(0.0, 1.2))
    prev = None
    for task, _, v_des in d.trace:   # the speed is set one tick after a task change, so skip that tick
        if task == "approach" and prev == "approach":
            assert v_des == (0.05, 0.0)
        elif task != "approach" and prev != "approach":
            assert v_des == (0.0, 0.0)
        prev = task


def test_integral_frozen_only_while_turning(tmp_path):
    d = fly(tmp_path, duck_xy=(0.0, 1.2))
    for task, frozen, _ in d.trace:
        if task in ("search", "center"):
            assert frozen
        elif task in ("approach", "stop"):
            assert not frozen


def test_monitor_prints_detections_and_never_commands(tmp_path):
    d = fly(tmp_path, duck_xy=(1.0, 0.0), argv=["--monitor"], seconds=8)
    assert d.setpoints == []
