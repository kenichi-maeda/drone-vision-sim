"""Duck mission against the birdie model with a fake detector (a duck at a fixed spot on the floor)."""

from math import atan2, degrees, hypot

import fake_ros

fake_ros.install()
from drone_vision.velocity_hold.duck_test import DuckTest

TRIM = (0.012, -0.008)


def fly(tmp_path, duck_xy=(0.0, 1.0), argv=(), seconds=90, **detector):
    cam = fake_ros.flow_camera()
    duck = fake_ros.duck_detector(duck_xy, **detector) if duck_xy is not None else (lambda d, t: None)
    seen, yaw_cmds = [], []

    def feed(drone, t):
        cam(drone, t)
        duck(drone, t)
        seen.append((drone.node.task, drone.node.freeze_i, drone.node.v_des))
        yaw_cmds.append(drone.node.hold_yaw)

    d = fake_ros.Drone(DuckTest, argv, tmp_path, trim=TRIM)
    d.run(camera=feed, seconds=seconds)
    d.trace = seen
    d.yaw_trace = yaw_cmds
    return d


def tasks_per_tick(drone):
    return [task for task, _, _ in drone.trace]


def tasks(drone):
    out = []
    for task, _, _ in drone.trace:
        if not out or out[-1] != task:
            out.append(task)
    return out


def test_finds_faces_and_creeps_the_set_distance(tmp_path):
    start = (0.0, 1.2)                                 # 1.2 m to the left
    d = fly(tmp_path, duck_xy=start)
    assert tasks(d)[:6] == ["settle", "search", "center", "steady", "approach", "stop"]
    assert d.phases[-1] == "done" and d.logged("crept") and d.logged("set distance")
    bearing = degrees(atan2(start[1] - d.y, start[0] - d.x))
    assert abs(degrees(d.yaw) - bearing) < 16          # roughly facing it: creeping starts within --center-tol (~11 deg here)
    assert 0.5 < 1.2 - hypot(start[0] - d.x, start[1] - d.y) < 0.8    # got about 2 ft (0.61 m) closer


def test_stops_on_close_before_the_set_distance(tmp_path):
    d = fly(tmp_path, duck_xy=(0.0, 0.55), close_m=0.4)
    assert d.logged("duck is close")
    assert not d.logged("set distance")


def test_ignore_close_uses_the_distance(tmp_path):
    d = fly(tmp_path, duck_xy=(0.0, 1.2), close_m=0.9, argv=["--ignore-close"])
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
            assert v_des == (0.08, 0.0)
        elif task != "approach" and prev != "approach":
            assert v_des == (0.0, 0.0)
        prev = task


def test_integral_frozen_while_turning_and_at_the_duck(tmp_path):
    d = fly(tmp_path, duck_xy=(0.0, 1.2))
    for task, frozen, _ in d.trace[1:]:
        assert frozen == (task in ("search", "center", "stop"))


def test_no_turning_while_creeping(tmp_path):
    d = fly(tmp_path, duck_xy=(0.0, 1.2))
    yaws = [y for task, y in zip(tasks_per_tick(d), d.yaw_trace) if task == "approach"]
    assert max(yaws) - min(yaws) < 0.01         # rad: the held heading did not change


def test_monitor_prints_detections_and_never_commands(tmp_path):
    d = fly(tmp_path, duck_xy=(1.0, 0.0), argv=["--monitor"], seconds=8)
    assert d.setpoints == []


def test_close_box_stops_at_the_set_box_size(tmp_path):
    # fake detector: box = 0.08 / distance, so 18% is about 0.44 m from the duck
    d = fly(tmp_path, duck_xy=(0.0, 0.8), close_m=0.0)       # the page never says "close"
    assert d.logged("duck is close (box 18% tall)")
    assert 0.35 < hypot(-d.x, 0.8 - d.y) < 0.55


def test_close_box_zero_uses_the_pages_close(tmp_path):
    d = fly(tmp_path, duck_xy=(0.0, 0.8), close_m=0.6, argv=["--close-box", "0"])
    assert d.logged("duck is close")
    assert hypot(-d.x, 0.8 - d.y) > 0.5                      # stopped earlier, at the page's own close


def test_one_big_box_does_not_stop_it(tmp_path):
    spike = {"done": False}
    duck = fake_ros.duck_detector((0.0, 1.2), close_m=0.0)
    cam = fake_ros.flow_camera()

    def feed(drone, t):
        cam(drone, t)
        node = drone.node
        if node.task == "approach" and not spike["done"]:
            spike["done"] = True       # a single oversized box, like a frame where YOLO jumps
            node.on_duck(fake_ros.Fields(data=[32.0, 0.9, 0.5, 0.6, 0.0, 0.2, 0.3, 0.4, 1.0]))
        else:
            duck(drone, t)

    d = fake_ros.Drone(DuckTest, [], tmp_path, trim=TRIM).run(camera=feed, seconds=90)
    assert d.logged("set distance") and not d.logged("duck is close")


def test_page_close_with_a_small_box_still_approaches(tmp_path):
    # the page says close (code 3) from 1.5 m, but the box is under 18%: it should still creep (2026-12-07 bug)
    d = fly(tmp_path, duck_xy=(0.0, 1.2), close_m=1.5)
    assert tasks(d)[:5] == ["settle", "search", "center", "steady", "approach"]


def test_gives_up_centering_after_the_time_limit(tmp_path):
    def feed(drone, t):
        cam(drone, t)
        if t > 5:                                    # a duck that never comes to the middle
            drone.node.on_duck(fake_ros.Fields(data=[32.0, 0.9, 0.8, 0.6, 0.6, 0.2, 0.08, 0.10, 1.0]))

    cam = fake_ros.flow_camera()
    d = fake_ros.Drone(DuckTest, ["--center-max", "6"], tmp_path, trim=TRIM)
    d.run(camera=feed, seconds=60)
    assert d.logged("could not center the duck in 6 s")
    assert d.phases[-1] == "done"
