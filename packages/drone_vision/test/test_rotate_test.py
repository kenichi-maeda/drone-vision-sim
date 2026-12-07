"""Turn test against the birdie model: one slow 360 during the hover, with velocity hold on."""

import re
from itertools import pairwise
from math import degrees, pi

import fake_ros

fake_ros.install()
from drone_vision.velocity_hold.rotate_test import RotateTest

TRIM = (0.012, -0.008)


def fly(tmp_path, argv=(), trim=TRIM, **kwargs):
    d = fake_ros.Drone(RotateTest, argv, tmp_path, trim=trim)
    return d.run(camera=fake_ros.flow_camera(), seconds=60, **kwargs)


def logged_turn(drone):
    """(commanded, IMU, flow) degrees from the 'turn done' line."""
    line = next(line for line in drone.node.fake_log if "turn done" in line)
    return [float(x) for x in re.findall(r"(-?\d+) deg", line)]


def test_turns_once_and_lands(tmp_path):
    d = fly(tmp_path)
    assert d.phases[-1] == "done"
    assert {"climb", "hover", "down", "land"} <= set(d.phases)
    assert abs(degrees(d.yaw) - 360) < 5          # the model really turned one full circle


def test_reports_the_measured_turn(tmp_path):
    commanded, imu, flow = logged_turn(fly(tmp_path))
    assert commanded == 360
    assert abs(imu - 360) < 10
    assert abs(flow - 360) < 10


def test_hover_lasts_settle_plus_turn_plus_after(tmp_path):
    d = fly(tmp_path, argv=["--yaw-rate", "0.5", "--settle", "2", "--after", "1"])
    assert abs(d.node.args.hover - (2 + 2 * pi / 0.5 + 1)) < 1e-9


def test_turn_rate_stays_slow(tmp_path):
    d = fly(tmp_path, argv=["--yaw-rate", "0.3"])
    steps = [b.orientation.z for b in d.setpoints]  # z = sin(yaw / 2) grows smoothly while turning
    assert d.logged("turn started") and d.logged("turn done")
    assert max(abs(b - a) for a, b in pairwise(steps)) < 0.3 * 0.05 / 2 + 1e-3


def test_holds_position_while_turning(tmp_path):
    d = fly(tmp_path)
    late = d.speeds["hold"][-200:]                  # mostly during the turn
    assert sum(late) / len(late) < 0.05             # m/s
    assert (d.x ** 2 + d.y ** 2) ** 0.5 < 0.6       # m from the start


def test_integral_is_frozen_while_turning_by_default(tmp_path):
    seen = []   # (frozen, forward integral, left integral) while turning

    def watch(drone, t):
        node = drone.node
        if getattr(node, "prev_imu_yaw", None) is not None and not node.turn_done:
            seen.append((node.freeze_i, node.forward.e_int, node.left.e_int))

    cam = fake_ros.flow_camera()

    def feed(drone, t):
        cam(drone, t)
        watch(drone, t)

    d = fake_ros.Drone(RotateTest, [], tmp_path, trim=TRIM).run(camera=feed, seconds=60)
    frozen = [s for s in seen if s[0]]
    assert len(frozen) > 100                          # most of the turn
    assert len({(f, left) for _, f, left in frozen}) == 1  # the integral did not change while frozen
    assert not d.node.freeze_i                        # released after the turn
    assert d.logged("velocity integral frozen")


def test_learn_option_lets_the_integral_change(tmp_path):
    d = fly(tmp_path, argv=["--turn-i", "learn"], trim=(0.012, -0.008))
    assert d.logged("velocity integral learning")
    assert d.logged("turn done")


def test_half_turn(tmp_path):
    d = fly(tmp_path, argv=["--turn-deg", "180"])
    assert abs(degrees(d.yaw) - 180) < 5
    assert logged_turn(d)[0] == 180


def test_log_has_heading_and_flow_turn_rate(tmp_path):
    d = fly(tmp_path)
    header = d.node.hold_csv.read_text().splitlines()[1]
    assert "imu_yaw,flow_yaw_rate,i_frozen" in header


def test_lock_holds_the_spot_through_a_turn(tmp_path):
    d = fly(tmp_path, argv=["--lock"])
    tx, ty = d.node.lock_target
    assert ((d.x - tx) ** 2 + (d.y - ty) ** 2) ** 0.5 < 0.10
    assert d.logged("turn done")
