"""Velocity-hold test against a drifting birdie model. The camera is replaced by the model's true
velocity: the flow estimator has its own tests (test_flow.py); these check the control logic."""

from math import asin

import fake_ros

fake_ros.install()
from drone_vision.velocity_hold.hold_test import HoldTest

TRIM = (0.012, -0.008)   # rad of pitch/roll error: about 0.7 deg, enough to drift visibly


camera = fake_ros.flow_camera


def fly(tmp_path, argv=(), feed=None, trim=TRIM, **kwargs):
    d = fake_ros.Drone(HoldTest, argv, tmp_path, trim=trim)
    return d.run(camera=camera() if feed is None else feed, **kwargs)


def tilts(drone):
    """(roll, pitch) of every setpoint sent, from the quaternion (yaw stays 0 in the model)."""
    out = []
    for m in drone.setpoints:
        o = m.orientation
        out.append((2 * asin(max(-1.0, min(1.0, o.x))), 2 * asin(max(-1.0, min(1.0, o.y)))))
    return out


def test_hold_brakes_the_drift(tmp_path):
    d = fly(tmp_path, argv=["--level", "2"])    # 2 s level first, to see the drift it brakes
    level = d.speeds["level"]
    held = d.speeds["hold"][-40:]
    assert sum(level) / len(level) > 0.05        # it really drifts without the hold
    assert sum(held) / len(held) < 0.03          # m/s once the hold has settled
    assert d.phases[-1] == "done"


def test_level_option_flies_level_then_switches_the_hold_on(tmp_path):
    d = fly(tmp_path, argv=["--level", "2"])
    assert d.speeds["level"] and d.speeds["hold"]
    assert d.logged("velocity hold ON")


def test_holding_from_liftoff_drifts_less_than_waiting(tmp_path):
    def distance(drone):
        return (drone.x ** 2 + drone.y ** 2) ** 0.5
    now = fly(tmp_path)                                      # default: hold from liftoff
    later = fly(tmp_path, argv=["--level", "2"])
    assert len(now.speeds["level"]) < 0.1 * len(later.speeds["level"])
    assert distance(now) < 0.7 * distance(later)


def test_slow_and_patchy_flow_still_brakes(tmp_path):
    # a result only every 0.3 s and every 4th one invalid, like the Pi on 2026-12-06
    slow = camera(every=6, drop=4)
    i_terms = []

    def feed(drone, t):
        slow(drone, t)
        if drone.node.holding:
            i_terms.append(abs(drone.node.left._i * drone.node.left.e_int))

    d = fly(tmp_path, feed=feed)
    held = d.speeds["hold"][-40:]
    assert sum(held) / len(held) < 0.03
    assert max(i_terms) > 0.002   # rad: the integral built up through the gaps instead of resetting
    assert not d.logged("integral reset")


def test_long_flow_gap_resets_the_integral_then_recovers(tmp_path):
    d = fly(tmp_path, feed=camera(blackout=(12.0, 14.5)))   # 2.5 s with no flow mid-hover
    assert d.logged("integral reset")
    held = d.speeds["hold"][-40:]
    assert sum(held) / len(held) < 0.03                     # brakes again once flow is back


def test_no_drift_means_no_tilt(tmp_path):
    d = fly(tmp_path, trim=(0.0, 0.0))
    assert all(abs(r) < 1e-6 and abs(p) < 1e-6 for r, p in tilts(d))


def test_wrong_tilt_sign_is_caught_by_the_speed_guard(tmp_path):
    d = fly(tmp_path, argv=["--pitch-sign", "-1"])
    assert d.logged("-> land: moving")


def test_tilt_never_exceeds_the_limit(tmp_path):
    d = fly(tmp_path, trim=(0.03, -0.03), argv=["--guard", "5"])  # big drift, guard out of the way
    assert max(max(abs(r), abs(p)) for r, p in tilts(d)) <= 0.05 + 1e-6


def test_invalid_flow_keeps_it_level(tmp_path):
    d = fly(tmp_path, feed=camera(valid=False))
    assert all(abs(r) < 1e-6 and abs(p) < 1e-6 for r, p in tilts(d))


def test_refuses_without_camera_frames(tmp_path):
    d = fake_ros.Drone(HoldTest, [], tmp_path).run(seconds=8)
    assert "refused" in d.phases
    assert d.logged("no camera frames")


def test_monitor_never_sends_a_setpoint(tmp_path):
    d = fly(tmp_path, argv=["--monitor"], seconds=10)
    assert d.setpoints == []


def biased(bias=(0.03, -0.02), push_at=None, push=(0.0, 0.0)):
    """Camera whose speed reads a little off (like real flow), plus an optional shove; tracks drift from the spot."""
    cam = camera(bias=bias)
    track = {"dist": []}

    def feed(drone, t):
        cam(drone, t)
        if push_at is not None and abs(t - push_at) < drone.dt / 2:
            drone.vx += push[0]
            drone.vy += push[1]
        node = drone.node
        if node.phase == "hover":
            spot = node.lock_target if node.lock_target is not None else track.setdefault("spot", (drone.x, drone.y))
            track["dist"].append(((drone.x - spot[0]) ** 2 + (drone.y - spot[1]) ** 2) ** 0.5)
    return feed, track


def test_lock_holds_the_spot_when_speed_readings_are_off(tmp_path):
    feed, with_lock = biased()
    fly(tmp_path, argv=["--lock", "--hover", "20"], feed=feed, seconds=50)
    feed, without = biased()
    fly(tmp_path, argv=["--hover", "20"], feed=feed, seconds=50)
    assert with_lock["dist"][-1] < 0.05      # stays at the spot
    assert without["dist"][-1] > 0.3         # velocity hold creeps where the (wrong) speed reads zero


def test_lock_comes_back_after_a_push(tmp_path):
    feed, track = biased(bias=(0.0, 0.0), push_at=12.0, push=(0.3, -0.2))
    fly(tmp_path, argv=["--lock", "--hover", "20"], feed=feed, seconds=50)
    assert max(track["dist"]) > 0.1          # the shove moved it
    assert track["dist"][-1] < 0.05          # and it came back


def test_lock_return_speed_is_capped(tmp_path):
    feed, _ = biased(bias=(0.0, 0.0), push_at=12.0, push=(0.4, 0.4))
    d = fly(tmp_path, argv=["--lock", "--hover", "20", "--lock-speed", "0.08"], feed=feed, seconds=50)
    rows = d.node.hold_csv.read_text().splitlines()[2:]
    v_des = [((float(r.split(",")[-3])) ** 2 + float(r.split(",")[-2]) ** 2) ** 0.5 for r in rows]
    assert max(v_des) <= 0.08 + 0.002   # the log keeps 3 decimals per axis
    assert max(v_des) > 0.05                       # it did ask to come back


def test_lock_is_off_unless_asked(tmp_path):
    d = fly(tmp_path)
    assert d.node.lock_target is None
    assert not d.logged("position locked")
