"""Altitude test flown against a crude birdie model (see fake_ros.py): phases, refusals, aborts."""

import fake_ros
import pytest

fake_ros.install()
from drone_vision.velocity_hold import altitude_test
from drone_vision.velocity_hold.altitude_test import AltitudeTest


def fly(tmp_path, argv=(), **kwargs):
    run = {k: kwargs.pop(k) for k in ("seconds", "arm_at", "ctrl_c_at") if k in kwargs}
    return fake_ros.Drone(AltitudeTest, argv, tmp_path, **kwargs).run(**run)


def test_normal_hop_holds_height_and_disarms_itself(tmp_path):
    d = fly(tmp_path)
    assert d.phases[-1] == "done"
    assert {"climb", "hover", "down", "land"} <= set(d.phases)
    late = d.hover_z[len(d.hover_z) // 2:]
    assert 0.20 < sum(late) / len(late) < 0.30   # target 0.25 m
    assert d.peak < 0.45                          # below the "too high" abort
    assert d.touchdown_v > -0.5                   # m/s, a soft landing
    assert d.disarmed_by_script


def test_switches_to_stabilized_only_on_the_floor_then_disarms(tmp_path):
    seen = []   # (mode, true height) each step

    def watch(drone, t):
        seen.append((drone.node.state.mode, drone.z))

    d = fake_ros.Drone(AltitudeTest, [], tmp_path)
    d.run(camera=watch)
    after_offboard = seen[next(i for i, (m, _) in enumerate(seen) if m == "OFFBOARD"):]
    assert all(z == 0.0 for mode, z in after_offboard if mode == "STABILIZED")
    assert d.logged("switching to STABILIZED") and d.logged("PX4 accepted the disarm")
    assert d.disarmed_by_script


def test_refuses_a_weak_pack(tmp_path):
    d = fly(tmp_path, rest_v=14.8)
    assert "refused" in d.phases and "offboard" not in d.phases
    assert d.logged("under 15.2 V")


def test_refuses_an_arm_that_happened_before_it_started(tmp_path):
    d = fly(tmp_path, arm_at=0.0, seconds=5)
    assert "offboard" not in d.phases
    assert d.logged("already armed")


def test_refuses_without_height_messages(tmp_path):
    d = fly(tmp_path, silent_from=0.0, seconds=8)
    assert "refused" in d.phases
    assert d.logged("no height sensor messages")


def test_ctrl_c_in_flight_lands_and_disarms(tmp_path):
    d = fly(tmp_path, ctrl_c_at=10.0)
    assert d.logged("-> land: Ctrl-C")
    assert d.touchdown_v > -0.8
    assert d.disarmed_by_script


def test_lost_height_lands_but_leaves_the_disarm_to_the_pilot(tmp_path):
    d = fly(tmp_path, silent_from=10.0)
    assert d.logged("height reading lost")
    assert d.phases[-1] == "land" and not d.disarmed_by_script


def test_sensor_stuck_at_zero_in_the_air_does_not_cut_thrust(tmp_path):
    d = fly(tmp_path, stuck_at_zero_from=10.0)
    assert d.logged("height reading lost")
    assert not d.disarmed_by_script               # "reading 0" must not count as on the floor
    assert d.touchdown_v > -0.5


def test_integral_stays_inside_its_limit(tmp_path):
    d = fly(tmp_path, argv=["--K", "0.45"])     # K well under the real hover thrust
    i_term = d.node.pid._i * d.node.pid.e_int
    assert abs(i_term) <= altitude_test.I_LIMIT + 1e-9


@pytest.mark.parametrize("rest_v", [15.4, 16.0, 16.8])
def test_holds_height_across_the_battery_range(tmp_path, rest_v):
    d = fly(tmp_path, rest_v=rest_v)
    late = d.hover_z[len(d.hover_z) // 2:]
    assert 0.20 < sum(late) / len(late) < 0.30
