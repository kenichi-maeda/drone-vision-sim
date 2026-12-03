from math import exp, tau
from pathlib import Path

import pytest
from drone_vision.velocity_hold.control import BirdieAltitude, DuckMission, PID, VelocityHold, VoltageScale, wrap

CONFIG = Path(__file__).resolve().parents[1] / "config"


def test_proportional_plus_offset():
    pid = PID(kp=2.0, ki=0.0, kd=0.0, k=0.5)
    assert pid.step(0.1, 0.05) == pytest.approx(0.7)


def test_integral_accumulates():
    pid = PID(kp=0.0, ki=1.0, kd=0.0, k=0.0)
    for _ in range(5):
        out = pid.step(0.1, 0.1)
    assert out == pytest.approx(0.05)


def test_derivative_is_zero_on_first_call():
    pid = PID(kp=0.0, ki=0.0, kd=1.0, k=0.5)
    assert pid.step(0.3, 0.0) == pytest.approx(0.5)


def test_derivative_of_error():
    pid = PID(kp=0.0, ki=0.0, kd=1.0, k=0.0, out_min=-10, out_max=10)
    pid.step(0.0, 0.1)
    assert pid.step(0.2, 0.1) == pytest.approx(2.0)


def test_default_limits_are_lx_thrust_range():
    pid = PID(kp=10.0, ki=0.0, kd=0.0, k=0.5)
    assert pid.step(1.0, 0.05) == 1.0
    assert pid.step(-1.0, 0.05) == 0.0


def test_custom_limits_allow_negative_output():
    pid = PID(kp=1.0, ki=0.0, kd=0.0, k=0.0, out_min=-0.3, out_max=0.3)
    assert pid.step(-0.2, 0.05) == pytest.approx(-0.2)
    assert pid.step(-5.0, 0.05) == pytest.approx(-0.3)


def test_reset_clears_history():
    pid = PID(kp=0.0, ki=1.0, kd=1.0, k=0.0)
    pid.step(0.5, 1.0)
    pid.reset()
    assert (pid.err, pid.e_int, pid.e_der) == (0.0, 0.0, 0.0)


def test_from_yaml_reads_lx_format():
    pid = PID.from_yaml(CONFIG / "z_pid.yaml")
    assert (pid._k, pid._p, pid._i, pid._d) == (0.70, 0.10, 0.0, 0.22)


@pytest.fixture
def hold():
    return VelocityHold(kp=0.2)


def test_level_when_still(hold):
    assert hold.step(0.0, 0.0, 0.05) == (0.0, 0.0)


def test_drifting_forward_pitches_back(hold):
    roll, pitch = hold.step(0.3, 0.0, 0.05)
    assert pitch < 0.0 and roll == 0.0


def test_drifting_left_rolls_right(hold):
    # Positive roll (right side down) pushes the drone right, against the left drift
    roll, pitch = hold.step(0.0, 0.3, 0.05)
    assert roll > 0.0 and pitch == 0.0


def test_tilt_is_limited():
    hold = VelocityHold(kp=10.0, max_tilt=0.1)
    roll, pitch = hold.step(5.0, -5.0, 0.05)
    assert pitch == pytest.approx(-0.1) and roll == pytest.approx(-0.1)


def test_invalid_velocity_levels_out(hold):
    hold.step(0.3, 0.3, 0.05)
    stored = hold.forward.e_int
    assert stored != 0.0
    assert hold.step(9.0, 9.0, 0.05, valid=False) == (0.0, 0.0)
    assert hold.forward.e_int == pytest.approx(stored)


def test_from_yaml():
    hold = VelocityHold.from_yaml(CONFIG / "velocity_pid.yaml")
    assert hold.forward._p == pytest.approx(0.15)
    assert hold.forward._i == pytest.approx(0.03)


def test_forward_creep_integral_holds_more_nose_up():
    proportional = VelocityHold(kp=0.15, ki=0.0, max_tilt=0.05)
    _, pitch_p = proportional.step(0.06, 0.0, 0.05)
    hold = VelocityHold(kp=0.15, ki=0.03, max_tilt=0.05)
    pitch = 0.0
    for _ in range(100):
        _, pitch = hold.step(0.06, 0.0, 0.05)
    assert pitch < pitch_p < 0.0


def test_birdie_takeoff_thrust_without_height():
    alt = BirdieAltitude.from_yaml(CONFIG / "z_pid_birdie.yaml")
    assert alt.step(None, 0.05) == pytest.approx(0.50)


def test_birdie_yaml_proportional_gain():
    alt = BirdieAltitude.from_yaml(CONFIG / "z_pid_birdie.yaml")
    assert alt.kp == pytest.approx(0.06)
    assert alt.k0 == pytest.approx(0.50)


def test_birdie_fall_from_high_adds_thrust():
    alt = BirdieAltitude(0.50, 0.06)
    alt.step(0.70, 0.05)
    alt.cmd = 0.42
    alt.prev = 0.90
    thrust = alt.step(0.80, 0.05)
    assert thrust == pytest.approx(0.47)
    assert thrust <= 0.50


def test_birdie_low_hover_learns_more_than_the_takeoff_thrust():
    # 2026-12-03: both duck hops hung at 0.17 to 0.20 m with the law pinned at 50 percent.
    alt = BirdieAltitude(0.50, 0.06)
    assert alt.step(0.20, 0.05) == pytest.approx(0.506, abs=1e-3)
    for i in range(25):
        thrust = alt.step(0.20 + 0.001 * (i % 2), 0.05)
    assert alt.k == pytest.approx(0.50 + 0.08 * 0.10 * 1.25, abs=2e-3)
    assert 0.51 < thrust < 0.52
    for i in range(400):
        thrust = alt.step(0.20 + 0.001 * (i % 2), 0.05)
    assert alt.k == pytest.approx(BirdieAltitude.K_MAX)
    assert 0.52 < thrust <= BirdieAltitude.CEILING


def test_birdie_slow_climb_to_the_hold_height_does_not_wind_up():
    alt = BirdieAltitude(0.50, 0.06)
    height = 0.10
    alt.step(height, 0.05)
    for _ in range(40):  # 0.10 m/s, as slow as the first climb of the good hop
        height += 0.10 * 0.05
        alt.step(height, 0.05)
    assert height == pytest.approx(0.30)
    assert alt.k < 0.503


def test_birdie_falling_gets_thrust_above_the_takeoff_thrust():
    alt = BirdieAltitude(0.50, 0.06)
    height = 0.30
    alt.step(height, 0.05)
    for _ in range(6):
        height -= 0.3 * 0.05
        thrust = alt.step(height, 0.05)
    assert 0.515 < thrust <= BirdieAltitude.CEILING


def test_birdie_first_command_without_height_is_the_takeoff_thrust_and_not_the_ceiling():
    alt = BirdieAltitude(0.50, 0.06)
    assert alt.step(None, 0.0) == pytest.approx(0.50)
    assert alt.step(None, 0.05) == pytest.approx(0.50)


def test_birdie_opening_climb_stays_near_the_settled_thrust():
    # Hop C's first three heights, at the climb rates from that log.
    alt = BirdieAltitude(0.50, 0.06)
    dt = 0.05
    thrusts = []
    for height, climb in ((0.26, 0.4), (0.47, 0.4), (0.60, 0.3)):
        alt.prev = height - climb * dt
        thrusts.append(alt.step(height, dt))
    # The climb is smoothed, so the brake builds over the three samples.
    assert thrusts[0] == pytest.approx(0.493, abs=1e-3)
    assert thrusts[1] == pytest.approx(0.474, abs=1e-3)
    assert thrusts[2] == pytest.approx(0.464, abs=1e-3)
    assert max(thrusts) - min(thrusts) < 0.03
    assert min(thrusts) > 0.42


def test_birdie_high_climb_reaches_the_floor_and_not_the_descent():
    alt = BirdieAltitude(0.50, 0.06)
    height = 0.20
    thrust = alt.step(height, 0.05)
    for _ in range(80):
        height += 0.3 * 0.05
        thrust = alt.step(height, 0.05)
    assert thrust == pytest.approx(0.42)
    assert thrust > 0.34


def test_birdie_one_height_step_does_not_slam_the_thrust():
    # 17:25:59 on 2026-12-03: the reading went 0.15 to 0.36 m in one sample, the
    # old brake took thrust to the 42 percent floor, and the drone hit the ground.
    alt = BirdieAltitude(0.50, 0.06)
    for i in range(20):
        alt.step(0.30 + 0.001 * (i % 2), 0.05)
    lowest = 1.0
    for height in (0.50, 0.50, 0.501, 0.30, 0.301, 0.30):
        lowest = min(lowest, alt.step(height, 0.05))
    assert lowest > 0.47


def test_birdie_rebase_forgets_the_last_height():
    alt = BirdieAltitude(0.50, 0.06)
    for i in range(20):
        alt.step(0.30 + 0.001 * (i % 2), 0.05)
    alt.rebase()
    thrust = alt.step(0.50, 0.05)
    assert alt.climb == 0.0
    assert thrust == pytest.approx(alt.k + 0.06 * (0.30 - 0.50), abs=1e-3)


class Cushion:
    """Vertical birdie over a floor: lift grows near the ground, and the pack sags.

    Fitted loosely to the 2026-12-03 hops. With a hover need 1.4 percent above
    the takeoff thrust, the old law hung at 0.20 m, as both hops did.
    """

    REST = 0.05

    def __init__(self, hover_product):
        self.need = hover_product
        self.h, self.v, self.u, self.t = self.REST, 0.0, 0.0, 0.0

    def volts(self):
        return 14.35 + 0.75 * exp(-self.t / 5.0) + 1.3 * exp(-self.t / 0.8)

    def step(self, cmd, dt):
        self.t += dt
        self.u += (cmd - self.u) * (1.0 - exp(-dt / 0.10))
        cushion = 1.0 + 0.52 * exp(-self.h / 0.07)
        acc = 9.81 * ((self.u * self.volts() / self.need) ** 2 * cushion - 1.0) - 0.35 * self.v
        self.v += acc * dt
        self.h += self.v * dt
        if self.h <= self.REST:
            self.h, self.v = self.REST, max(0.0, self.v)


def hop(hover_product, rate=20.0, seconds=20.0, jumps=()):
    """Heights of one simulated hop, one per control tick, after the takeoff."""
    plant, alt, pack = Cushion(hover_product), BirdieAltitude(0.50, 0.06), VoltageScale()
    cmd, heights, last = 0.0, [], None
    ticks = int(seconds * rate)
    for tick in range(ticks):
        for _ in range(int(round(1000 / rate))):
            plant.step(cmd, 0.001)
        now = (tick + 1) / rate
        pack.add(plant.volts(), now)
        reading = plant.h + sum(off for start, end, off in jumps if start <= now < end)
        seen = None if reading < 0.055 else round(reading, 3)
        cmd = min(0.56, max(0.34, alt.step(seen, 0.0 if last is None else now - last) * pack.scale))
        last = now
        if now >= 6.0:
            heights.append(plant.h)
    return heights


@pytest.mark.parametrize("rate", [20.0, 5.5])
@pytest.mark.parametrize("hover_product", [7.05, 7.20, 7.35, 7.45, 7.55, 7.65])
def test_birdie_holds_the_height_on_weak_and_strong_packs(hover_product, rate):
    # 7.35 is the takeoff thrust. 7.45 and above could not be held before.
    heights = hop(hover_product, rate)
    assert min(heights) > 0.20
    assert max(heights) < 0.42
    assert sum(heights[-40:]) / 40 == pytest.approx(0.30, abs=0.03)


def test_birdie_false_height_jumps_do_not_put_it_on_the_ground():
    heights = hop(7.45, jumps=((7.0, 7.3, 0.2), (9.0, 9.9, 0.2), (12.0, 12.3, -0.18)))
    assert min(heights) > 0.12
    assert max(heights) < 0.50


def test_birdie_feedforward_eases_down_when_it_stays_high():
    alt = BirdieAltitude(0.50, 0.06)
    for i in range(41):
        alt.step(0.80 + 0.001 * (i % 2), 0.05)
    assert alt.k == pytest.approx(0.44)


def test_birdie_missing_height_holds_the_learned_thrust():
    alt = BirdieAltitude(0.50, 0.06)
    for i in range(40):
        alt.step(0.80 + 0.001 * (i % 2), 0.05)
    thrust = alt.step(None, 0.05)
    assert thrust == pytest.approx(alt.k)
    assert thrust < 0.46


DT = 0.05


def duck(error, code):
    return [0.0, 0.9, 0.5, 0.5, error, 0.0, 0.2, 0.2, float(code)]


def circling(height=0.20, yaw=0.3):
    """A mission that has just finished the still hover."""
    mission = DuckMission()
    for _ in range(170):
        if mission.step(DT, height, yaw)[0] == "circle":
            return mission
    raise AssertionError("the circle never started")


def follow(mission, yaw, sample=None, leave="circle"):
    """Step with the body following the command until the phase changes."""
    for _ in range(3000):
        out = mission.step(DT, 0.20, yaw, sample)
        if out[0] != leave:
            return out, yaw
        yaw = out[1]
    raise AssertionError(f"still in {leave}")


def test_duck_eight_seconds_above_ten_centimeters_starts_the_circle():
    mission = DuckMission()
    for _ in range(155):
        assert mission.step(DT, 0.20, 0.3) == ("hover", None, 0.0, 0.0)
    for _ in range(10):
        out = mission.step(DT, 0.20, 0.3)
    assert out[0] == "circle" and out[2] == pytest.approx(0.45) and out[3] == 0.0


def test_duck_settled_height_starts_the_circle_early():
    mission = DuckMission()
    steps = 0
    while mission.step(DT, 0.31, 0.3)[0] == "hover":
        steps += 1
    assert steps * DT == pytest.approx(DuckMission.SETTLE_S, abs=2 * DT)


def test_duck_height_leaving_the_band_restarts_the_settle_time():
    mission = DuckMission()
    for _ in range(int(1.0 / DT)):
        mission.step(DT, 0.30, 0.3)
    mission.step(DT, 0.40, 0.3)
    for _ in range(int(1.0 / DT)):
        assert mission.step(DT, 0.30, 0.3)[0] == "hover"


def test_duck_hover_needs_more_than_ten_centimeters():
    mission = DuckMission()
    for _ in range(400):
        out = mission.step(DT, 0.09, 0.0)
    assert out[0] == "hover"


def test_duck_one_missing_height_keeps_the_hover_time():
    mission = DuckMission()
    for _ in range(80):
        mission.step(DT, 0.20, 0.0)
    mission.step(DT, None, 0.0)
    assert mission.credit == pytest.approx(4.0)
    for _ in range(85):
        out = mission.step(DT, 0.20, 0.0)
    assert out[0] == "circle"


def test_duck_a_second_on_the_floor_restarts_the_hover_time():
    mission = DuckMission()
    for _ in range(80):
        mission.step(DT, 0.20, 0.0)
    for _ in range(22):
        mission.step(DT, None, 0.0)
    assert mission.credit == 0.0


def test_duck_full_imu_turn_without_a_duck_lands():
    mission = circling()
    out, _ = follow(mission, 0.3)
    assert out[0] == "land" and mission.reason == "full circle and no duck"
    assert mission.turned >= tau


def test_duck_circle_waits_for_the_imu_and_not_the_command():
    mission = circling()
    for _ in range(1200):
        out = mission.step(DT, 0.20, 0.3)
        assert out[0] == "circle"
        assert abs(out[1] - 0.3) <= DuckMission.REBASE_RAD
    assert mission.turned == pytest.approx(0.0)


def test_duck_centered_for_point_four_seconds_ends_the_circle_and_keeps_that_heading():
    mission = circling()
    yaw = 0.3
    for _ in range(20):
        yaw = mission.step(DT, 0.20, yaw)[1]
    phases = []
    for _ in range(12):
        out = mission.step(DT, 0.20, yaw, duck(0.10, 1))
        phases.append(out[0])
        if out[0] == "approach":
            break
        yaw = out[1]
    assert phases[:8] == ["center"] * 8 and phases[-1] == "approach"
    assert mission.scan_done and mission.turned < 1.0
    assert mission.best_heading == pytest.approx(yaw)


def test_duck_positive_error_gives_negative_yaw_rate():
    mission = circling()
    assert mission.step(DT, 0.20, 0.3, duck(0.10, 1))[2] == pytest.approx(-0.08)
    assert mission.step(DT, 0.20, 0.3, duck(-0.10, 2))[2] == pytest.approx(0.08)


def test_duck_code_four_is_not_a_lock():
    mission = circling()
    out = mission.step(DT, 0.20, 0.3, duck(0.0, 4))
    assert out[0] == "circle" and out[2] == pytest.approx(0.45)
    out, _ = follow(mission, 0.3, duck(0.0, 4))
    assert out[0] == "land" and mission.best_heading is None


def test_duck_old_sample_is_ignored():
    mission = circling()
    assert mission.step(DT, 0.20, 0.3, duck(0.0, 1), duck_age=0.9)[0] == "circle"


def test_duck_close_and_off_center_is_faced_before_the_landing():
    mission = DuckMission()
    assert mission.step(DT, 0.20, 0.3, duck(0.0, 3))[0] == "hover"
    mission = circling()
    out = mission.step(DT, 0.20, 0.3, duck(0.6, 3))
    assert out[0] == "center" and out[2] == pytest.approx(-0.18) and out[3] == 0.0
    assert mission.reason == ""


def test_duck_close_and_centered_stops_for_a_second_and_then_lands():
    mission = circling()
    yaw, phases = 0.3, []
    for _ in range(60):
        out = mission.step(DT, 0.20, yaw, duck(0.05, 3))
        phases.append(out[0])
        assert out[3] == 0.0  # never forward toward a duck that is already close
        if out[0] == "land":
            break
        yaw = out[1]
    assert "approach" not in phases
    assert phases.count("stop") == pytest.approx(DuckMission.STOP_S / DT, abs=1)
    assert phases[-1] == "land" and mission.reason == "duck is close"
    assert mission.step(DT, 0.20, yaw)[0] == "land"


def test_duck_stop_finishes_even_when_the_duck_drops_out_of_the_picture():
    mission = circling()
    yaw = 0.3
    for _ in range(12):
        yaw = mission.step(DT, 0.20, yaw, duck(0.05, 1))[1]
    assert mission.step(DT, 0.20, yaw, duck(0.05, 3))[0] == "stop"
    for _ in range(int(DuckMission.STOP_S / DT) - 1):
        assert mission.step(DT, 0.20, yaw, duck(0.9, 4)) == ("stop", pytest.approx(yaw), 0.0, 0.0)
    assert mission.step(DT, 0.20, yaw)[0] == "land"


def test_duck_approach_holds_heading_and_creeps_forward():
    mission = circling()
    yaw = 0.3
    for _ in range(12):
        out = mission.step(DT, 0.20, yaw, duck(-0.10, 1))
        yaw = out[1]
    assert out[0] == "approach"
    assert out[3] == pytest.approx(0.15) and out[2] == pytest.approx(0.0)
    out = mission.step(DT, 0.20, yaw, duck(0.50, 2))
    assert out == ("center", pytest.approx(yaw - 0.18 * DT), pytest.approx(-0.18), 0.0)
    out = mission.step(DT, 0.20, yaw, duck(0.05, 3))
    assert out[0] == "stop" and out[2] == 0.0 and out[3] == 0.0


def test_duck_lock_outside_the_center_stops_the_circle_at_once():
    for code in (1, 2, 3):
        mission = circling()
        out = mission.step(DT, 0.20, 0.3, duck(-0.26, code))
        assert out[0] == "center" and out[2] == pytest.approx(0.18) and out[3] == 0.0
        assert not mission.scan_done


def test_duck_lost_lock_never_circles_again():
    for lost in (None, duck(0.85, 4), duck(0.0, 0)):
        mission = circling()
        yaw = 0.3
        for _ in range(4):
            yaw = mission.step(DT, 0.20, yaw, duck(0.50, 1))[1]
        turned = mission.turned
        for _ in range(3000):
            out = mission.step(DT, 0.20, yaw, lost)
            yaw = out[1]
            assert out[0] in ("return", "center")
            assert abs(out[2]) <= 0.18 + 1e-9 and out[3] == 0.0
        assert abs(mission.turned - turned) < 0.5 and mission.reason == ""


def test_duck_turns_back_to_the_best_heading_when_the_lock_drops():
    mission = circling()
    yaw = mission.step(DT, 0.20, 0.3, duck(0.50, 1))[1]
    best = mission.best_heading
    for _ in range(40):
        out = mission.step(DT, 0.20, yaw, duck(0.60, 2))
        yaw = out[1]
        assert out[0] == "center"
    assert mission.best_heading == best
    out = mission.step(DT, 0.20, yaw)
    assert out[0] == "return" and out[2] == pytest.approx(0.18) and out[3] == 0.0
    out, yaw = follow(mission, out[1], leave="return")
    assert out[0] == "center" and out[2] == 0.0
    assert abs(wrap(best - yaw)) <= DuckMission.RETURN_STOP_RAD


def test_duck_old_lock_stays_on_the_circle_and_lands():
    mission = circling()
    out = mission.step(DT, 0.20, 0.3, duck(-0.26, 1), duck_age=0.9)
    assert out[0] == "circle" and out[2] == pytest.approx(0.45)
    out, _ = follow(mission, 0.3)
    assert out[0] == "land" and mission.reason == "full circle and no duck"


def test_duck_lock_at_the_end_of_the_hover_centers():
    mission = DuckMission()
    for _ in range(170):
        out = mission.step(DT, 0.20, 0.3, duck(-0.26, 1))
        assert out[0] in ("hover", "center")
    assert out[0] == "center" and out[2] == pytest.approx(0.18)


def test_duck_height_dip_pauses_the_turn_and_keeps_the_hover_time():
    mission = circling()
    for _ in range(6):
        assert mission.step(DT, None, 0.3)[0] == "circle"
    for _ in range(60):
        out = mission.step(DT, 0.05, 0.3)
    assert out == ("pause", pytest.approx(out[1]), 0.0, 0.0)
    assert mission.step(DT, 0.20, 0.3)[0] == "circle"


def test_duck_far_body_restarts_the_command_at_the_imu():
    mission = circling()
    assert mission.step(DT, 0.20, 1.0)[1] == pytest.approx(1.0)


def test_duck_reset_goes_back_to_the_still_hover():
    mission = circling()
    mission.reset()
    assert mission.step(DT, 0.20, 0.0) == ("hover", None, 0.0, 0.0)


def test_approach_speed_error_leans_forward_and_brakes_above_the_target():
    hold = VelocityHold(kp=0.15, ki=0.03, max_tilt=0.05)
    _, pitch = hold.step(0.0 - DuckMission.APPROACH_MPS, 0.0, DT)
    assert pitch == pytest.approx(0.0227, abs=1e-3)
    hold.reset()
    _, pitch = hold.step(0.30 - DuckMission.APPROACH_MPS, 0.0, DT)
    assert pitch < 0.0


def test_pack_scale_is_one_before_any_reading():
    assert VoltageScale().scale == 1.0


def test_pack_scale_lifts_a_sagging_pack_and_eases_a_full_one():
    low, full = VoltageScale(), VoltageScale()
    low.add(14.0, 0.0)
    full.add(15.3, 0.0)
    assert low.scale == pytest.approx(14.7 / 14.0)
    assert full.scale == pytest.approx(14.7 / 15.3)
    # 50 percent from the law is the same thrust-times-voltage on both packs.
    assert 0.50 * low.scale * 14.0 == pytest.approx(7.35)
    assert 0.50 * full.scale * 15.3 == pytest.approx(7.35)


def test_pack_scale_never_reaches_the_product_that_overshot():
    # 50 percent at 15.0 V (7.5) climbed to 0.75 m on 2026-12-03.
    for volts in (13.2, 14.0, 14.7, 15.3, 16.0, 16.3):
        pack = VoltageScale()
        pack.add(volts, 0.0)
        assert 0.50 * pack.scale * volts <= 7.36
    # A pack down to 13.2 V still gets the full product inside the 56 percent cap.
    pack = VoltageScale()
    pack.add(13.2, 0.0)
    assert 0.50 * pack.scale <= 0.56


def test_pack_scale_stays_inside_its_limits():
    pack = VoltageScale()
    pack.add(12.5, 0.0)
    assert pack.scale == VoltageScale.HIGH
    pack = VoltageScale()
    pack.add(17.0, 0.0)
    assert pack.scale == VoltageScale.LOW


def test_pack_scale_ignores_a_reading_that_is_not_a_pack_voltage():
    pack = VoltageScale()
    pack.add(15.0, 0.0)
    pack.add(0.0, 1.0)
    pack.add(65.5, 2.0)
    assert pack.volts == 15.0


def test_pack_scale_follows_a_sag_smoothly():
    pack = VoltageScale()
    pack.add(16.0, 0.0)
    pack.add(14.0, 0.2)
    assert 14.0 < pack.volts < 16.0
    for step in range(2, 30):
        pack.add(14.0, 0.2 * step)
    assert pack.volts == pytest.approx(14.0, abs=0.01)
