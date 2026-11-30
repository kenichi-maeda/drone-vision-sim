from pathlib import Path

import pytest
from drone_vision.velocity_hold.control import PID, VelocityHold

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
    assert hold.step(9.0, 9.0, 0.05, valid=False) == (0.0, 0.0)
    assert hold.forward.e_int == 0.0


def test_from_yaml():
    hold = VelocityHold.from_yaml(CONFIG / "velocity_pid.yaml")
    assert hold.forward._p == pytest.approx(0.15)
