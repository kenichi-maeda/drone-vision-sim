from pathlib import Path

import pytest

from drone_vision.velocity_hold.pid import PID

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
