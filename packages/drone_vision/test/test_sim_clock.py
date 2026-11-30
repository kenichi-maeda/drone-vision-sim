import struct

import pytest
from drone_vision.velocity_hold.sim_clock import ATTITUDE, SimSpeed, px4_time


def payload64(fmt, *values):
    raw = struct.pack(fmt, *values)
    raw += bytes(-len(raw) % 8)
    return list(struct.unpack(f"<{len(raw) // 8}Q", raw))


def test_reads_attitude_time():
    # time_boot_ms, then roll, pitch, yaw, rates
    payload = payload64("<I6f", 123456, 0.1, 0.2, 0.3, 0.0, 0.0, 0.0)
    assert px4_time(ATTITUDE, payload) == pytest.approx(123.456)


def test_ignores_other_messages():
    assert px4_time(105, payload64("<Q", 5)) is None
    assert px4_time(ATTITUDE, []) is None


def test_defaults_to_real_time():
    speed = SimSpeed()
    assert speed.factor == 1.0
    speed.add(0.0, 0.0)
    speed.add(0.1, 0.5)  # less than the minimum span
    assert speed.factor == 1.0


def test_measures_slow_sim():
    speed = SimSpeed()
    for i in range(100):
        speed.add(0.3 * i * 0.05, i * 0.05)
    assert speed.factor == pytest.approx(0.3)


def test_follows_changes():
    speed = SimSpeed(window_s=2.0)
    px4 = 0.0
    for i in range(200):
        px4 += 0.05 * (0.4 if i < 100 else 0.2)
        speed.add(px4, i * 0.05)
    assert speed.factor == pytest.approx(0.2)


def test_restarts_when_px4_clock_goes_back():
    speed = SimSpeed()
    for i in range(50):
        speed.add(100.0 + 0.3 * i * 0.05, i * 0.05)
    speed.add(0.0, 2.5)
    assert len(speed.samples) == 1


def test_ignores_slightly_out_of_order_messages():
    speed = SimSpeed()
    for i in range(50):
        speed.add(0.3 * i * 0.05, i * 0.05)
    speed.add(0.3 * 48 * 0.05, 2.5)
    assert len(speed.samples) == 50 and speed.factor == pytest.approx(0.3)


def test_real_drone_is_capped_at_one():
    speed = SimSpeed()
    for i in range(50):
        speed.add(i * 0.0501, i * 0.05)  # tiny clock drift
    assert speed.factor == 1.0
