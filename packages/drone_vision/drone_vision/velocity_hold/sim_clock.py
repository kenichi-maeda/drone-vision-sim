"""Live sim speed from PX4's clock.

PX4 runs in lockstep with the simulator, so its clock is simulated time. Its messages
carry that clock; comparing it with wall time gives how fast the sim runs (1.0 on the
real drone).
"""

import struct
from collections import deque

ATTITUDE = 30  # about 28 Hz in the sim; payload starts with uint32 time_boot_ms
RESTART_JUMP_S = 1.0


def px4_time(msgid, payload64):
    """PX4 clock in seconds from a raw ATTITUDE message, or None for other messages.

    Only one message type is used: stamps of different types interleave slightly out of order.
    """
    if msgid != ATTITUDE or not payload64:
        return None
    raw = struct.pack(f"<{len(payload64)}Q", *payload64)
    return struct.unpack_from("<I", raw)[0] * 1e-3


class SimSpeed:
    """Sim seconds per wall second, averaged over a sliding window."""

    def __init__(self, window_s=5.0, min_span_s=1.0, limits=(0.05, 1.0)):
        self.window_s, self.min_span_s, self.limits = window_s, min_span_s, limits
        self.samples = deque()  # (px4_time, wall_time)
        self.factor = 1.0       # until there is enough data

    def add(self, px4_t, wall_t):
        if self.samples and px4_t < self.samples[-1][0]:
            if self.samples[-1][0] - px4_t < RESTART_JUMP_S:
                return self.factor  # out-of-order message
            self.samples.clear()  # PX4 restarted
        self.samples.append((px4_t, wall_t))
        while wall_t - self.samples[0][1] > self.window_s:
            self.samples.popleft()

        (p0, w0), (p1, w1) = self.samples[0], self.samples[-1]
        if w1 - w0 >= self.min_span_s:
            low, high = self.limits
            self.factor = min(high, max(low, (p1 - p0) / (w1 - w0)))
        return self.factor
