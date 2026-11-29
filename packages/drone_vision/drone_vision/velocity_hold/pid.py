"""PID controller used by every flight loop (same as the Duckietown altitude LX)."""

from pathlib import Path

import numpy as np
import yaml


class PID:
    """u = Kp*e + Ki*∫e + Kd*de/dt + K, clipped to [out_min, out_max]."""

    def __init__(self, kp, ki, kd, k, out_min=0.0, out_max=1.0):
        # Default limits [0, 1] match the LX's normalized thrust
        self._p = kp
        self._i = ki
        self._d = kd
        self._k = k
        self.out_min = out_min
        self.out_max = out_max

        self.err = 0.0    # previous error
        self.e_int = 0.0  # integral of error
        self.e_der = 0.0  # derivative of error

    @classmethod
    def from_yaml(cls, path, out_min=0.0, out_max=1.0):
        """Load gains from an LX-style file with keys K, Kp, Ki, Kd."""
        gains = yaml.safe_load(Path(path).read_text())
        return cls(gains["Kp"], gains["Ki"], gains["Kd"], gains["K"], out_min, out_max)

    def step(self, err, dt):
        """Return the control output for error = setpoint - measurement."""
        self.e_int += err * dt
        self.e_der = 0.0 if dt == 0 else (err - self.err) / dt
        self.err = err

        u = self._p * err + self._i * self.e_int + self._d * self.e_der + self._k
        return float(np.clip(u, self.out_min, self.out_max))

    def reset(self):
        """Clear the error history, e.g. before a new flight."""
        self.err = 0.0
        self.e_int = 0.0
        self.e_der = 0.0
