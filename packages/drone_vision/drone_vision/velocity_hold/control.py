"""LX PID (same as the Duckietown altitude LX) and the velocity hold built from it."""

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


MAX_TILT_RAD = 0.10  # about 6 degrees


class VelocityHold:
    """Two LX PIDs: forward velocity -> pitch, sideways velocity -> roll."""

    def __init__(self, kp, ki=0.0, kd=0.0, max_tilt=MAX_TILT_RAD):
        self.forward = PID(kp, ki, kd, 0.0, out_min=-max_tilt, out_max=max_tilt)
        self.left = PID(kp, ki, kd, 0.0, out_min=-max_tilt, out_max=max_tilt)

    @classmethod
    def from_yaml(cls, path, max_tilt=MAX_TILT_RAD):
        """Load gains from an LX-style file with keys Kp, Ki, Kd (K is ignored)."""
        g = yaml.safe_load(Path(path).read_text())
        return cls(g["Kp"], g["Ki"], g["Kd"], max_tilt)

    def step(self, vx, vy, dt, valid=True):
        """(roll, pitch) in rad for velocity (vx forward, vy left) in m/s.

        Without a valid velocity it levels out and forgets its history.
        """
        if not valid:
            self.reset()
            return 0.0, 0.0
        pitch = self.forward.step(-vx, dt)  # nose down speeds up forward
        roll = -self.left.step(-vy, dt)   # right side down speeds up to the right
        return roll, pitch

    def reset(self):
        self.forward.reset()
        self.left.reset()
