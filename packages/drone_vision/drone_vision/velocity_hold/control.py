"""LX PID (same as the Duckietown altitude LX) and the velocity hold built from it."""

from math import atan2, cos, exp, sin, tau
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

        Without a valid velocity the tilt is level for that sample. The
        integral stays, so one dropout does not throw away the nose-up that
        holds the forward creep.
        """
        if not valid:
            return 0.0, 0.0
        pitch = self.forward.step(-vx, dt)  # nose down speeds up forward
        roll = -self.left.step(-vy, dt)   # right side down speeds up to the right
        return roll, pitch

    def reset(self):
        self.forward.reset()
        self.left.reset()


class BirdieAltitude:
    """Altitude thrust for birdie. K and Kp come from z_pid_birdie.yaml.

    The yaml derivative is not applied. The 2026-12-01 hops bounced because
    thrust stepped down to 36 percent and then back to 50. A floor of 47
    percent below 0.55 m made the next hop worse: the climb reached 0.60 m
    before the floor dropped to 36 percent in one sample. This law uses one
    floor, 42 percent, at every height, a small proportional gain, and the
    same brake on a climb and on a fall. 34 percent is only the descent.

    Takeoff is still K, 50 percent. The two 2026-12-03 duck hops sat at that
    50 percent for six samples in ten and still hung at 0.17 to 0.20 m, on the
    ground cushion, so the hold needs slightly more than K on some packs. The
    learned thrust may now reach K_MAX, and the brake and the proportional
    term may reach CEILING. It learns only while the drone is not already
    moving toward the hold height, so a slow takeoff climb does not wind it
    up. The climb is smoothed and capped: one height step of 0.2 m read as
    1 m/s, the brake took thrust to the floor, and the drone hit the ground.
    """

    HOLD_M = 0.30
    FLOOR = 0.42
    CEILING = 0.53
    K_MAX = 0.52
    K_MIN = 0.44
    BRAKE = 0.08
    CLIMB_CAP = 0.6
    CLIMB_TAU_S = 0.15
    STILL = 0.03
    SLEW_DOWN = 1.0
    SLEW_UP = 1.0
    ADAPT = 0.08
    # While the height is missing, creep back toward the takeoff thrust.
    BLIND_RISE = 0.02

    def __init__(self, k, kp):
        self.k0 = float(k)
        self.kp = float(kp)
        self.reset()

    @classmethod
    def from_yaml(cls, path):
        g = yaml.safe_load(Path(path).read_text())
        return cls(g["K"], g["Kp"])

    def reset(self):
        self.k = self.k0
        self.cmd = None
        self.prev = None
        self.seen = None
        self.gap = 0.0
        self.climb = 0.0

    def rebase(self):
        """The next height is a new starting point, not a climb from the last one."""
        self.prev = None
        self.climb = 0.0

    def step(self, height, dt):
        """Thrust for the hold. A new height uses the 42 to 53 percent law.

        A missing or repeated height holds the learned thrust. A second with
        no reading creeps a low learned thrust back toward K. The first
        takeoff is K, because nothing has been learned yet.
        """
        dt = max(dt, 0.0)
        if height is None or height == self.seen:
            if height is None and self.k < self.k0:
                self.k = min(self.k0, self.k + self.BLIND_RISE * dt)
            self.gap += dt
            target = self.k
        else:
            span = dt + self.gap
            if self.prev is not None and span > 0:
                raw = (height - self.prev) / span
                raw = max(-self.CLIMB_CAP, min(self.CLIMB_CAP, raw))
                self.climb += (1.0 - exp(-span / self.CLIMB_TAU_S)) * (raw - self.climb)
            self.prev = self.seen = height
            self.gap = 0.0
            err = self.HOLD_M - height
            arriving = self.climb * err > 0.0 and abs(self.climb) > self.STILL
            if abs(self.climb) < 0.15 and not arriving:
                self.k += self.ADAPT * err * dt
                self.k = min(self.K_MAX, max(self.K_MIN, self.k))
            target = self.k + self.kp * err - self.BRAKE * self.climb
            target = min(self.CEILING, max(self.FLOOR, target))

        if self.cmd is None:
            self.cmd = min(self.CEILING, self.k0) if height is None else target
        delta = target - self.cmd
        limit = (self.SLEW_UP if delta >= 0.0 else self.SLEW_DOWN) * dt
        if abs(delta) > limit:
            delta = limit if delta > 0.0 else -limit
        self.cmd = min(self.CEILING, max(self.FLOOR, self.cmd + delta))
        return self.cmd


def wrap(angle):
    """The same angle between -pi and pi."""
    return atan2(sin(angle), cos(angle))


class VoltageScale:
    """Thrust multiplier that keeps the lift of one command the same as the pack sags.

    Motor speed follows command times pack voltage. Four hops on 2026-12-03
    put numbers on that product: about 7.2 held 0.30 m, 7.0 sank to 0.12 m
    (50 percent on a pack that had sagged to 14.0 V), and 7.45 to 7.55 shot
    up to 0.75 m (50 percent at 15.0 V). So the command is scaled by REF_V
    over the filtered pack voltage, and 50 percent from the altitude law is
    always a product of 7.35: enough to climb, less than the hops that
    overshot. A full pack therefore gets less than 50 percent and a sagging
    one gets more. The scale stays between LOW and HIGH. With no reading yet
    it is 1, and a reading that stops keeps its last value, so the thrust
    never steps.
    """

    REF_V = 14.7
    LOW = 0.90
    HIGH = 1.12
    TAU_S = 0.5
    MIN_V = 12.0
    MAX_V = 17.2

    def __init__(self):
        self.volts = None
        self.time = None

    def add(self, volts, now):
        """Take one pack voltage reading at time now (seconds)."""
        if not self.MIN_V <= volts <= self.MAX_V:
            return
        if self.volts is None:
            self.volts = float(volts)
        else:
            gain = 1.0 - exp(-max(now - self.time, 0.0) / self.TAU_S)
            self.volts += gain * (volts - self.volts)
        self.time = now

    @property
    def scale(self):
        if self.volts is None:
            return 1.0
        return min(self.HIGH, max(self.LOW, self.REF_V / self.volts))


class DuckMission:
    """Birdie search: still hover, one circle, face the duck, creep in, stop, land.

    The circle starts once the height has stayed near the hold height for
    SETTLE_S. A hop that never settles still circles after HOVER_S in the air.
    Any lock (code 1, 2 or 3) stops the circle. Code 3 means the duck is at
    the stopping distance: the drone faces it, holds still for STOP_S so the
    forward speed is gone, and then lands. On 2026-12-03 the only landing
    rule was a box 260 px tall, which a duck on the floor never reaches from
    0.3 m up, so the drone flew into the duck. Thrust stays with
    BirdieAltitude, and tilt stays with VelocityHold. Positive yaw rate
    turns left.
    """

    FLYING_M = 0.10
    HOVER_S = 8.0
    HOLD_M = 0.30
    SETTLE_BAND_M = 0.06
    SETTLE_S = 1.5
    LOST_RESET_S = 1.0
    DIP_S = 0.4
    SCAN_RATE = 0.45
    MAX_YAW_RATE = 0.18
    YAW_GAIN = 0.8
    FULL_TURN = tau
    REBASE_RAD = 0.50
    CENTER = 0.18
    CENTER_S = 0.4
    RETURN_STOP_RAD = 0.20
    APPROACH_MPS = 0.15
    STOP_S = 1.0
    DUCK_MAX_AGE_S = 0.8
    MAX_DT = 0.2

    def __init__(self, hold_m=None):
        # The sim holds 0.5 m (HOLD_HEIGHT_M in flight.py); birdie holds 0.30 m.
        if hold_m is not None:
            self.HOLD_M = float(hold_m)
        self.reset()

    def reset(self):
        self.phase = "hover"
        self.reason = ""
        self.credit = 0.0
        self.settled = 0.0
        self.lost = 0.0
        self.yaw_cmd = None
        self.prev_yaw = None
        self.turned = 0.0
        self.dwell = None
        self.scan_done = False
        self.best_error = None
        self.best_heading = None
        self.stopped = 0.0
        self.code, self.error = 0, 0.0
        self.center_y = self.box_h = 0.0  # where the duck is and how tall, for the trace

    def step(self, dt, height, yaw, duck=None, duck_age=0.0):
        """One tick. Returns (phase, yaw_cmd, yaw_rate, forward).

        height is the filtered height in metres, or None. yaw is the IMU yaw.
        duck is the nine detection fields, or None. duck_age is that sample's age.
        yaw_cmd is None during the still hover, so the caller keeps its heading.
        forward is the speed target in m/s. Phase "stop" is a hover in place
        before the landing. Phase "land" means descend now.
        """
        dt = min(max(dt, 0.0), self.MAX_DT)
        self.code, self.error = 0, 0.0
        self.center_y = self.box_h = 0.0
        if duck is not None and len(duck) >= 9 and duck_age <= self.DUCK_MAX_AGE_S:
            self.code, self.error = int(round(duck[8])), float(duck[4])
            self.center_y, self.box_h = float(duck[3]), float(duck[7])
        if self.phase == "land":
            return "land", self.yaw_cmd, 0.0, 0.0
        if self.phase == "stop":
            self.stopped += dt
            if self.stopped >= self.STOP_S:
                return self._land("duck is close")
            return self._fly("stop", 0.0, 0.0, dt, yaw)

        airborne = height is not None and height > self.FLYING_M
        self.lost = 0.0 if airborne else self.lost + dt

        if self.yaw_cmd is None:
            if airborne:
                self.credit += dt
            elif self.lost >= self.LOST_RESET_S:
                self.credit = 0.0
            if height is not None:
                near = abs(height - self.HOLD_M) <= self.SETTLE_BAND_M
                self.settled = self.settled + dt if near else 0.0
            if self.credit < self.HOVER_S and self.settled < self.SETTLE_S:
                return "hover", None, 0.0, 0.0
            self.yaw_cmd = self.prev_yaw = yaw
            self.turned = 0.0

        self.turned += wrap(yaw - self.prev_yaw)
        self.prev_yaw = yaw
        if self.lost >= self.DIP_S:
            self.dwell = None
            return self._fly("pause", 0.0, 0.0, dt, yaw)

        lock = self.code in (1, 2, 3)
        close = self.code == 3
        centered = lock and abs(self.error) <= self.CENTER
        toward = max(-self.MAX_YAW_RATE, min(self.MAX_YAW_RATE, -self.error * self.YAW_GAIN))

        if not self.scan_done:
            if lock and (self.best_error is None or abs(self.error) < self.best_error):
                self.best_error, self.best_heading = abs(self.error), yaw
            if centered:
                self.dwell = 0.0 if self.dwell is None else self.dwell + dt
                if self.dwell < self.CENTER_S:
                    return self._fly("center", toward, 0.0, dt, yaw)
                self.scan_done = True
            else:
                self.dwell = None
                # The fast circle runs only until the first lock.
                if self.best_heading is None:
                    if self.turned < self.FULL_TURN:
                        return self._fly("circle", self.SCAN_RATE, 0.0, dt, yaw)
                    return self._land("full circle and no duck")

        if centered:
            self.best_heading = yaw
            if close:
                self.stopped = 0.0
                return self._fly("stop", 0.0, 0.0, dt, yaw)
            return self._fly("approach", 0.0, self.APPROACH_MPS, dt, yaw)
        if lock:
            return self._fly("center", toward, 0.0, dt, yaw)
        remain = wrap(self.best_heading - yaw)
        if abs(remain) > self.RETURN_STOP_RAD:
            rate = max(-self.MAX_YAW_RATE, min(self.MAX_YAW_RATE, remain * self.YAW_GAIN))
            return self._fly("return", rate, 0.0, dt, yaw)
        return self._fly("center", 0.0, 0.0, dt, yaw)

    def _fly(self, phase, yaw_rate, forward, dt, yaw):
        """Advance the open-loop heading. It restarts at the body only when far from it."""
        self.phase = phase
        self.yaw_cmd = wrap(self.yaw_cmd + yaw_rate * dt)
        if abs(wrap(self.yaw_cmd - yaw)) > self.REBASE_RAD:
            self.yaw_cmd = yaw
        return phase, self.yaw_cmd, yaw_rate, forward

    def _land(self, reason):
        self.phase, self.reason = "land", reason
        return "land", self.yaw_cmd, 0.0, 0.0
