"""Nonblocking body commands. No odometry, world pose, planner or delivery logic."""
from dataclasses import dataclass
from math import isfinite
from numbers import Real
from threading import RLock
from typing import Tuple

ZERO = (0.0, 0.0, 0.0)


@dataclass(frozen=True)
class Limits:
    frame: str = "base_link"
    vx: float = 0.20                 # m/s
    vy: float = 0.14                 # m/s
    wz: float = 0.70                 # rad/s
    refresh_s: float = 0.02
    timeout_s: float = 0.20
    ramp_s: float = 0.55             # rest to one full axis
    max_duration_s: float = 60.0
    multi_axis: bool = True
    hold_s: float = 1.
    stopped_v_mps: float = .02
    stopped_w_radps: float = .10
    actions: Tuple[str, ...] = ("forward", "backward", "strafe_left", "strafe_right",
                               "turn_left", "turn_right")


LIMITS = Limits()


@dataclass(frozen=True)
class Decision:
    """Local command decision, not a measurement or an acknowledgement."""
    state: str
    target: Tuple[float, float, float]
    stamp: float
    reason: str = ""


def finite(value):
    if isinstance(value, bool) or not isinstance(value, Real):
        return False
    try:
        return isfinite(float(value))
    except (OverflowError, ValueError, TypeError):
        return False


def limit(velocity):
    """Scale the entire vector into the per-axis L1 budget, even for huge inputs."""
    peak = max(map(abs, velocity))
    if peak == 0:
        return ZERO, False
    unit = tuple(v / peak for v in velocity)
    allowed = 1.0 / sum(abs(v) / m for v, m in zip(unit, (LIMITS.vx, LIMITS.vy, LIMITS.wz)))
    if peak <= allowed:
        return velocity, False
    return tuple(v * allowed for v in unit), True


class Lite3Motion:
    """Create after rospy.init_node in the private simulation. One publisher per robot.

    Calling with duration=None sends one expiring sample. A positive duration enables
    local renewals until its deadline. A new call replaces the entire previous action.
    The driver's separate timeout covers lost publishers and process failures.
    """
    def __init__(self, link=None):
        if link is None:
            from .ros_link import SimulationLink
            link = SimulationLink()
        self._link = link
        self._lock = RLock()
        self._closed = False
        self._timed = None
        self._sim, self._progress = link.clock()
        self._last = Decision("stopping", ZERO, self._sim, "initial")
        link.attach(self._tick, self.close)

    @staticmethod
    def capabilities():
        return LIMITS

    def status(self):
        """Return a fresh copy of the last driver sample and the local decision."""
        with self._lock:
            out = self._link.snapshot()
            out.update(last_command=self._last, closed=self._closed,
                       ready=not self._closed and self._link.ready())
            return out

    def _clock(self):
        now, wall = self._link.clock()
        jump = now < self._sim or now - self._sim > LIMITS.timeout_s
        stalled = wall - self._progress >= LIMITS.timeout_s
        if now != self._sim:
            self._progress = wall
        self._sim = now
        return now, jump or stalled

    def _cancel(self, state, why):
        self._timed = None
        self._last = Decision(state, ZERO, self._sim, why)
        if not self._closed:
            self._link.send(self._sim, ZERO)
        return self._last

    def _tick(self):
        # The lock serializes renewals and replacements, including a simultaneous stop.
        with self._lock:
            if self._closed:
                return
            now, stale = self._clock()
            if self._timed is None:
                return
            deadline, sent, velocity, epoch = self._timed
            if self._link.snapshot()["epoch"] != epoch:
                self._cancel("stopping", "driver_reset")
            elif stale or not self._link.ready() or now - sent >= LIMITS.timeout_s:
                self._cancel("stopping", "lost_clock_or_connection")
            elif now >= deadline:
                self._cancel("stopping", "duration")
            elif now - sent >= LIMITS.refresh_s - 1e-9:
                self._link.send(now, velocity)
                self._timed = (deadline, now, velocity, epoch)

    def set_velocity(self, vx, vy, wz, duration=None):
        """Signed base_link (m/s, m/s, rad/s). Duration in simulation seconds."""
        return self._submit((vx, vy, wz), duration)

    def _submit(self, values, duration, invalid=False):
        with self._lock:
            now, stale = self._clock()
            self._timed = None
            if self._closed:
                return self._cancel("rejected", "closed")
            if invalid or not all(finite(v) for v in values):
                return self._cancel("rejected", "invalid_velocity")
            if duration is not None and not (finite(duration) and
                    LIMITS.refresh_s <= duration <= LIMITS.max_duration_s):
                return self._cancel("rejected", "invalid_duration")
            raw = tuple(map(float, values))
            if raw == ZERO:
                return self._cancel("stopping", "stop")
            if stale or not finite(now) or now <= 0 or not self._link.ready():
                return self._cancel("rejected", "clock_or_driver_unavailable")
            target, limited = limit(raw)
            # The driver checks the original vector independently at the wire boundary.
            epoch = self._link.snapshot()["epoch"]
            self._link.send(now, raw)
            if duration is not None:
                self._timed = (now + float(duration), now, raw, epoch)
            self._last = Decision("limited" if limited else "applied", target, now)
            return self._last

    def stop(self):
        """Cancel all renewals now. Physical stopping continues in the joint driver."""
        return self.set_velocity(*ZERO)

    def _axis(self, index, sign, speed, duration):
        bad = not finite(speed) or speed < 0
        velocity = list(ZERO)
        if not bad:
            velocity[index] = sign * float(speed)
        return self._submit(velocity, duration, bad)

    def forward(self, speed, duration=None):
        return self._axis(0, 1, speed, duration)

    def backward(self, speed, duration=None):
        return self._axis(0, -1, speed, duration)

    def strafe_left(self, speed, duration=None):
        return self._axis(1, 1, speed, duration)

    def strafe_right(self, speed, duration=None):
        return self._axis(1, -1, speed, duration)

    def turn_left(self, speed, duration=None):
        return self._axis(2, 1, speed, duration)

    def turn_right(self, speed, duration=None):
        return self._axis(2, -1, speed, duration)

    def close(self):
        with self._lock:
            if self._closed:
                return
            self._clock()
            try:
                self._cancel("stopping", "close")
            finally:
                self._closed = True
                self._link.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
