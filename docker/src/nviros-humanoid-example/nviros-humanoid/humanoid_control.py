"""Pure-python control helpers for the Isaac Sim humanoid teleop/patrol script.

Standard library only (math, dataclasses, time): this module is imported by
``warehouse_humanoid_ros2_teleop.py`` inside Isaac Sim and unit-tested on hosts
where neither numpy nor Isaac Sim exists.

Contents:
- CommandLimits / CommandFilter: clamp, deadband, slew-rate limit and watchdog a
  (vx, vy, wz) velocity command.
- FallDetector: detects a fallen humanoid from the base height and body tilt.
- RealTimePacer: sleeps so the simulation never runs faster than wall time.
- RtfMeter: real-time factor over a sliding window, for periodic logging.
- FrameClock: fixed-rate frame scheduling in simulation time without drift.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from collections import deque


def _clamp(value: float, lo: float, hi: float) -> float:
    if value < lo:
        return lo
    if value > hi:
        return hi
    return value


def _finite_or_zero(value) -> float:
    """``value`` as a float, or 0.0 when it is not a finite number."""
    try:
        number = float(value)
    except (TypeError, ValueError):
        return 0.0
    return number if math.isfinite(number) else 0.0


def _slew(current: float, target: float, max_delta: float) -> float:
    """Move ``current`` toward ``target`` by at most ``max_delta``."""
    if max_delta < 0.0:
        max_delta = 0.0
    if target > current:
        return min(target, current + max_delta)
    if target < current:
        return max(target, current - max_delta)
    return target


@dataclass
class CommandLimits:
    """Limits applied to a raw (vx, vy, wz) command."""

    vx_min: float = 0.0
    vx_max: float = 0.8
    vy_max: float = 0.0
    wz_max: float = 0.6
    ax_max: float = 0.5  # linear acceleration limit [m/s^2]
    alpha_max: float = 1.0  # angular acceleration limit [rad/s^2]
    deadband_v: float = 0.05  # linear commands below this are treated as 0
    deadband_w: float = 0.05  # angular commands below this are treated as 0
    watchdog_s: float = 0.5  # a target older than this decays to zero


class CommandFilter:
    """Clamp/deadband a velocity target, then slew toward it and watch the clock.

    Typical use from a physics callback::

        filt.set_target(vx, vy, wz, now)      # every tick, target refreshed
        vx_out, vy_out, wz_out = filt.update(dt, now)
    """

    def __init__(self, limits: CommandLimits | None = None):
        self.limits = limits if limits is not None else CommandLimits()
        self._target = (0.0, 0.0, 0.0)
        self._target_time: float | None = None
        self._out = (0.0, 0.0, 0.0)

    @property
    def target(self) -> tuple[float, float, float]:
        return self._target

    @property
    def output(self) -> tuple[float, float, float]:
        return self._out

    def set_target(self, vx: float, vy: float, wz: float, now: float) -> None:
        lim = self.limits
        # A non-finite command (nan/inf from a bad publisher) means "stop", never
        # propagate it into the filter.
        vx = _finite_or_zero(vx)
        vy = _finite_or_zero(vy)
        wz = _finite_or_zero(wz)

        # Deadband first so tiny jitter from a teleop stick becomes a clean stop.
        if abs(vx) < lim.deadband_v:
            vx = 0.0
        if abs(vy) < lim.deadband_v:
            vy = 0.0
        if abs(wz) < lim.deadband_w:
            wz = 0.0

        vx = _clamp(vx, lim.vx_min, lim.vx_max)
        vy = _clamp(vy, -lim.vy_max, lim.vy_max)
        wz = _clamp(wz, -lim.wz_max, lim.wz_max)

        self._target = (vx, vy, wz)
        self._target_time = float(now)

    def update(self, dt: float, now: float) -> tuple[float, float, float]:
        lim = self.limits
        tx, ty, tz = self._target

        if self._target_time is None or (float(now) - self._target_time) > lim.watchdog_s:
            # No fresh target: decay toward zero at the normal slew rate.
            tx = ty = tz = 0.0

        if dt is None or dt <= 0.0:
            return self._out

        step_v = lim.ax_max * float(dt)
        step_w = lim.alpha_max * float(dt)
        ox = _slew(self._out[0], tx, step_v)
        oy = _slew(self._out[1], ty, step_v)
        oz = _slew(self._out[2], tz, step_w)
        self._out = (ox, oy, oz)
        return self._out

    def reset(self) -> None:
        self._target = (0.0, 0.0, 0.0)
        self._target_time = None
        self._out = (0.0, 0.0, 0.0)


class FallDetector:
    """Detect a fallen humanoid from base height and body tilt.

    ``quat_wxyz`` is the base orientation as (w, x, y, z); the tilt is the angle
    between the body z-axis and the world z-axis.
    """

    def __init__(self, min_height: float = 0.6, max_tilt_deg: float = 45.0):
        self.min_height = float(min_height)
        self.max_tilt_deg = float(max_tilt_deg)

    def is_fallen(self, base_z: float, quat_wxyz) -> bool:
        try:
            z = float(base_z)
        except (TypeError, ValueError):
            return True
        if not math.isfinite(z):
            return True
        if z < self.min_height:
            return True
        tilt = self.tilt_deg(quat_wxyz)
        if tilt is None or not math.isfinite(tilt):
            return True
        return tilt > self.max_tilt_deg

    @staticmethod
    def tilt_deg(quat_wxyz) -> float | None:
        """Tilt of the body z-axis from world z, in degrees (None if invalid)."""
        try:
            w, x, y, z = (float(v) for v in quat_wxyz[:4])
        except (TypeError, ValueError):
            return None
        norm = math.sqrt(w * w + x * x + y * y + z * z)
        if norm < 1e-9:
            return None
        w, x, y, z = w / norm, x / norm, y / norm, z / norm
        # Rotation matrix (w, x, y, z); r22 is the body z-axis z component.
        r22 = 1.0 - 2.0 * (x * x + y * y)
        r22 = _clamp(r22, -1.0, 1.0)
        return math.degrees(math.acos(r22))


class RealTimePacer:
    """Return how long to sleep to keep simulation time from outrunning real time.

    The first call anchors the pacer (or call :meth:`start` explicitly). When the
    simulation is behind wall time the result is 0.0. ``realtime_speed`` is the
    target simulation speed relative to real time (1.0 = as fast as real time).
    If the simulation falls more than ``max_lag`` seconds behind wall time (a
    stalled frame), the pacer re-anchors instead of trying to catch up.
    """

    def __init__(self, realtime_speed: float = 1.0, max_lag: float = 0.25):
        self.realtime_speed = float(realtime_speed)
        self.max_lag = float(max_lag)
        self._origin: tuple[float, float] | None = None

    def start(self, sim_t: float, wall_t: float) -> None:
        self._origin = (float(sim_t), float(wall_t))

    def sleep_needed(self, sim_t: float, wall_t: float) -> float:
        now_sim = float(sim_t)
        now_wall = float(wall_t)
        if self._origin is None:
            self.start(now_sim, now_wall)
            return 0.0
        sim0, wall0 = self._origin
        ahead = (now_sim - sim0) - (now_wall - wall0) * self.realtime_speed
        if ahead < -self.max_lag:
            # Far behind wall time: re-anchor so we do not burst frames to catch up.
            self.start(now_sim, now_wall)
            return 0.0
        return ahead if ahead > 0.0 else 0.0


class RtfMeter:
    """Real-time factor (sim seconds per wall second) over a sliding window."""

    def __init__(self, window_s: float = 10.0):
        self.window_s = float(window_s)
        self._samples: deque[tuple[float, float]] = deque()
        self._rtf: float | None = None

    @property
    def value(self) -> float | None:
        return self._rtf

    def update(self, sim_t: float, wall_t: float) -> float | None:
        sim_t = float(sim_t)
        wall_t = float(wall_t)
        self._samples.append((sim_t, wall_t))
        cutoff = wall_t - self.window_s
        # Keep at least one sample; drop the ones outside the window.
        while len(self._samples) > 1 and self._samples[0][1] < cutoff:
            self._samples.popleft()
        sim0, wall0 = self._samples[0]
        dw = wall_t - wall0
        if dw > 1e-9:
            self._rtf = (sim_t - sim0) / dw
        return self._rtf


class FrameClock:
    """Fixed-rate schedule in simulation time, with no drift accumulation.

    ``due(sim_t)`` tells you whether to render/publish now; ``mark(sim_t)``
    schedules the next frame at the previous due time plus one period. If the
    caller is more than a period behind, the schedule skips ahead instead of
    firing a burst of frames.
    """

    def __init__(self, hz: float):
        if hz <= 0.0:
            raise ValueError(f"FrameClock rate must be positive, got {hz!r}")
        self.hz = float(hz)
        self.period = 1.0 / self.hz
        self._t0: float | None = None
        self._k = 0
        self._next: float | None = None

    @property
    def next_due(self) -> float | None:
        return self._next

    def due(self, sim_t: float) -> bool:
        if self._next is None:
            return True
        return float(sim_t) + 1e-9 >= self._next

    def mark(self, sim_t: float) -> None:
        sim_t = float(sim_t)
        if self._t0 is None:
            self._t0 = sim_t
            self._k = 1
            self._next = self._t0 + self.period
            return

        k = self._k + 1
        nxt = self._t0 + k * self.period
        if nxt < sim_t - 1e-9:
            # More than one period behind: skip ahead to the next future slot.
            k = int(math.floor((sim_t - self._t0) / self.period)) + 1
            nxt = self._t0 + k * self.period
        self._k = k
        self._next = nxt


def monotonic() -> float:
    """Wall-clock helper (kept here so the callers do not import time twice)."""
    return time.monotonic()
