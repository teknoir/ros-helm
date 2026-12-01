import math

import pytest

from humanoid_control import (
    CommandFilter,
    CommandLimits,
    FallDetector,
    FrameClock,
    RealTimePacer,
    RtfMeter,
)


# -- CommandFilter -----------------------------------------------------------
def test_clamp_to_limits_and_vy_zero():
    filt = CommandFilter(CommandLimits())  # vy_max 0 by default
    filt.set_target(2.0, 1.0, 2.0, now=0.0)
    assert filt.target == pytest.approx((0.8, 0.0, 0.6))


def test_negative_vx_clamped_to_vx_min():
    filt = CommandFilter(CommandLimits())
    filt.set_target(-0.5, 0.0, -2.0, now=0.0)
    assert filt.target[0] == 0.0
    assert filt.target[2] == pytest.approx(-0.6)


def test_deadband_zeroes_small_commands():
    filt = CommandFilter(CommandLimits(vy_max=0.4))
    filt.set_target(0.03, 0.01, 0.02, now=0.0)
    assert filt.target == (0.0, 0.0, 0.0)
    filt.set_target(0.2, 0.1, 0.3, now=0.0)
    assert filt.target == pytest.approx((0.2, 0.1, 0.3))


def test_slew_limits_per_dt():
    filt = CommandFilter(CommandLimits(ax_max=0.5, alpha_max=1.0))
    filt.set_target(0.8, 0.0, 0.6, now=0.0)
    vx, vy, wz = filt.update(0.1, now=0.0)
    assert (vx, vy, wz) == pytest.approx((0.05, 0.0, 0.1))
    vx, vy, wz = filt.update(0.2, now=0.0)
    assert (vx, vy, wz) == pytest.approx((0.15, 0.0, 0.3))
    # eventually reaches the target and stays there while refreshed
    for _ in range(400):
        out = filt.update(0.01, now=0.0)
    assert out == pytest.approx((0.8, 0.0, 0.6))


def test_watchdog_decays_to_zero():
    filt = CommandFilter(CommandLimits(watchdog_s=0.5))
    filt.set_target(0.5, 0.0, 0.0, now=0.0)
    vx, _, _ = filt.update(0.1, now=0.1)
    assert vx == pytest.approx(0.05)
    # last target is older than the watchdog -> target becomes zero
    t = 0.1
    for _ in range(100):
        t += 0.01
        vx, _, _ = filt.update(0.01, now=t)
    assert vx == pytest.approx(0.0)


def test_no_update_without_target_is_zero():
    filt = CommandFilter()
    assert filt.update(0.1, now=0.0) == (0.0, 0.0, 0.0)


def test_reset_clears_output_and_target():
    filt = CommandFilter()
    filt.set_target(0.5, 0.0, 0.3, now=0.0)
    filt.update(0.5, now=0.0)
    assert filt.output != (0.0, 0.0, 0.0)
    filt.reset()
    assert filt.output == (0.0, 0.0, 0.0)
    assert filt.target == (0.0, 0.0, 0.0)
    assert filt.update(0.1, now=0.0) == (0.0, 0.0, 0.0)


# -- FallDetector ------------------------------------------------------------
def test_fall_detector_upright():
    detector = FallDetector()
    assert detector.is_fallen(1.2, (1.0, 0.0, 0.0, 0.0)) is False


def test_fall_detector_tilted():
    detector = FallDetector(max_tilt_deg=45.0)
    half = math.radians(45.0)
    # 90 degrees about x: body z-axis is horizontal
    assert detector.is_fallen(1.2, (math.cos(half), math.sin(half), 0.0, 0.0)) is True
    # 30 degrees about x is below the threshold
    quarter = math.radians(15.0)
    assert detector.is_fallen(1.2, (math.cos(quarter), math.sin(quarter), 0.0, 0.0)) is False


def test_fall_detector_low_base():
    detector = FallDetector(min_height=0.6)
    assert detector.is_fallen(0.3, (1.0, 0.0, 0.0, 0.0)) is True


def test_fall_detector_invalid_quaternion():
    detector = FallDetector()
    assert detector.is_fallen(1.2, (0.0, 0.0, 0.0, 0.0)) is True


# -- FrameClock --------------------------------------------------------------
def test_frame_clock_due_and_no_drift():
    clock = FrameClock(10.0)  # 0.1 s period
    assert clock.due(0.0) is True
    clock.mark(0.0)
    assert clock.next_due == pytest.approx(0.1)
    assert clock.due(0.05) is False
    assert clock.due(0.1) is True
    clock.mark(0.1)
    assert clock.next_due == pytest.approx(0.2)
    # marks slightly late must not accumulate drift
    for k in range(2, 102):
        t = k * 0.1 + 0.003
        assert clock.due(t) is True
        clock.mark(t)
    assert clock.next_due == pytest.approx(10.2)


def test_frame_clock_skips_ahead_when_late():
    clock = FrameClock(10.0)
    clock.mark(0.0)
    clock.mark(0.42)  # more than one period behind 0.1
    assert clock.next_due == pytest.approx(0.5)
    assert clock.due(0.49) is False
    assert clock.due(0.5) is True


def test_frame_clock_rejects_non_positive_rate():
    with pytest.raises(ValueError):
        FrameClock(0.0)


# -- Pacing / RTF ------------------------------------------------------------
def test_pacer_sleeps_only_when_ahead():
    pacer = RealTimePacer()
    assert pacer.sleep_needed(0.0, 100.0) == pytest.approx(0.0)  # anchors
    assert pacer.sleep_needed(0.5, 100.1) == pytest.approx(0.4)
    assert pacer.sleep_needed(0.2, 100.3) == pytest.approx(0.0)


def test_pacer_reanchors_when_far_behind():
    pacer = RealTimePacer()
    assert pacer.sleep_needed(0.0, 0.0) == pytest.approx(0.0)  # anchors at (0, 0)
    assert pacer.sleep_needed(1.0, 6.0) == pytest.approx(0.0)  # > max_lag behind: re-anchor
    assert pacer.sleep_needed(1.5, 6.1) == pytest.approx(0.4)  # 0.5 sim s in 0.1 wall s


def test_rtf_meter_over_window():
    meter = RtfMeter(window_s=5.0)
    result = None
    for i in range(0, 11):
        result = meter.update(sim_t=0.5 * i, wall_t=float(i))
    assert result == pytest.approx(0.5)
    assert meter.value == pytest.approx(0.5)
