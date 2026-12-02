"""Tests fuer das S-Kurven-Profil (laufen mit pytest bzw. colcon test, ohne ROS)."""

import math

import pytest

from mini_farmbot_tasks.motion_profile import build_trajectory, make_scurve

STEPS_PER_METER = [12126.1, 20371.8, 266666.7]


def test_long_move_reaches_constant_step_rate():
    profile = make_scurve(length=5000.0, rate=1000.0, ramp_time=0.3)
    assert profile.peak_rate == pytest.approx(1000.0)
    # Weg = Spitze * (Rampe + konstant) -> konstant = 5 s - 0.3 s
    assert profile.cruise_time == pytest.approx(4.7)
    assert profile.total_time == pytest.approx(5.3)
    assert profile.sample(2.0)[1] == pytest.approx(1000.0)   # Mitte: konstante Geschwindigkeit


def test_start_and_end_are_smooth():
    profile = make_scurve(length=5000.0, rate=1000.0, ramp_time=0.3)
    for t in (0.0, profile.total_time):
        _, v, a = profile.sample(t)
        assert v == pytest.approx(0.0, abs=1e-9)
        assert a == pytest.approx(0.0, abs=1e-9)
    assert profile.sample(profile.total_time)[0] == pytest.approx(5000.0)


def test_profile_is_continuous_and_monotonic():
    profile = make_scurve(length=3000.0, rate=1000.0, ramp_time=0.3)
    previous = profile.sample(0.0)
    steps = 3000
    for k in range(1, steps + 1):
        t = profile.total_time * k / steps
        current = profile.sample(t)
        assert current[0] >= previous[0] - 1e-9                 # faehrt nie rueckwaerts
        assert abs(current[0] - previous[0]) < 2.0              # Weg stetig
        assert abs(current[1] - previous[1]) < 10.0             # Geschwindigkeit stetig
        assert current[1] <= 1000.0 + 1e-9                      # nie ueber der Schrittrate
        previous = current


def test_short_move_uses_lower_peak_without_cruise():
    profile = make_scurve(length=100.0, rate=1000.0, ramp_time=0.3)
    assert profile.cruise_time == 0.0
    assert profile.peak_rate == pytest.approx(100.0 / 0.3)
    assert profile.sample(profile.total_time)[0] == pytest.approx(100.0)


def test_longer_duration_slows_down_shorter_is_ignored():
    slow = make_scurve(length=1000.0, rate=1000.0, ramp_time=0.3, duration=5.0)
    assert slow.total_time == pytest.approx(5.0)
    assert slow.peak_rate < 1000.0
    fast = make_scurve(length=1000.0, rate=1000.0, ramp_time=0.3, duration=0.5)
    assert fast.total_time == pytest.approx(1.3)                # natuerliche Dauer, nicht kuerzer


def test_trajectory_axes_are_synchronized_and_leading_axis_runs_at_step_rate():
    start, target = [0.0, 0.0, 0.0], [0.10, 0.05, 0.02]
    traj = build_trajectory(start, target, STEPS_PER_METER, step_rate=1000.0, ramp_time=0.3,
                            sample_period=0.05)
    assert traj.leading_axis == 2                               # Z hat die meisten Schritte
    assert traj.positions[-1] == pytest.approx(target)
    assert traj.velocities[-1] == pytest.approx([0.0, 0.0, 0.0])
    # Gerade Linie: Verhaeltnis der Wege bleibt an jedem Punkt gleich
    for pos in traj.positions:
        assert pos[0] * 0.05 == pytest.approx(pos[1] * 0.10, abs=1e-12)
    # Fuehrende Achse im konstanten Teil: 1000 Schritte/s
    peak_steps_per_s = max(abs(v[2]) for v in traj.velocities) * STEPS_PER_METER[2]
    assert peak_steps_per_s == pytest.approx(1000.0, rel=1e-6)
    # Zeitstempel steigen, Abstand ca. sample_period
    gaps = [b - a for a, b in zip([0.0] + traj.times, traj.times)]
    assert all(0.0 < g <= 0.05 + 1e-9 for g in gaps)


def test_no_motion():
    traj = build_trajectory([0.1, 0.1, 0.0], [0.1, 0.1, 0.0], STEPS_PER_METER, 1000.0, 0.3, 0.05)
    assert traj.profile.length == 0.0
    assert math.isclose(traj.positions[-1][0], 0.1)
