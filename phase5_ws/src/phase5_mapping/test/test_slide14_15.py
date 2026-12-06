"""Reproduces the worked filter examples of Lecture 14B:
slide 14 (one reading from Stop 1), A6 (the second reading, from Stop 2),
A5 (the first d^2), and slide 15 (spread after 1, 10, 100 frames a stop).
Run: python3 -m pytest test/ -v   (or: colcon test --packages-select phase5_mapping)
"""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from phase5_mapping.core.ekf import ScalarBearingEKF, run_two_stop_filter  # noqa: E402
from phase5_mapping.core.geometry import (predicted_bearing, planned_bearings,  # noqa: E402
                                          tag_distances)

D, S, R = 2.400, 1.200, 0.000004


def test_slide14_one_reading():
    z = round(math.radians(14.095 - 0.0), 4)       # slide 14: z = 0.2460 rad
    assert z == pytest.approx(0.2460, abs=1e-4)
    f = ScalarBearingEKF(y_hat=0.500, P=0.09, R=R)
    h, H, q = f.predict(0.500, D)
    assert q == pytest.approx(6.0100, abs=1e-4)
    assert h == pytest.approx(0.205395, abs=1e-6)
    assert H == pytest.approx(0.399334, abs=1e-6)
    rec = f.update(z, D, stop=1, frame=0)
    assert rec.e == pytest.approx(0.040605, abs=1e-6)
    assert rec.S == pytest.approx(0.014356, abs=1e-6)
    assert rec.K == pytest.approx(2.5035, abs=1e-4)
    assert f.y_hat == pytest.approx(0.6017, abs=1e-4)
    assert math.sqrt(f.P) * 1000 == pytest.approx(5.0, abs=0.1)     # spread 5.0 mm
    # substitute back
    assert predicted_bearing(f.y_hat, D, 0.0) == pytest.approx(0.245627, abs=2e-6)
    assert z - predicted_bearing(f.y_hat, D, 0.0) == pytest.approx(0.000373, abs=2e-6)
    # A5: first reading d^2 = 0.115 -> use it
    assert rec.d2 == pytest.approx(0.115, abs=1e-3)
    assert rec.accepted


def test_A6_second_reading_from_stop2():
    f = ScalarBearingEKF(y_hat=0.500, P=0.09, R=R)
    f.update(round(math.radians(14.095), 4), D)       # slide 14, carried forward
    assert f.y_hat == pytest.approx(0.6017, abs=1e-4)  # A6 start: 0.6017 (unrounded)
    assert f.P == pytest.approx(0.000025, abs=1.5e-6)
    z = round(math.radians(26.528), 4)                # 0.4630
    assert z == pytest.approx(0.4630, abs=1e-4)
    h, H, q = f.predict(f.y_hat, D - S)
    assert q == pytest.approx(1.8020, abs=1e-4)
    assert h == pytest.approx(0.464749, abs=2e-6)
    assert H == pytest.approx(0.665932, abs=2e-6)
    rec = f.update(z, D - S, stop=2)
    assert rec.e == pytest.approx(-0.001749, abs=2e-6)
    assert rec.S == pytest.approx(0.00001512, abs=2e-8)
    assert rec.K == pytest.approx(1.1044, abs=1e-3)
    assert f.y_hat == pytest.approx(0.5997, abs=1e-4)
    assert math.sqrt(f.P) * 1000 == pytest.approx(2.58, abs=0.02)


@pytest.mark.parametrize("n, sp2, sp3, sp23", [(1, 2.57, 2.40, 3.52),
                                               (10, 0.82, 0.76, 1.11),
                                               (100, 0.26, 0.24, 0.35)])
def test_slide15_spread_vs_frames(n, sp2, sp3, sp23):
    """Noise-free readings of the true layout, n frames at each stop."""
    y2, y3 = 0.600, -0.450
    z2a, z2b = [math.atan(y2 / D)] * n, [math.atan(y2 / (D - S))] * n
    z3a, z3b = [math.atan(y3 / D)] * n, [math.atan(y3 / (D - S))] * n
    f2 = run_two_stop_filter(z2a, z2b, D, S, 0.500, 0.09, R)
    f3 = run_two_stop_filter(z3a, z3b, D, S, -0.400, 0.09, R)
    d = tag_distances(f2.y_hat, f2.P, f3.y_hat, f3.P)
    assert f2.spread * 1000 == pytest.approx(sp2, rel=0.03)
    assert f3.spread * 1000 == pytest.approx(sp3, rel=0.03)
    assert d["s23"] * 1000 == pytest.approx(sp23, rel=0.03)
    if n >= 10:
        assert f2.y_hat == pytest.approx(0.6000, abs=1e-4)
        assert f3.y_hat == pytest.approx(-0.4500, abs=1e-4)
        assert d["d23"] == pytest.approx(1.0500, abs=1e-4)
    assert f2.n_p_not_falling == 0 and f3.n_p_not_falling == 0


def test_A14_planned_bearings():
    pb = planned_bearings(D, 0.600, -0.450)
    assert pb["stop1"]["2"] == pytest.approx(14.036, abs=1e-3)
    assert pb["stop1"]["3"] == pytest.approx(-10.620, abs=1e-3)
    assert pb["stop2"]["2"] == pytest.approx(26.565, abs=1e-3)
    assert pb["stop2"]["3"] == pytest.approx(-20.556, abs=1e-3)


def test_gate_rejects_misread():
    f = ScalarBearingEKF(y_hat=0.6, P=0.000025, R=R)
    rec = f.update(math.atan(0.6 / D) + 0.05, D)      # a misread marker
    assert not rec.accepted and f.n_rejected == 1
    assert f.y_hat == 0.6


def test_R_zero_forbidden():
    with pytest.raises(ValueError):
        ScalarBearingEKF(y_hat=0.5, P=0.09, R=0.0)
