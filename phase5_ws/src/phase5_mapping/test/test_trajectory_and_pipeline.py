import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from phase5_mapping.core.trajectory import CubicProfile, choose_duration  # noqa: E402
from phase5_mapping.core.geometry import bearing_from_image_u  # noqa: E402


def test_cubic_rest_to_rest():
    D = 2.4
    p = CubicProfile(D / 2, 6.0)
    assert p.position(0) == 0 and p.position(6.0) == pytest.approx(1.2)
    assert p.velocity(0) == 0 and p.velocity(6.0) == 0
    assert p.position(3.0) == pytest.approx(0.6)
    # v_ref = (3D/T) tau (1 - tau)
    for t in (0.5, 2.0, 3.0, 4.7):
        tau = t / 6.0
        assert p.velocity(t) == pytest.approx(3 * D / 6.0 * tau * (1 - tau))
    assert p.peak_velocity == pytest.approx(p.velocity(3.0))
    # numeric derivative check
    h = 1e-5
    assert (p.position(2 + h) - p.position(2 - h)) / (2 * h) == pytest.approx(p.velocity(2), rel=1e-6)


def test_choose_duration_limits():
    T = choose_duration(1.2, v_max=0.3, a_max=0.3)
    p = CubicProfile(1.2, T)
    assert p.peak_velocity <= 0.3 + 1e-9 and p.peak_acceleration <= 0.3 + 1e-9


def test_image_bearing_sign():
    assert bearing_from_image_u(0.5, 96) == pytest.approx(0)
    assert bearing_from_image_u(0.2, 96) > 0       # left of centre -> left + bearing
    assert bearing_from_image_u(0.0, 96) == pytest.approx(48.0)


def test_full_simulated_pipeline(tmp_path):
    from phase5_mapping.tools.simulate_cli import simulate_trial
    from phase5_mapping.core.report import build_report
    for i in (1, 2):
        r = simulate_trial(str(tmp_path), i, 2.4, 0.6, -0.45, seed=i)
        assert r["distances"]["d23"] == pytest.approx(1.05, abs=0.01)
    md, trials, ps, ds = build_report(str(tmp_path), str(tmp_path / "report"))
    assert os.path.exists(md) and ps["23"]["n"] == 2
    assert all(math.isfinite(t["odom_travel"]) for t in trials)
