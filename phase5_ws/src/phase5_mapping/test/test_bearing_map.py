"""Checks of the triangulation, uncertainty and Kalman-step code in core/bearing_map.py
against hand-computed reference values."""
import math

import numpy as np
import pytest

from phase5_mapping.core.bearing_map import (triangulate, sigmas, initial_covariance,
                                             covariance_ok, kf_step, ellipse_95)

D = math.radians


def test_triangulation_tag_B_centre_run():
    b1, b2 = math.atan2(0.4, 2.3), math.atan2(0.4, 0.8)
    assert math.degrees(b1) == pytest.approx(9.8658, abs=5e-5)
    assert math.degrees(b2) == pytest.approx(26.5651, abs=5e-5)
    tr = triangulate((0.0, 0.0), b1, (1.5, 0.0), b2)
    assert tr.ok
    assert math.degrees(tr.gamma) == pytest.approx(16.6992, abs=5e-5)
    assert tr.sin_gamma == pytest.approx(0.287348, abs=5e-7)
    assert tr.t1 == pytest.approx(2.334524, abs=5e-7)
    assert tr.m[0] == pytest.approx(2.300000, abs=5e-7)
    assert tr.m[1] == pytest.approx(0.400000, abs=5e-7)
    al, ac, w1, w2 = sigmas(tr.r1, tr.r2, tr.gamma, 0.020)
    assert (w1, w2) == (pytest.approx(0.04669, abs=5e-6), pytest.approx(0.01789, abs=5e-6))
    assert al == pytest.approx(0.1740, abs=5e-5)
    assert ac == pytest.approx(0.0167, abs=5e-5)
    assert math.degrees(tr.psi) == pytest.approx(18.22, abs=5e-3)


def test_tag_A_on_the_path_has_no_intersection():
    tr = triangulate((0.0, 0.0), 0.0, (1.5, 0.0), 0.0)
    assert not tr.ok and tr.gamma == 0.0 and tr.sin_gamma == 0.0


@pytest.mark.parametrize("p, tag, gamma, along, across", [
    ("B", (2.1, -0.3), 18.4349, 0.141, 0.013),
])
def test_reference_table_tag_C(p, tag, gamma, along, across):
    b1, b2 = math.atan2(tag[1], tag[0]), math.atan2(tag[1], tag[0] - 1.5)
    tr = triangulate((0, 0), b1, (1.5, 0), b2)
    a, c, *_ = sigmas(tr.r1, tr.r2, tr.gamma, 0.020)
    assert math.degrees(tr.gamma) == pytest.approx(gamma, abs=5e-5)
    assert a == pytest.approx(along, abs=5e-4) and c == pytest.approx(across, abs=5e-4)


def test_part_C_tag_A_from_two_marks():
    pL, pR = (0.0, -0.6), (0.0, 0.6)
    phiL, phiR = math.atan2(0.6, 2.0), math.atan2(-0.6, 2.0)
    tr = triangulate(pL, phiL, pR, phiR)
    a, c, *_ = sigmas(tr.r1, tr.r2, tr.gamma, 0.020)
    assert math.degrees(tr.gamma) == pytest.approx(33.3985, abs=5e-4)
    assert tr.m == (pytest.approx(2.0, abs=1e-9), pytest.approx(0.0, abs=1e-9))
    assert a == pytest.approx(0.107, abs=5e-4) and c == pytest.approx(0.030, abs=5e-4)


def test_worked_kalman_iteration_six_decimals():
    """Page 10, steps D6-D24, to six decimal places."""
    m = (2.395, 0.431)                                     # D6
    R = 0.020 ** 2                                         # D7
    assert R == pytest.approx(0.000400, abs=1e-12)
    # D8-D9 from the unrounded Part B triangulation of B (the printed 0.1740 / 0.0167 / 18.22 are rounded)
    tr = triangulate((0, 0), math.atan2(0.4, 2.3), (1.5, 0), math.atan2(0.4, 0.8))
    al, ac, *_ = sigmas(tr.r1, tr.r2, tr.gamma, 0.020)
    P = initial_covariance(al, ac, tr.psi)
    assert P[0, 0] == pytest.approx(0.027347, abs=5e-7)
    assert P[0, 1] == pytest.approx(0.008907, abs=5e-7)
    assert P[1, 1] == pytest.approx(0.003210, abs=5e-7)
    assert covariance_ok(P)                                # D10
    assert P[0, 0] * P[1, 1] - P[0, 1] ** 2 == pytest.approx(0.00000845, abs=5e-9)
    mn, Pn, r = kf_step(m, P, (0.750, 0.000, 0.000), 0.252554, R)
    assert (r.dx, r.dy) == (pytest.approx(1.645000, abs=5e-7), pytest.approx(0.431000, abs=5e-7))
    assert r.q == pytest.approx(2.891786, abs=5e-7)                       # D13
    assert r.h == pytest.approx(0.256246, abs=5e-7)                       # D14
    assert r.e == pytest.approx(-0.003692, abs=5e-7)                      # D15
    assert r.H[0] == pytest.approx(-0.149043, abs=5e-7)                   # D16
    assert r.H[1] == pytest.approx(0.568853, abs=5e-7)
    assert r.g[0] == pytest.approx(0.000991, abs=5e-7)                    # D17
    assert r.g[1] == pytest.approx(0.000499, abs=5e-7)
    assert r.S == pytest.approx(0.000536, abs=5e-7)                       # D18
    assert r.d2 == pytest.approx(0.0254, abs=5e-5) and r.accepted         # D19
    assert r.K[0] == pytest.approx(1.849597, abs=5e-6)                    # D20 (K = g/S, S rounded in print)
    assert r.K[1] == pytest.approx(0.930405, abs=5e-6)
    assert mn[0] == pytest.approx(2.388171, abs=5e-7)                     # D21
    assert mn[1] == pytest.approx(0.427565, abs=5e-7)
    assert Pn[0, 0] == pytest.approx(0.025513, abs=5e-7)                  # D22
    assert Pn[0, 1] == pytest.approx(0.007985, abs=5e-7)
    assert Pn[1, 1] == pytest.approx(0.002746, abs=5e-7)
    assert math.sqrt(P[0, 0]) == pytest.approx(0.1654, abs=5e-5)          # D23
    assert math.sqrt(Pn[0, 0]) == pytest.approx(0.1597, abs=5e-5)
    assert math.sqrt(P[1, 1]) == pytest.approx(0.0567, abs=5e-5)
    assert math.sqrt(Pn[1, 1]) == pytest.approx(0.0524, abs=5e-5)
    assert r.p_fell
    # substitute back: expected bearing 0.255306, innovation -0.002752
    h_new = math.atan2(mn[1], mn[0] - 0.75)
    assert h_new == pytest.approx(0.255306, abs=5e-7)
    assert 0.252554 - h_new == pytest.approx(-0.002752, abs=5e-7)


def test_ellipse_95_semi_axes_reference():
    P = initial_covariance(0.174, 0.017, D(18.22))
    a, b, ang = ellipse_95(P)
    assert a == pytest.approx(0.43, abs=5e-3) and b == pytest.approx(0.04, abs=5e-3)
    assert math.degrees(ang) % 180 == pytest.approx(18.22, abs=0.01)
