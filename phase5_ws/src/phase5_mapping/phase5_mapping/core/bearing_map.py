"""Mapping from bearings, as specified in SCE 672 Project Phase 5 (version 2).

Equation numbers refer to the handout.
  (1)  bearing from a pixel column            bearing_from_u
  (2)  world direction of a sight line        phi = theta + beta
  (3)  intersection of two sight lines        triangulate
  (4)  parallax angle gamma                   triangulate
  (5)  wedge half-width w = r * sigma_beta    sigmas
  (6)  sigma_along, sigma_across              sigmas
  D9   starting covariance                    initial_covariance
  D11-D24  one predict + correct step         kf_step
  D25  mean d^2 over accepted frames          run_filter
  D27  95 % ellipse                           ellipse_95
"""
import math
from dataclasses import dataclass, field

import numpy as np

GATE_1DOF = 3.84    # 95 % point, one number (D19)
CHI2_2DOF = 5.99    # 95 % point, two numbers (D27 and the accuracy test)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def bearing_from_u(u_px, alpha_px, u0_px):
    """Equation (1): beta = arctan((u - u0) / alpha), radians.

    Sign: the handout measures bearings positive to the LEFT. Image columns
    grow to the right, so a marker left of centre has u < u0; we therefore
    return arctan((u0 - u) / alpha), which is (1) with the left-positive sign.
    """
    return math.atan((u0_px - u_px) / alpha_px)


@dataclass
class Triangulation:
    ok: bool
    gamma: float            # parallax, rad (4)
    sin_gamma: float
    m: tuple = (math.nan, math.nan)
    t1: float = math.nan
    r1: float = math.nan
    r2: float = math.nan
    psi: float = math.nan   # long-axis angle, rad (D8)


def triangulate(p1, phi1, p2, phi2, min_sin=1e-9):
    """Equation (3). p1, p2 = (x, y); phi = world-frame directions (rad)."""
    dx, dy = p2[0] - p1[0], p2[1] - p1[1]
    gamma = abs(wrap(phi1 - phi2))
    sg = math.sin(phi1 - phi2)
    psi = 0.5 * (phi1 + phi2)
    if abs(sg) < min_sin:
        return Triangulation(False, gamma, math.sin(gamma), psi=psi)
    t1 = (math.cos(phi2) * dy - math.sin(phi2) * dx) / sg
    m = (p1[0] + t1 * math.cos(phi1), p1[1] + t1 * math.sin(phi1))
    r1 = math.hypot(m[0] - p1[0], m[1] - p1[1])
    r2 = math.hypot(m[0] - p2[0], m[1] - p2[1])
    return Triangulation(True, gamma, math.sin(gamma), m, t1, r1, r2, psi)


def sigmas(r1, r2, gamma, sigma_beta):
    """Equations (5)-(6): returns (sigma_along, sigma_across, w1, w2)."""
    w1, w2 = r1 * sigma_beta, r2 * sigma_beta
    along = math.sqrt(w1 * w1 + w2 * w2) / math.sin(gamma)
    across = 1.0 / math.sqrt(1.0 / w1 ** 2 + 1.0 / w2 ** 2)
    return along, across, w1, w2


def initial_covariance(sig_along, sig_across, psi):
    """D9."""
    c, s = math.cos(psi), math.sin(psi)
    a2, c2 = sig_along ** 2, sig_across ** 2
    return np.array([[a2 * c * c + c2 * s * s, (a2 - c2) * s * c],
                     [(a2 - c2) * s * c, a2 * s * s + c2 * c * c]])


def covariance_ok(P):
    """D10 / D23 positivity check."""
    return P[0, 0] > 0 and P[1, 1] > 0 and P[0, 0] * P[1, 1] - P[0, 1] ** 2 > 0


@dataclass
class StepRecord:
    dx: float
    dy: float
    q: float
    h: float
    e: float
    H: tuple
    g: tuple
    S: float
    d2: float
    accepted: bool
    K: tuple
    m: tuple
    P: np.ndarray
    p_fell: bool


def kf_step(m, P, pose, z, R, gate=GATE_1DOF):
    """D11-D24: one frame. m = (mx, my), P 2x2, pose = (x, y, theta), z rad.
    Returns (m_new, P_new, StepRecord)."""
    # D11 predict: a tag does not move -> identity, no Q
    mb = (float(m[0]), float(m[1]))
    Pb = np.array(P, dtype=float)
    x, y, th = pose
    dx, dy = mb[0] - x, mb[1] - y                         # D12
    q = dx * dx + dy * dy                                 # D13
    h = wrap(math.atan2(dy, dx) - th)                     # D14
    e = wrap(z - h)                                       # D15
    H1, H2 = -dy / q, dx / q                              # D16
    g1 = Pb[0, 0] * H1 + Pb[0, 1] * H2                    # D17
    g2 = Pb[0, 1] * H1 + Pb[1, 1] * H2
    S = H1 * g1 + H2 * g2 + R                             # D18
    d2 = e * e / S                                        # D19
    if d2 > gate:
        return mb, Pb, StepRecord(dx, dy, q, h, e, (H1, H2), (g1, g2), S, d2, False,
                                  (math.nan, math.nan), mb, Pb, True)
    K1, K2 = g1 / S, g2 / S                               # D20
    mn = (mb[0] + K1 * e, mb[1] + K2 * e)                 # D21
    Pn = np.array([[Pb[0, 0] - g1 * g1 / S, Pb[0, 1] - g1 * g2 / S],   # D22
                   [Pb[0, 1] - g1 * g2 / S, Pb[1, 1] - g2 * g2 / S]])
    fell = (Pn[0, 0] <= Pb[0, 0] and Pn[1, 1] <= Pb[1, 1] and covariance_ok(Pn))  # D23
    return mn, Pn, StepRecord(dx, dy, q, h, e, (H1, H2), (g1, g2), S, d2, True,
                              (K1, K2), mn, Pn, fell)


@dataclass
class FilterRun:
    m: tuple
    P: np.ndarray
    history: list = field(default_factory=list)   # (frame, mx, my, sqrtP11, sqrtP22, d2, accepted)
    n_used: int = 0
    n_rejected: int = 0
    n_p_rose: int = 0

    @property
    def mean_d2(self):
        d = [h[5] for h in self.history if h[6]]
        return float(np.mean(d)) if d else math.nan


def run_filter(m0, P0, frames, R, gate=GATE_1DOF):
    """frames: iterable of (pose, z). D11-D25 over all frames."""
    m, P = m0, np.array(P0, dtype=float)
    run = FilterRun(m, P)
    for k, (pose, z) in enumerate(frames):
        m, P, rec = kf_step(m, P, pose, z, R, gate)
        if rec.accepted:
            run.n_used += 1
            if not rec.p_fell:
                run.n_p_rose += 1
        else:
            run.n_rejected += 1
        run.history.append((k, m[0], m[1], math.sqrt(P[0, 0]), math.sqrt(P[1, 1]),
                            rec.d2, rec.accepted))
    run.m, run.P = m, P
    return run


def ellipse_95(P):
    """D27: (semi_major, semi_minor, angle_rad of major axis)."""
    vals, vecs = np.linalg.eigh(np.asarray(P))
    k = math.sqrt(CHI2_2DOF)
    return (k * math.sqrt(vals[1]), k * math.sqrt(vals[0]),
            math.atan2(vecs[1, 1], vecs[0, 1]))


def accuracy_d2(m_hat, m_true, psi, sig_along, sig_across):
    """Scoring-sheet accuracy test: resolve e = m_hat - m_true into the
    student's ellipse frame and form d^2."""
    ex, ey = m_hat[0] - m_true[0], m_hat[1] - m_true[1]
    e_al = ex * math.cos(psi) + ey * math.sin(psi)
    e_ac = -ex * math.sin(psi) + ey * math.cos(psi)
    return (e_al / sig_along) ** 2 + (e_ac / sig_across) ** 2, e_al, e_ac
