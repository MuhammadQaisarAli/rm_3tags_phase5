"""Scalar bearing EKF for one side tag (Lecture 14B, slides 13-14, A4-A6).

State: y_hat (lateral position of the tag, m), variance P (m^2).
D and s are exact inputs; the only unknown is y_i.
"""
import math
from dataclasses import dataclass, field

CHI2_95_1DOF = 3.84  # slide A5


@dataclass
class UpdateRecord:
    stop: int
    frame: int
    a: float
    z: float
    h: float
    e: float
    H: float
    S: float
    K: float
    d2: float
    accepted: bool
    y_hat: float
    P: float
    P_fell: bool


@dataclass
class ScalarBearingEKF:
    y_hat: float
    P: float
    R: float
    gate: float = CHI2_95_1DOF
    history: list = field(default_factory=list)
    n_used: int = 0
    n_rejected: int = 0
    n_p_not_falling: int = 0

    def __post_init__(self):
        if self.R <= 0:
            raise ValueError("R must be > 0 (slide 12: never use 0)")
        if self.P <= 0:
            raise ValueError("P must be > 0")

    @staticmethod
    def predict(y_hat, a):
        """h, H for range a = D - p (eqs. 14B.1, 14B.2)."""
        h = math.atan(y_hat / a)
        q = a * a + y_hat * y_hat
        H = a / q
        return h, H, q

    def update(self, z, a, stop=0, frame=0):
        """One reading z (rad) taken at range a. Returns the UpdateRecord."""
        h, H, _ = self.predict(self.y_hat, a)
        e = z - h
        S = H * H * self.P + self.R          # (14B.3)
        K = self.P * H / S
        d2 = e * e / S                        # A5 check 2
        accepted = d2 <= self.gate
        P_fell = True
        if accepted:
            P_old = self.P
            self.y_hat = self.y_hat + K * e   # (14B.4)
            self.P = self.P - K * K * S
            P_fell = self.P < P_old           # A5 check 1
            if not P_fell:
                self.n_p_not_falling += 1
            self.n_used += 1
        else:
            self.n_rejected += 1
        rec = UpdateRecord(stop, frame, a, z, h, e, H, S, K, d2, accepted,
                           self.y_hat, self.P, P_fell)
        self.history.append(rec)
        return rec

    @property
    def spread(self):
        return math.sqrt(self.P)


def run_two_stop_filter(z_stop1, z_stop2, D, s, y0, P0, R, gate=CHI2_95_1DOF):
    """Run one tag's filter over all Stop 1 readings, then carry the estimate
    and variance into all Stop 2 readings (A2 step 6). NaN readings skipped."""
    f = ScalarBearingEKF(y_hat=y0, P=P0, R=R, gate=gate)
    for k, z in enumerate(z_stop1):
        if z is not None and not math.isnan(z):
            f.update(z, D, stop=1, frame=k)
    for k, z in enumerate(z_stop2):
        if z is not None and not math.isnan(z):
            f.update(z, D - s, stop=2, frame=k)
    return f
