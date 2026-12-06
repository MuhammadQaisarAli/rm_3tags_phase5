"""Arena geometry for Phase 5 (Lecture 14B, slides 4-8 and A14).

Frame (slide 4): origin at the camera at Stop 1, x toward Tag 1, y to the
left (+). Tag i stands at (D, y_i) with y_1 = 0, y_2 > 0, y_3 < 0.
Stop 1 is (0, 0) and Stop 2 is (s, 0) with s = D/2.
"""
import math

PAIRS = (("1", "2"), ("1", "3"), ("2", "3"))


def predicted_bearing(y, D, p):
    """Eq. (14B.1): bearing (rad) of a tag at lateral y from a robot at x = p."""
    return math.atan(y / (D - p))


def relative_bearing(beta_i_deg, beta_1_deg):
    """z = (beta_i - beta_1) * pi/180 (slide 8). The heading turn cancels."""
    return math.radians(beta_i_deg - beta_1_deg)


def bearing_from_image_u(u, hfov_deg):
    """Bearing (deg, left +) of a marker whose centre is at normalized image
    column u in [0, 1] (0 = left edge), for a pinhole camera of horizontal
    field of view hfov_deg looking along the heading."""
    f = 0.5 / math.tan(math.radians(hfov_deg) / 2.0)  # focal length in image widths
    return math.degrees(math.atan((0.5 - u) / f))


def planned_bearings(D, y2, y3, s=None):
    """Table A14: planned bearings (deg) at both stops for a layout."""
    s = D / 2.0 if s is None else s
    out = {}
    for stop, p in (("stop1", 0.0), ("stop2", s)):
        a = D - p
        out[stop] = {
            "a": a,
            "1": 0.0,
            "2": math.degrees(math.atan(y2 / a)),
            "3": math.degrees(math.atan(y3 / a)),
        }
    return out


def tag_distances(y2, P2, y3, P3):
    """Slide A7: the three distances and their spreads (m)."""
    return {
        "d12": abs(y2), "s12": math.sqrt(P2),
        "d13": abs(y3), "s13": math.sqrt(P3),
        "d23": abs(y2 - y3), "s23": math.sqrt(P2 + P3),
    }


def check_layout(D, y2, y3):
    """Slide A3 rules. Returns a list of human-readable problems (empty = OK)."""
    problems = []
    if not 1.6 <= D <= 2.6:
        problems.append(f"D = {D:.3f} m is outside 1.6-2.6 m")
    if not 0 < y2 <= D / 4:
        problems.append(f"y2 = {y2:+.3f} m must be in (0, D/4 = {D/4:.3f}]")
    if not -D / 4 <= y3 < 0:
        problems.append(f"y3 = {y3:+.3f} m must be in [-D/4 = {-D/4:.3f}, 0)")
    if abs(abs(y2) - abs(y3)) < 0.05:
        problems.append("|y2| and |y3| should differ so the three distances differ")
    return problems
