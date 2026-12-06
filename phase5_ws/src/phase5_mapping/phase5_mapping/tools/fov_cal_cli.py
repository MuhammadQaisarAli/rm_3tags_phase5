"""Estimate the camera's horizontal field of view from one logged stop.

Bearings are computed from the marker's image column u with a pinhole
model, so a wrong HFOV scales every bearing and biases y2, y3. Place the
robot at a taped distance a from the board, with a side tag at a taped
lateral offset y, log a stop, then:

  ros2 run phase5_mapping fov_cal --csv trial_01/stop2_bearings.csv --a 1.20 --y2 0.600 [--y3 -0.450]
"""
import argparse
import math
import statistics

from ..core.datalog import load_bearings


def solve_f(u1, ui, phi):
    """Focal length f (image widths) such that atan((0.5-ui)/f) - atan((0.5-u1)/f) = phi."""
    lo, hi = 0.05, 10.0
    g = lambda f: math.atan((0.5 - ui) / f) - math.atan((0.5 - u1) / f) - phi  # noqa: E731
    for _ in range(200):
        mid = 0.5 * (lo + hi)
        if g(lo) * g(mid) <= 0:
            hi = mid
        else:
            lo = mid
    return 0.5 * (lo + hi)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--csv", required=True)
    ap.add_argument("--a", type=float, required=True, help="taped camera-to-board distance (m)")
    ap.add_argument("--y2", type=float)
    ap.add_argument("--y3", type=float)
    a = ap.parse_args(argv)
    rows = load_bearings(a.csv)
    u1 = statistics.median(r["u1"] for r in rows if not math.isnan(r["u1"]))
    for tag, y in (("2", a.y2), ("3", a.y3)):
        if y is None:
            continue
        ui = statistics.median(r[f"u{tag}"] for r in rows if not math.isnan(r[f"u{tag}"]))
        f = solve_f(u1, ui, math.atan(y / a.a))
        print(f"Tag {tag}: u1 = {u1:.4f}, u{tag} = {ui:.4f} -> f = {f:.4f} image widths, "
              f"HFOV = {math.degrees(2 * math.atan(0.5 / f)):.2f} deg")
    print("Put the HFOV in config/phase5_params.yaml (hfov_deg, both nodes).")


if __name__ == "__main__":
    main()
