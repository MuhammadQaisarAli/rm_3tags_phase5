"""Re-run the scalar EKFs on logged trial data.

  ros2 run phase5_mapping estimate --trial ~/phase5_data/trials/trial_01
  ros2 run phase5_mapping estimate --data ~/phase5_data            # all trials
  options: --R 5e-6  --P0 0.09  --y2 0.55 --y3 -0.40  --gate 3.84
"""
import argparse

from ..core.datalog import estimate_trial, list_trials


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--trial", action="append", default=[])
    ap.add_argument("--data")
    ap.add_argument("--R", type=float)
    ap.add_argument("--P0", type=float)
    ap.add_argument("--gate", type=float)
    ap.add_argument("--y2", type=float)
    ap.add_argument("--y3", type=float)
    ap.add_argument("--dry", action="store_true", help="do not write result files")
    a = ap.parse_args(argv)
    folders = list(a.trial) + (list_trials(a.data) if a.data else [])
    if not folders:
        ap.error("give --trial or --data")
    init = None
    if a.y2 is not None or a.y3 is not None:
        init = {"2": a.y2 if a.y2 is not None else 0.5, "3": a.y3 if a.y3 is not None else -0.4}
    for f in folders:
        r = estimate_trial(f, R=a.R, init=init, P0=a.P0, gate=a.gate, write=not a.dry)
        d, t = r["distances"], r["tags"]
        print(f"{f}\n  y2 = {t['2']['y_hat']:+.4f} m (±{t['2']['spread_m']*1000:.2f} mm, rej {t['2']['rejected']})"
              f"   y3 = {t['3']['y_hat']:+.4f} m (±{t['3']['spread_m']*1000:.2f} mm, rej {t['3']['rejected']})\n"
              f"  d12 = {d['d12']:.4f}  d13 = {d['d13']:.4f}  d23 = {d['d23']:.4f} ± {d['s23']*1000:.2f} mm")


if __name__ == "__main__":
    main()
