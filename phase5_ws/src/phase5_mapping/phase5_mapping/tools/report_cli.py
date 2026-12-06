"""Build the Phase 5 report from all logged trials.

  ros2 run phase5_mapping report --data ~/phase5_data --out ~/phase5_data/report
Produces phase5_report.md, figures/*.png and tables/*.csv.
"""
import argparse
import os

from ..core.report import build_report


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--data", default=os.path.expanduser("~/phase5_data"))
    ap.add_argument("--out")
    a = ap.parse_args(argv)
    out = a.out or os.path.join(a.data, "report")
    md, trials, ps, _ = build_report(a.data, out)
    print(f"Report: {md}")
    for pair, s in ps.items():
        if s.get("n"):
            print(f"  pair {pair}: MAE {s['mae']*1000:.1f} mm, mean {s['mean']*1000:+.1f} mm, "
                  f"range {s['min']*1000:+.1f}..{s['max']*1000:+.1f} mm (n={s['n']})")
        else:
            print(f"  pair {pair}: no tape values yet")


if __name__ == "__main__":
    main()
