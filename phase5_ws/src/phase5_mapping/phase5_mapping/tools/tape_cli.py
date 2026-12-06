"""Record tape measurements for a trial (metres) into its tape.yaml.

  ros2 run phase5_mapping tape --trial ~/phase5_data/trials/trial_01 \
      --travel 1.196 --d12 0.601 --d13 0.452 --d23 1.052 [--D 2.398] [--notes "..."]
"""
import argparse
import os

import yaml

from ..core.datalog import read_tape


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--trial", required=True)
    ap.add_argument("--travel", type=float, help="taped Stop1->Stop2 drive (m)")
    ap.add_argument("--D", type=float, help="taped initial distance (m), optional")
    ap.add_argument("--d12", type=float)
    ap.add_argument("--d13", type=float)
    ap.add_argument("--d23", type=float)
    ap.add_argument("--notes")
    a = ap.parse_args(argv)
    t = read_tape(a.trial)
    for key, val in (("taped_travel_m", a.travel), ("D_tape_m", a.D), ("d12_m", a.d12),
                     ("d13_m", a.d13), ("d23_m", a.d23), ("notes", a.notes)):
        if val is not None:
            t[key] = val
    for v, lab in ((a.d12, "d12"), (a.d13, "d13"), (a.d23, "d23"), (a.travel, "travel")):
        if v is not None and not 0.05 < v < 3.0:
            print(f"WARNING: {lab} = {v} — are you sure this is in metres?")
    with open(os.path.join(a.trial, "tape.yaml"), "w") as fh:
        yaml.safe_dump(t, fh, sort_keys=False)
    print(yaml.safe_dump(t, sort_keys=False))


if __name__ == "__main__":
    main()
