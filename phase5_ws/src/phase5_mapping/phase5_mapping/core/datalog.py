"""On-disk data format for Phase 5 (see docs/DATA_FORMAT.md).

<data_dir>/
  calibration/calibration.json, calib_bearings.csv
  trials/trial_01/
    meta.json            settings + D + odometry travel
    tof.csv              t, range_m (raw ToF readings at Stop 1)
    stop1_bearings.csv   frame, t, beta1_deg, beta2_deg, beta3_deg, u1, u2, u3
    stop2_bearings.csv   same columns
    drive.csv            the cubic move: reference vs odometry vs command
    ekf_trace.csv        every filter update (written by estimate_trial)
    result.json          estimates, spreads, distances, rejections
    tape.yaml            YOUR tape measurements (fill in after the trial)
"""
import csv
import json
import math
import os
import time

import yaml

from .ekf import run_two_stop_filter, CHI2_95_1DOF
from .geometry import relative_bearing, tag_distances

BEARING_COLS = ["frame", "t", "beta1_deg", "beta2_deg", "beta3_deg", "u1", "u2", "u3"]
DRIVE_COLS = ["t", "x_ref", "v_ref", "x_odom", "y_odom", "yaw_odom",
              "vx_cmd", "vy_cmd", "wz_cmd"]
TAPE_TEMPLATE = {
    "taped_travel_m": None,   # tape: Stop 1 -> Stop 2, actual drive
    "D_tape_m": None,         # optional: tape check of the ToF range D
    "d12_m": None,            # tape: Tag 1 <-> Tag 2 centres
    "d13_m": None,            # tape: Tag 1 <-> Tag 3
    "d23_m": None,            # tape: Tag 2 <-> Tag 3
    "notes": "",
}


def nan_to_none(v):
    if isinstance(v, float) and math.isnan(v):
        return None
    return v


def _f(v):
    if v is None or v == "" or v == "nan":
        return float("nan")
    return float(v)


def trial_dir(data_dir, trial_id):
    return os.path.join(data_dir, "trials", f"trial_{int(trial_id):02d}")


def write_csv(path, cols, rows):
    with open(path, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(cols)
        for r in rows:
            w.writerow(["" if (isinstance(x, float) and math.isnan(x)) else x for x in r])


def read_csv(path):
    with open(path, newline="") as fh:
        return list(csv.DictReader(fh))


def write_json(path, obj):
    with open(path, "w") as fh:
        json.dump(obj, fh, indent=2, default=nan_to_none)


def read_json(path):
    with open(path) as fh:
        return json.load(fh)


def ensure_tape_template(folder):
    path = os.path.join(folder, "tape.yaml")
    if not os.path.exists(path):
        with open(path, "w") as fh:
            fh.write("# Fill these in with tape measurements (metres), then run\n"
                     "#   ros2 run phase5_mapping report --data <data_dir>\n")
            yaml.safe_dump(TAPE_TEMPLATE, fh, sort_keys=False)
    return path


def read_tape(folder):
    path = os.path.join(folder, "tape.yaml")
    if not os.path.exists(path):
        return dict(TAPE_TEMPLATE)
    with open(path) as fh:
        d = yaml.safe_load(fh) or {}
    out = dict(TAPE_TEMPLATE)
    out.update(d)
    return out


def load_bearings(path):
    rows = read_csv(path)
    return [{k: _f(r.get(k)) for k in BEARING_COLS} for r in rows]


def z_series(rows, tag):
    """Relative bearings z (rad) for side tag '2' or '3'; NaN when Tag 1 or
    the side tag is missing in that frame (z needs both from one picture)."""
    out = []
    for r in rows:
        b1, bi = r["beta1_deg"], r[f"beta{tag}_deg"]
        out.append(float("nan") if (math.isnan(b1) or math.isnan(bi))
                   else relative_bearing(bi, b1))
    return out


def estimate_trial(folder, R=None, init=None, P0=None, gate=None, write=True, s=None):
    """Re-run both scalar EKFs from the logged CSVs. Overrides are optional;
    defaults come from meta.json. Returns the result dict."""
    meta = read_json(os.path.join(folder, "meta.json"))
    D = float(meta["D_m"])
    s = float(s if s is not None else meta.get("s_m", D / 2.0))
    R = float(R if R is not None else meta["R"])
    P0 = float(P0 if P0 is not None else meta.get("P0", 0.09))
    gate = float(gate if gate is not None else meta.get("gate", CHI2_95_1DOF))
    init = init or meta.get("init", {"2": 0.5, "3": -0.4})

    st1 = load_bearings(os.path.join(folder, "stop1_bearings.csv"))
    st2 = load_bearings(os.path.join(folder, "stop2_bearings.csv"))

    filters, trace = {}, []
    for tag in ("2", "3"):
        z1, z2 = z_series(st1, tag), z_series(st2, tag)
        y0 = init[tag]
        if y0 is None or (isinstance(y0, str) and y0 == "first_bearing"):
            first = next((z for z in z1 if not math.isnan(z)), 0.1)
            y0 = D * math.tan(first)
        f = run_two_stop_filter(z1, z2, D, s, float(y0), P0, R, gate)
        filters[tag] = (f, float(y0), len([z for z in z1 + z2 if not math.isnan(z)]))
        for rec in f.history:
            trace.append([tag, rec.stop, rec.frame, rec.a, rec.z, rec.h, rec.e, rec.H,
                          rec.S, rec.K, rec.d2, int(rec.accepted), rec.y_hat, rec.P,
                          int(rec.P_fell)])

    f2, f3 = filters["2"][0], filters["3"][0]
    dist = tag_distances(f2.y_hat, f2.P, f3.y_hat, f3.P)
    result = {
        "D_m": D, "s_m": s, "R": R, "P0": P0, "gate": gate,
        "tags": {
            tag: {
                "y0": filters[tag][1], "y_hat": f.y_hat, "P": f.P, "spread_m": f.spread,
                "readings_valid": filters[tag][2], "used": f.n_used,
                "rejected": f.n_rejected, "P_not_falling": f.n_p_not_falling,
            } for tag, f in (("2", f2), ("3", f3))
        },
        "distances": dist,
        "frames": {
            "stop1_total": len(st1), "stop2_total": len(st2),
            "stop1_missing_tag1": sum(math.isnan(r["beta1_deg"]) for r in st1),
            "stop2_missing_tag1": sum(math.isnan(r["beta1_deg"]) for r in st2),
        },
        "odom_travel_m": meta.get("odom_travel_m"),
        "computed_at": time.strftime("%Y-%m-%d %H:%M:%S"),
    }
    if write:
        write_csv(os.path.join(folder, "ekf_trace.csv"),
                  ["tag", "stop", "frame", "a", "z", "h", "e", "H", "S", "K", "d2",
                   "accepted", "y_hat", "P", "P_fell"], trace)
        write_json(os.path.join(folder, "result.json"), result)
    return result


def list_trials(data_dir):
    root = os.path.join(data_dir, "trials")
    if not os.path.isdir(root):
        return []
    return sorted(os.path.join(root, d) for d in os.listdir(root)
                  if d.startswith("trial_") and
                  os.path.exists(os.path.join(root, d, "meta.json")))
