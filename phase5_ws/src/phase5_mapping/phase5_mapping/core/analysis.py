"""Trial statistics for grading (Lecture 14B, A11).

Error = estimate - tape. Per pair: mean absolute error, range of errors,
signed mean error. Drive: odometry and taped travel vs commanded s.
"""
import math
import os

from .datalog import read_json, read_tape, estimate_trial, read_csv

PAIR_KEYS = (("12", "d12", "s12", "d12_m"),
             ("13", "d13", "s13", "d13_m"),
             ("23", "d23", "s23", "d23_m"))


def _num(v):
    try:
        x = float(v)
        return x if not math.isnan(x) else None
    except (TypeError, ValueError):
        return None


def drive_metrics(folder):
    path = os.path.join(folder, "drive.csv")
    if not os.path.exists(path):
        return {}
    rows = read_csv(path)
    if not rows:
        return {}
    ex = [float(r["x_ref"]) - float(r["x_odom"]) for r in rows]
    ys = [float(r["y_odom"]) for r in rows]
    yaws = [float(r["yaw_odom"]) for r in rows]
    return {
        "duration_s": float(rows[-1]["t"]) - float(rows[0]["t"]),
        "max_track_err_m": max(abs(e) for e in ex),
        "rms_track_err_m": math.sqrt(sum(e * e for e in ex) / len(ex)),
        "final_x_err_m": ex[-1],
        "max_abs_y_m": max(abs(y) for y in ys),
        "max_abs_yaw_deg": math.degrees(max(abs(a) for a in yaws)),
    }


def collect(trial_folders, recompute=True):
    trials = []
    for folder in trial_folders:
        meta = read_json(os.path.join(folder, "meta.json"))
        res = (estimate_trial(folder) if recompute or not
               os.path.exists(os.path.join(folder, "result.json"))
               else read_json(os.path.join(folder, "result.json")))
        tape = read_tape(folder)
        s_cmd = res["s_m"]
        odom = _num(meta.get("odom_travel_m"))
        taped = _num(tape.get("taped_travel_m"))
        row = {
            "folder": folder, "trial_id": meta.get("trial_id"),
            "D": res["D_m"], "s_cmd": s_cmd, "odom_travel": odom, "taped_travel": taped,
            "odom_minus_tape": (odom - taped) if (odom is not None and taped is not None) else None,
            "tape_minus_cmd": (taped - s_cmd) if taped is not None else None,
            "D_tape": _num(tape.get("D_tape_m")),
            "y2": res["tags"]["2"]["y_hat"], "y3": res["tags"]["3"]["y_hat"],
            "rej2": res["tags"]["2"]["rejected"], "rej3": res["tags"]["3"]["rejected"],
            "used2": res["tags"]["2"]["used"], "used3": res["tags"]["3"]["used"],
            "pnf": res["tags"]["2"]["P_not_falling"] + res["tags"]["3"]["P_not_falling"],
            "drive": drive_metrics(folder),
            "notes": tape.get("notes", ""),
        }
        if taped is not None:   # sensitivity: same data, s = taped travel
            alt = estimate_trial(folder, write=False, s=taped)
            row["alt"] = {"d12": alt["distances"]["d12"], "d13": alt["distances"]["d13"],
                          "d23": alt["distances"]["d23"],
                          "rej": alt["tags"]["2"]["rejected"] + alt["tags"]["3"]["rejected"]}
        for pair, dk, sk, tk in PAIR_KEYS:
            est = res["distances"][dk]
            tp = _num(tape.get(tk))
            row[f"est{pair}"] = est
            row[f"sig{pair}"] = res["distances"][sk]
            row[f"tape{pair}"] = tp
            row[f"err{pair}"] = (est - tp) if tp is not None else None
        trials.append(row)
    return trials


def pair_stats(trials):
    out = {}
    for pair, *_ in PAIR_KEYS:
        errs = [t[f"err{pair}"] for t in trials if t[f"err{pair}"] is not None]
        sig = [t[f"sig{pair}"] for t in trials]
        if errs:
            out[pair] = {
                "n": len(errs),
                "mae": sum(abs(e) for e in errs) / len(errs),
                "min": min(errs), "max": max(errs),
                "range": max(errs) - min(errs),
                "mean": sum(errs) / len(errs),
                "mean_sigma": sum(sig) / len(sig) if sig else None,
                "same_sign": all(e > 0 for e in errs) or all(e < 0 for e in errs),
            }
        else:
            out[pair] = {"n": 0}
    return out


def drive_stats(trials):
    od = [t["odom_minus_tape"] for t in trials if t["odom_minus_tape"] is not None]
    tc = [t["tape_minus_cmd"] for t in trials if t["tape_minus_cmd"] is not None]

    def s(v):
        if not v:
            return {"n": 0}
        return {"n": len(v), "mae": sum(abs(x) for x in v) / len(v),
                "mean": sum(v) / len(v), "min": min(v), "max": max(v)}
    return {"odom_minus_tape": s(od), "tape_minus_cmd": s(tc)}
