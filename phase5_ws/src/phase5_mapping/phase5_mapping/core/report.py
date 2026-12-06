"""Build the Phase 5 report (Markdown + figures + CSV tables) from logged data."""
import csv
import math
import os
import statistics
import time

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

from .analysis import collect, pair_stats, drive_stats, PAIR_KEYS  # noqa: E402
from .datalog import list_trials, read_csv, read_json, load_bearings  # noqa: E402
from .geometry import planned_bearings  # noqa: E402

COL = {"2": "#2a6fdb", "3": "#d9534f", "12": "#2a6fdb", "13": "#d9534f", "23": "#3c9d5d"}


def mm(v, nd=1):
    return "—" if v is None else f"{v * 1000:+.{nd}f}"


def m(v, nd=4):
    return "—" if v is None else f"{v:.{nd}f}"


def _save(fig, path):
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def fig_drive(trials, path):
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(7.5, 6), sharex=True)
    for t in trials:
        p = os.path.join(t["folder"], "drive.csv")
        if not os.path.exists(p):
            continue
        rows = read_csv(p)
        tt = [float(r["t"]) for r in rows]
        lab = f"trial {t['trial_id']}"
        ax1.plot(tt, [float(r["x_odom"]) for r in rows], lw=1.2, label=f"{lab} odom")
        ax2.plot(tt, [float(r["vx_cmd"]) for r in rows], lw=1.0, label=f"{lab} cmd")
    if trials:
        p = os.path.join(trials[0]["folder"], "drive.csv")
        if os.path.exists(p):
            rows = read_csv(p)
            tt = [float(r["t"]) for r in rows]
            ax1.plot(tt, [float(r["x_ref"]) for r in rows], "k--", lw=1.5, label="cubic x_ref (trial 1)")
            ax2.plot(tt, [float(r["v_ref"]) for r in rows], "k--", lw=1.5, label="cubic v_ref (trial 1)")
    ax1.set_ylabel("x (m)")
    ax2.set_ylabel("v_x (m/s)")
    ax2.set_xlabel("t (s)")
    ax1.legend(fontsize=7, ncol=2)
    ax2.legend(fontsize=7, ncol=2)
    ax1.set_title("Half-distance move: cubic reference vs odometry")
    ax1.grid(alpha=.3)
    ax2.grid(alpha=.3)
    _save(fig, path)


def fig_convergence(trial, path):
    p = os.path.join(trial["folder"], "ekf_trace.csv")
    rows = read_csv(p)
    fig, axes = plt.subplots(2, 1, figsize=(7.5, 6), sharex=False)
    for ax, tag in zip(axes, ("2", "3")):
        rr = [r for r in rows if r["tag"] == tag]
        k = list(range(1, len(rr) + 1))
        y = [float(r["y_hat"]) for r in rr]
        sd = [math.sqrt(float(r["P"])) for r in rr]
        ax.plot(k, y, color=COL[tag], lw=1.2, label=f"ŷ{tag}")
        ax.fill_between(k, [a - 3 * b for a, b in zip(y, sd)], [a + 3 * b for a, b in zip(y, sd)],
                        color=COL[tag], alpha=.2, label="±3√P")
        n1 = sum(1 for r in rr if r["stop"] == "1")
        ax.axvline(n1 + 0.5, color="grey", ls=":", lw=1)
        ax.text(n1 + 1, 0.03, " Stop 2 →", fontsize=8, va="bottom", transform=ax.get_xaxis_transform())
        rej = [i + 1 for i, r in enumerate(rr) if r["accepted"] == "0"]
        if rej:
            ax.plot(rej, [y[i - 1] for i in rej], "kx", ms=5, label=f"rejected ({len(rej)})")
        tape = trial.get(f"tape1{tag}")
        if tape is not None:
            sign = 1 if tag == "2" else -1
            ax.axhline(sign * tape, color="k", ls="--", lw=1, label="tape")
        ax.set_ylabel(f"y{tag} (m)")
        ax.legend(fontsize=7)
        ax.grid(alpha=.3)
        # zoom on the converged part
        tail = y[min(5, len(y) - 1):]
        if tail:
            lo, hi = min(tail), max(tail)
            pad = max(0.01, 3 * max(sd[min(5, len(sd) - 1):]))
            ax.set_ylim(lo - pad, hi + pad)
    axes[-1].set_xlabel("reading number (Stop 1 then Stop 2)")
    axes[0].set_title(f"Trial {trial['trial_id']}: scalar EKF estimates")
    _save(fig, path)


def fig_errors(trials, path):
    fig, ax = plt.subplots(figsize=(7.5, 4))
    width = 0.25
    for j, (pair, *_r) in enumerate(PAIR_KEYS):
        xs, es, ss = [], [], []
        for i, t in enumerate(trials):
            if t[f"err{pair}"] is None:
                continue
            xs.append(i + (j - 1) * width)
            es.append(t[f"err{pair}"] * 1000)
            ss.append(t[f"sig{pair}"] * 1000)
        if xs:
            ax.bar(xs, es, width, yerr=ss, capsize=3, color=COL[pair], label=f"d{pair}")
    ax.axhline(0, color="k", lw=.8)
    ax.set_xticks(range(len(trials)))
    ax.set_xticklabels([f"T{t['trial_id']}" for t in trials])
    ax.set_ylabel("error = estimate − tape (mm)")
    ax.set_title("Tag-to-tag distance errors (bars: ±σ from the filter)")
    ax.legend()
    ax.grid(alpha=.3, axis="y")
    _save(fig, path)


def fig_bearings(trial, path):
    st1 = load_bearings(os.path.join(trial["folder"], "stop1_bearings.csv"))
    st2 = load_bearings(os.path.join(trial["folder"], "stop2_bearings.csv"))
    fig, ax = plt.subplots(figsize=(7.5, 3.6))
    for rows, stop in ((st1, "Stop 1"), (st2, "Stop 2")):
        for tag in ("2", "3"):
            z = [math.degrees(math.radians(r[f"beta{tag}_deg"] - r["beta1_deg"])) for r in rows
                 if not math.isnan(r[f"beta{tag}_deg"]) and not math.isnan(r["beta1_deg"])]
            ax.plot(range(len(z)), z, ".", ms=2, color=COL[tag],
                    alpha=.5 if stop == "Stop 1" else 1, label=f"Tag {tag}, {stop}")
    plan = planned_bearings(trial["D"], trial["y2"], trial["y3"], trial["s_cmd"])
    for stop in ("stop1", "stop2"):
        for tag in ("2", "3"):
            ax.axhline(plan[stop][tag], color=COL[tag], ls="--", lw=.8)
    ax.set_xlabel("frame")
    ax.set_ylabel("z = β_i − β_1 (deg)")
    ax.set_title(f"Trial {trial['trial_id']}: relative bearings (dashed: predicted from final ŷ)")
    ax.legend(fontsize=7, ncol=4)
    ax.grid(alpha=.3)
    _save(fig, path)


def fig_calibration(cal_csv, cal, path):
    rows = load_bearings(cal_csv)
    z = [math.radians(r["beta2_deg"] - r["beta1_deg"]) for r in rows
         if not math.isnan(r["beta2_deg"]) and not math.isnan(r["beta1_deg"])]
    if len(z) < 2:
        return False
    mu = statistics.mean(z)
    fig, ax = plt.subplots(figsize=(6.5, 3.4))
    ax.hist([(v - mu) * 1000 for v in z], bins=30, color=COL["2"], alpha=.8)
    ax.set_xlabel("z − mean (mrad)")
    ax.set_ylabel("frames")
    ax.set_title(f"Bearing noise at Stop 2: σ = {cal['sigma_rad']*1000:.2f} mrad, R = {cal['R']:.3g}")
    ax.grid(alpha=.3)
    _save(fig, path)
    return True


def write_table(path, header, rows):
    with open(path, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(header)
        w.writerows(rows)


def build_report(data_dir, out_dir, title="Phase 5 — Mapping three tags from bearings"):
    os.makedirs(os.path.join(out_dir, "figures"), exist_ok=True)
    os.makedirs(os.path.join(out_dir, "tables"), exist_ok=True)
    folders = list_trials(data_dir)
    if not folders:
        raise SystemExit(f"No trials found under {data_dir}/trials")
    trials = collect(folders)
    ps, ds = pair_stats(trials), drive_stats(trials)

    cal_path = os.path.join(data_dir, "calibration", "calibration.json")
    cal = read_json(cal_path) if os.path.exists(cal_path) else None
    meta0 = read_json(os.path.join(folders[0], "meta.json"))

    # ---------- figures
    fig_drive(trials, os.path.join(out_dir, "figures", "drive_profiles.png"))
    fig_errors(trials, os.path.join(out_dir, "figures", "pair_errors.png"))
    for t in trials:
        fig_convergence(t, os.path.join(out_dir, "figures", f"ekf_trial_{int(t['trial_id']):02d}.png"))
    fig_bearings(trials[0], os.path.join(out_dir, "figures", "bearings_trial_first.png"))
    has_cal_fig = False
    if cal:
        cc = os.path.join(data_dir, "calibration", "calib_bearings.csv")
        if os.path.exists(cc):
            has_cal_fig = fig_calibration(cc, cal, os.path.join(out_dir, "figures", "calibration.png"))

    # ---------- CSV tables
    hdr = ["trial", "D_m", "s_cmd_m", "odom_travel_m", "taped_travel_m", "odom_minus_tape_m",
           "y2_hat", "y3_hat"]
    for pair, *_ in PAIR_KEYS:
        hdr += [f"est{pair}_m", f"sigma{pair}_m", f"tape{pair}_m", f"err{pair}_m"]
    hdr += ["rejected2", "rejected3"]
    rows = []
    for t in trials:
        r = [t["trial_id"], t["D"], t["s_cmd"], t["odom_travel"], t["taped_travel"],
             t["odom_minus_tape"], t["y2"], t["y3"]]
        for pair, *_ in PAIR_KEYS:
            r += [t[f"est{pair}"], t[f"sig{pair}"], t[f"tape{pair}"], t[f"err{pair}"]]
        r += [t["rej2"], t["rej3"]]
        rows.append(r)
    write_table(os.path.join(out_dir, "tables", "trials.csv"), hdr, rows)
    write_table(os.path.join(out_dir, "tables", "pair_stats.csv"),
                ["pair", "n", "mae_m", "min_err_m", "max_err_m", "range_m", "mean_err_m"],
                [[p, s.get("n"), s.get("mae"), s.get("min"), s.get("max"), s.get("range"),
                  s.get("mean")] for p, s in ps.items()])

    # ---------- markdown
    L = []
    a = L.append
    a(f"# {title}\n")
    a(f"*Generated {time.strftime('%Y-%m-%d %H:%M')} from `{os.path.abspath(data_dir)}` — "
      f"{len(trials)} trial(s).*\n")
    a("## 1. Setup\n")
    a("Frame (Lecture 14B, slide 4): origin at the camera at Stop 1, x toward Tag 1, y left +. "
      "Tag *i* at (D, y_i), y_1 = 0. Stops at (0, 0) and (s, 0), s = D/2. D and s are treated "
      "as exact; the unknowns are y_2 and y_3, each estimated by its own scalar EKF.\n")
    a("| setting | value |\n|---|---|")
    a(f"| Tag IDs (1, 2, 3) | {meta0.get('tag_ids')} |")
    a(f"| Frames logged per stop | {meta0.get('frames_per_stop')} |")
    a(f"| Initial guess ŷ (Tag 2, Tag 3) | {meta0.get('init')} |")
    a(f"| Initial variance P0 | {meta0.get('P0')} m² (√P0 = {math.sqrt(float(meta0.get('P0', 0.09))):.3f} m) |")
    a(f"| Gate on d² = e²/S | {meta0.get('gate')} |")
    a(f"| Camera HFOV used for bearings | {meta0.get('hfov_deg')}° |")
    a(f"| ToF → camera offset | {meta0.get('tof_offset_m')} m |\n")

    a("## 2. Bearing-noise calibration\n")
    if cal:
        a(f"Parked at Stop 2, {cal.get('n_frames')} frames. "
          f"z = β₂ − β₁: σ = {cal['sigma_rad']:.5f} rad ({math.degrees(cal['sigma_rad']):.3f}°), "
          f"**R = σ² = {cal['R']:.3e} rad²**. "
          f"For reference, std(β₂) alone = {cal.get('sigma_beta2_rad', float('nan')):.5f} rad.\n")
        if has_cal_fig:
            a("![calibration](figures/calibration.png)\n")
    else:
        a(f"No calibration file found; trials used R = {meta0.get('R')}.\n")

    a("## 3. Half-distance move (cubic profile)\n")
    a("The robot drives from Stop 1 to Stop 2 on a rest-to-rest cubic, "
      "x_ref = (D/2)(3τ² − 2τ³), v_ref = (3D/T)τ(1 − τ), τ = t/T, with y_ref = 0 and the heading "
      "held toward Tag 1. The command is v_ref plus proportional feedback on the odometry error.\n")
    a("| trial | D (m) | s = D/2 (m) | T (s) | odom travel (m) | taped travel (m) | odom − tape (mm) | tape − s (mm) | max track err (mm) | max |y| (mm) | max |yaw| (°) |")
    a("|---|---|---|---|---|---|---|---|---|---|---|")
    for t in trials:
        dm = t["drive"]
        meta = read_json(os.path.join(t["folder"], "meta.json"))
        yaw_s = "—" if dm.get("max_abs_yaw_deg") is None else "%.2f" % dm["max_abs_yaw_deg"]
        a(f"| {t['trial_id']} | {m(t['D'],3)} | {m(t['s_cmd'],3)} | {m(meta.get('T_s'),2)} | "
          f"{m(t['odom_travel'],4)} | {m(t['taped_travel'],4)} | {mm(t['odom_minus_tape'])} | "
          f"{mm(t['tape_minus_cmd'])} | {mm(dm.get('max_track_err_m'))} | "
          f"{mm(dm.get('max_abs_y_m'))} | {yaw_s} |")
    for key, lab in (("odom_minus_tape", "odometry − tape"), ("tape_minus_cmd", "tape − commanded s")):
        s = ds[key]
        if s["n"]:
            a(f"\n*{lab}:* mean {mm(s['mean'])} mm, MAE {s['mae']*1000:.1f} mm, "
              f"range {mm(s['min'])} to {mm(s['max'])} mm.")
    a("\n![drive](figures/drive_profiles.png)\n")

    a("## 4. Tag positions and distances\n")
    a("| trial | ŷ₂ (m) | √P₂ (mm) | ŷ₃ (m) | √P₃ (mm) | rejected (T2/T3) |")
    a("|---|---|---|---|---|---|")
    for t in trials:
        a(f"| {t['trial_id']} | {t['y2']:+.4f} | {t['sig12']*1000:.2f} | {t['y3']:+.4f} | "
          f"{t['sig13']*1000:.2f} | {t['rej2']}/{t['rej3']} |")
    a("")
    a("| trial | pair | estimate (m) | σ (mm) | tape (m) | error (mm) |")
    a("|---|---|---|---|---|---|")
    for t in trials:
        for pair, *_ in PAIR_KEYS:
            a(f"| {t['trial_id']} | {pair[0]}–{pair[1]} | {t[f'est{pair}']:.4f} | "
              f"{t[f'sig{pair}']*1000:.2f} | {m(t[f'tape{pair}'])} | {mm(t[f'err{pair}'])} |")
    a("\n### Per-pair statistics (error = estimate − tape)\n")
    a("| pair | n | mean abs error (mm) | range of errors (mm) | signed mean error (mm) | mean σ (mm) |")
    a("|---|---|---|---|---|---|")
    for pair, s in ps.items():
        if s["n"]:
            a(f"| {pair[0]}–{pair[1]} | {s['n']} | {s['mae']*1000:.1f} | "
              f"{mm(s['min'])} to {mm(s['max'])} (span {s['range']*1000:.1f}) | "
              f"{mm(s['mean'])} | {s['mean_sigma']*1000:.2f} |")
        else:
            a(f"| {pair[0]}–{pair[1]} | 0 | — | — | — | — |")
    alt = [t for t in trials if t.get("alt") and all(t[f"tape{p}"] is not None for p in ("12", "13", "23"))]
    if alt:
        a("\n### Sensitivity: the same readings with s = taped travel\n")
        a("Lecture 14B treats s = D/2 as exact. Re-running the filters with the taped travel in place "
          "of D/2 shows how much of each error comes from the drive itself.\n")
        a("| trial | s used (m) | err12 (mm) | err13 (mm) | err23 (mm) | rejected | vs. s = D/2: err23 (mm), rejected |")
        a("|---|---|---|---|---|---|---|")
        for t in alt:
            e = {p: t["alt"][f"d{p}"] - t[f"tape{p}"] for p in ("12", "13", "23")}
            a(f"| {t['trial_id']} | {t['taped_travel']:.4f} | {mm(e['12'])} | {mm(e['13'])} | "
              f"{mm(e['23'])} | {t['alt']['rej']} | {mm(t['err23'])}, {t['rej2'] + t['rej3']} |")
    a("\n![errors](figures/pair_errors.png)\n")
    a("![bearings](figures/bearings_trial_first.png)\n")
    for t in trials:
        a(f"![ekf trial {t['trial_id']}](figures/ekf_trial_{int(t['trial_id']):02d}.png)\n")

    a("## 5. Filter checks\n")
    tot_rej = sum(t["rej2"] + t["rej3"] for t in trials)
    tot_used = sum(t["used2"] + t["used3"] for t in trials)
    tot = tot_used + tot_rej
    a(f"- Readings used: {tot_used}; rejected by the d² > {meta0.get('gate')} gate: {tot_rej} "
      f"({100 * tot_rej / max(tot, 1):.1f}%). A 95% gate rejects about 5% of good readings by "
      f"design (≈ {0.05 * tot:.0f} here); many more than that means the model (D, s, straight "
      f"board) and the readings disagree.")
    a(f"- Check 1 (P falls after every accepted reading): "
      f"{'passed in every trial' if all(t['pnf'] == 0 for t in trials) else 'FAILED in some updates'}.")
    a("- Filter test: `test/test_slide14_15.py` reproduces slide 14 (one reading), A6 (second reading) and slide 15 (spread vs frames).\n")

    a("## 6. Discussion (auto-generated prompts — edit before submitting)\n")
    for pair, s in ps.items():
        if not s["n"]:
            continue
        ratio = abs(s["mean"]) / max(s["mean_sigma"], 1e-9)
        verdict = ("errors share one sign and the mean is far beyond σ — a bias the filter does "
                   "not model (slide A13: tag off the line, slanted board, D or s error, FOV scale)"
                   if s["same_sign"] and ratio > 3 else
                   "errors scatter around zero — consistent with noise")
        a(f"- Pair {pair[0]}–{pair[1]}: signed mean {mm(s['mean'])} mm vs σ ≈ {s['mean_sigma']*1000:.2f} mm "
          f"(|mean|/σ = {ratio:.1f}): {verdict}.")
    a("- The filter spread √P reflects bearing noise only. It does not include errors in D, s, "
      "camera field of view, board straightness, or tape reading, so real errors are expected to "
      "exceed σ.")
    a("")
    with open(os.path.join(out_dir, "phase5_report.md"), "w") as fh:
        fh.write("\n".join(L))
    return os.path.join(out_dir, "phase5_report.md"), trials, ps, ds
