"""Compute all results for the Phase 5 LaTeX report and write figures + tables.

  ros2 run phase5_mapping latex_report --data ~/phase5_data --trial 1 --out report/

Writes <out>/figures/*.pdf, <out>/results.tex (\\newcommand values and tables)
and <out>/results.json. The report text lives in <out>/report.tex.
"""
import argparse
import csv
import json
import math
import os
import random
import statistics as st

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Ellipse  # noqa: E402

from ..core.bearing_map import triangulate  # noqa: E402
from ..core.ekf import run_two_stop_filter  # noqa: E402

TAGS = ("1", "2", "3")
NAME = {"1": "Tag 1 (centre)", "2": "Tag 2 (left)", "3": "Tag 3 (right)"}
SHORT = {"1": "T1", "2": "T2", "3": "T3"}
COL = {"1": "#2e7d32", "2": "#1f5fbf", "3": "#c62828"}
plt.rcParams.update({"font.size": 9, "axes.grid": True, "grid.alpha": 0.3,
                     "savefig.bbox": "tight", "figure.dpi": 150})


# ----------------------------------------------------------------- data
def read_rows(path):
    with open(path) as f:
        return list(csv.DictReader(f))


def burst(path):
    r = read_rows(path)
    t = np.array([float(x["t"]) for x in r])
    out = {"t": t - t[0], "n": len(r)}
    for k in TAGS:
        out["b" + k] = np.radians([float(x[f"beta{k}_deg"]) for x in r])
        out["u" + k] = np.array([float(x[f"u{k}"]) for x in r])
    return out


def rebear(u, hfov_deg):
    f = 0.5 / math.tan(math.radians(hfov_deg) / 2)
    return np.arctan((0.5 - u) / f)


# ----------------------------------------------------------------- geometry
def two_stop(z1, z2, s):
    """Tag position in the Stop-1 frame from bearings z1 (Stop 1, x=0) and
    z2 (Stop 2, x=s), both measured from the direction of travel (rad)."""
    tr = triangulate((0.0, 0.0), z1, (s, 0.0), z2)
    return tr


def solve_map(z, s):
    """z: dict tag -> (z_stop1, z_stop2) relative to Tag 1. Returns positions,
    Tag 1 on the x axis where the line T2-T3 crosses it, and distances."""
    P = {}
    for k in ("2", "3"):
        tr = two_stop(z[k][0], z[k][1], s)
        P[k] = tr.m
    (x2, y2), (x3, y3) = P["2"], P["3"]
    xA = x2 + (x3 - x2) * (0.0 - y2) / (y3 - y2)
    P["1"] = (xA, 0.0)
    d = {"12": math.dist(P["1"], P["2"]), "13": math.dist(P["1"], P["3"]),
         "23": math.dist(P["2"], P["3"])}
    return P, xA, d


# ----------------------------------------------------------------- plotting
def save(fig, out, name):
    fig.savefig(os.path.join(out, "figures", name + ".pdf"))
    fig.savefig(os.path.join(out, "figures", name + ".png"), dpi=130)
    plt.close(fig)


def cov_ellipse(ax, mean, cov, k, **kw):
    # plot frame: horizontal = -y, vertical = x  ->  v_plot = T v
    T = np.array([[0.0, -1.0], [1.0, 0.0]])
    vals, vecs = np.linalg.eigh(T @ np.asarray(cov) @ T.T)
    ang = math.degrees(math.atan2(vecs[1, 1], vecs[0, 1]))
    w, h = 2 * k * math.sqrt(vals[1]), 2 * k * math.sqrt(vals[0])
    ax.add_patch(Ellipse((-mean[1], mean[0]), w, h, angle=ang, fill=False, **kw))


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", default=os.path.expanduser("~/phase5_data"))
    ap.add_argument("--trial", type=int, default=1)
    ap.add_argument("--out", default="report")
    ap.add_argument("--D-tape", type=float, default=1.470)
    ap.add_argument("--D-tape-unc", type=float, default=0.010)
    ap.add_argument("--boot", type=int, default=2000)
    a = ap.parse_args(argv)
    os.makedirs(os.path.join(a.out, "figures"), exist_ok=True)
    tdir = os.path.join(a.data, "trials", f"trial_{a.trial:02d}")
    meta = json.load(open(os.path.join(tdir, "meta.json")))
    cal = json.load(open(os.path.join(a.data, "calibration", "calibration.json")))
    S1 = burst(os.path.join(tdir, "stop1_bearings.csv"))
    S2 = burst(os.path.join(tdir, "stop2_bearings.csv"))
    CB = burst(os.path.join(a.data, "calibration", "calib_bearings.csv"))
    drive = read_rows(os.path.join(tdir, "drive.csv"))
    tof = [float(r["range_m"]) for r in read_rows(os.path.join(tdir, "tof.csv"))]
    hfov = float(meta.get("hfov_deg", 96.0))
    s_odom, s_cmd = float(meta["odom_travel_m"]), float(meta["s_m"])
    R = {}   # results

    # ---------------- per-burst statistics
    stats = {}
    for lbl, B in (("cal", CB), ("s1", S1), ("s2", S2)):
        stats[lbl] = {"n": B["n"], "dur": float(B["t"][-1]), "rate": (B["n"] - 1) / B["t"][-1]}
        for k in TAGS:
            b = np.degrees(B["b" + k])
            stats[lbl]["mean" + k], stats[lbl]["sd" + k] = float(b.mean()), float(b.std())
            if k != "1":
                z = np.degrees(B["b" + k] - B["b1"])
                stats[lbl]["zmean" + k], stats[lbl]["zsd" + k] = float(z.mean()), float(z.std())
        # common-mode drift: slope of Tag 1 bearing (deg/s)
        stats[lbl]["drift1"] = float(np.polyfit(B["t"], np.degrees(B["b1"]), 1)[0])
    R["stats"] = stats

    # ---------------- estimates
    def zpair(B1, B2, k, rel=True):
        z1 = B1["b" + k] - (B1["b1"] if rel else 0)
        z2 = B2["b" + k] - (B2["b1"] if rel else 0)
        return float(np.mean(z1)), float(np.mean(z2))

    zrel = {k: zpair(S1, S2, k) for k in ("2", "3")}
    zraw = {k: zpair(S1, S2, k, rel=False) for k in TAGS}
    P, D_est, dist = solve_map(zrel, s_odom)
    Pc, D_cmd, dist_cmd = solve_map(zrel, s_cmd)
    R["est"] = {"P": P, "D": D_est, "d": dist, "s": s_odom, "D_cmd": D_cmd, "d_cmd": dist_cmd,
                "zrel_deg": {k: [math.degrees(v) for v in zrel[k]] for k in zrel}}
    # parallax per tag (relative bearings) and raw-bearing triangulation
    par, raw = {}, {}
    for k in ("2", "3"):
        tr = two_stop(*zrel[k], s_odom)
        par[k] = {"gamma": math.degrees(tr.gamma), "r1": tr.r1, "r2": tr.r2,
                  "X": tr.m[0], "y": tr.m[1]}
    for k in TAGS:
        tr = two_stop(*zraw[k], s_odom)
        raw[k] = {"b1": math.degrees(zraw[k][0]), "b2": math.degrees(zraw[k][1]),
                  "gamma": math.degrees(tr.gamma), "sin": tr.sin_gamma,
                  "X": tr.m[0] if tr.ok else None, "y": tr.m[1] if tr.ok else None}
    R["parallax"], R["raw"] = par, raw
    xr = [raw[k]["X"] for k in ("2", "3")]
    R["raw_D_mean"] = float(np.mean(xr))
    # Tag 1 with heading-referenced bearings: z = 0 at both stops by definition
    R["tag1_expected_change_deg"] = math.degrees(
        math.atan2(raw["1"]["y"] or 0.0, D_est - s_odom) - math.atan2(raw["1"]["y"] or 0.0, D_est))

    # ---------------- bootstrap over frames (statistical uncertainty of the means)
    rng = np.random.default_rng(1)
    zs1 = {k: S1["b" + k] - S1["b1"] for k in ("2", "3")}
    zs2 = {k: S2["b" + k] - S2["b1"] for k in ("2", "3")}
    boot = {"D": [], "12": [], "13": [], "23": [], "x2": [], "y2": [], "x3": [], "y3": []}
    for _ in range(a.boot):
        i1 = rng.integers(0, S1["n"], S1["n"])
        i2 = rng.integers(0, S2["n"], S2["n"])
        zb = {k: (float(zs1[k][i1].mean()), float(zs2[k][i2].mean())) for k in ("2", "3")}
        Pb, Db, db = solve_map(zb, s_odom)
        boot["D"].append(Db)
        for kk in ("12", "13", "23"):
            boot[kk].append(db[kk])
        boot["x2"].append(Pb["2"][0]); boot["y2"].append(Pb["2"][1])
        boot["x3"].append(Pb["3"][0]); boot["y3"].append(Pb["3"][1])
    R["boot_sd"] = {k: float(np.std(v)) for k, v in boot.items()}

    # ---------------- single-frame-pair cloud (spread of one measurement pair)
    n = min(S1["n"], S2["n"])
    cloud = {"2": [], "3": [], "D": [], "12": [], "13": [], "23": []}
    for i in range(n):
        zi = {k: (float(zs1[k][i]), float(zs2[k][i])) for k in ("2", "3")}
        Pi, Di, di = solve_map(zi, s_odom)
        cloud["2"].append(Pi["2"]); cloud["3"].append(Pi["3"]); cloud["D"].append(Di)
        for kk in ("12", "13", "23"):
            cloud[kk].append(di[kk])
    cov = {k: np.cov(np.array(cloud[k]).T) for k in ("2", "3")}
    R["cloud_sd"] = {k: float(np.std(cloud[k])) for k in ("D", "12", "13", "23")}
    R["cloud_axes"] = {}
    for k in ("2", "3"):
        vals, vecs = np.linalg.eigh(cov[k])
        R["cloud_axes"][k] = {"major": math.sqrt(vals[1]), "minor": math.sqrt(vals[0]),
                              "ratio": math.sqrt(vals[1] / vals[0]),
                              "angle_deg": math.degrees(math.atan2(vecs[1, 1], vecs[0, 1])),
                              "los_deg": math.degrees(math.atan2(P[k][1] - 0, P[k][0] - s_odom / 2))}

    # ---------------- sensitivity (systematic): travel s and field of view
    def est_with(s=s_odom, fov=hfov):
        zz = {}
        for k in ("2", "3"):
            b1 = rebear(S1["u" + k], fov) - rebear(S1["u1"], fov)
            b2 = rebear(S2["u" + k], fov) - rebear(S2["u1"], fov)
            zz[k] = (float(b1.mean()), float(b2.mean()))
        return solve_map(zz, s)
    sens = {}
    ds, dfov = 0.010, 2.0
    for name, kw_p, kw_m, step in (("s", {"s": s_odom + ds}, {"s": s_odom - ds}, ds),
                                   ("fov", {"fov": hfov + dfov}, {"fov": hfov - dfov}, dfov)):
        Pp, Dp, dp = est_with(**kw_p)
        Pm, Dm, dm = est_with(**kw_m)
        sens[name] = {"D": (Dp - Dm) / (2 * step),
                      **{kk: (dp[kk] - dm[kk]) / (2 * step) for kk in ("12", "13", "23")}}
    R["sens"] = sens
    sv = np.linspace(0.48, 0.53, 26)
    sweep_s = [est_with(s=v) for v in sv]
    fv = np.linspace(90, 102, 25)
    sweep_f = [est_with(fov=v) for v in fv]

    # ---------------- scalar EKF of the package (D from ToF), two choices of R
    D_tof = float(meta["D_m"])
    ekf = {}
    sig_cal = float(cal["sigma_rad"])
    sig_stop = math.radians(max(stats["s1"]["zsd2"], stats["s1"]["zsd3"],
                                stats["s2"]["zsd2"], stats["s2"]["zsd3"]))
    for lbl, sig in (("cal", sig_cal), ("stop", sig_stop)):
        ekf[lbl] = {"sigma_deg": math.degrees(sig)}
        for k, y0 in (("2", 0.5), ("3", -0.4)):
            f = run_two_stop_filter(list(zs1[k]), list(zs2[k]), D_tof, s_odom, y0, 0.09, sig * sig)
            ekf[lbl][k] = {"y": f.y_hat, "sd": f.spread, "used": f.n_used, "rej": f.n_rejected,
                           "trace": [(h.y_hat, math.sqrt(h.P), h.accepted) for h in f.history]}
    R["ekf"] = {l: {kk: (vv if not isinstance(vv, dict) else {x: y for x, y in vv.items() if x != "trace"})
                    for kk, vv in e.items()} for l, e in ekf.items()}
    for l in ekf:
        y2, y3 = ekf[l]["2"]["y"], ekf[l]["3"]["y"]
        R["ekf"][l]["d"] = {"12": abs(y2), "13": abs(y3), "23": y2 - y3}

    # ---------------- drive
    dr = {c: np.array([float(r[c]) for r in drive]) for c in drive[0]}
    R["drive"] = {"T": float(meta["T_s"]), "s_cmd": s_cmd, "s_odom": s_odom,
                  "lat_mm": float(meta["odom_lateral_m"]) * 1000, "yaw_deg": float(meta["odom_yaw_deg"]),
                  "max_err_mm": float(np.max(np.abs(dr["x_ref"] - dr["x_odom"]))) * 1000,
                  "vpeak": float(np.max(dr["v_ref"]))}
    R["tof"] = {"median": float(np.median(tof)), "sd_mm": float(np.std(tof)) * 1000, "n": len(tof)}
    R["tape"] = {"D": a.D_tape, "unc": a.D_tape_unc}
    R["hfov"] = hfov
    R["cal"] = cal

    # ================================================================= figures
    # 1. bearing time series, three bursts
    fig, axs = plt.subplots(3, 3, figsize=(7.2, 6.0), sharex="col")
    for c, (lbl, B, title) in enumerate((("cal", CB, "Calibration burst"),
                                         ("s1", S1, "Stop 1"), ("s2", S2, "Stop 2"))):
        for r, k in enumerate(TAGS):
            ax = axs[r, c]
            ax.plot(B["t"], np.degrees(B["b" + k]), ".", ms=2, color=COL[k])
            if r == 0:
                ax.set_title(title)
            if c == 0:
                ax.set_ylabel(f"{SHORT[k]} $\\beta$ (deg)")
            if r == 2:
                ax.set_xlabel("time (s)")
    fig.suptitle("Raw bearings of the three tags during each stationary burst", y=1.0)
    save(fig, a.out, "bearings_time")

    # 2. histograms raw vs relative
    fig, axs = plt.subplots(2, 4, figsize=(7.4, 3.8))
    for c, (B, st_) in enumerate(((S1, "Stop 1"), (S2, "Stop 2"))):
        for j, k in enumerate(("2", "3")):
            ax = axs[c, 2 * j]
            b = np.degrees(B["b" + k]); ax.hist(b - b.mean(), 30, color=COL[k], alpha=0.8)
            ax.set_title(f"{st_}: {SHORT[k]} raw $\\beta$", fontsize=8)
            ax = axs[c, 2 * j + 1]
            z = np.degrees(B["b" + k] - B["b1"]); ax.hist(z - z.mean(), 30, color=COL[k], alpha=0.5)
            ax.set_title(f"{st_}: {SHORT[k]} $z=\\beta-\\beta_1$", fontsize=8)
    for ax in axs.flat:
        ax.set_xlim(-0.8, 0.8)
    for ax in axs[1]:
        ax.set_xlabel("deviation from mean (deg)")
    fig.suptitle("Distribution of single-frame bearings about their mean", y=1.0)
    fig.tight_layout()
    save(fig, a.out, "bearing_hist")

    # 3. relative bearings time series
    fig, axs = plt.subplots(1, 2, figsize=(7.2, 2.6))
    for ax, (B, st_) in zip(axs, ((S1, "Stop 1"), (S2, "Stop 2"))):
        for k in ("2", "3"):
            b = np.degrees(B["b" + k]); z = np.degrees(B["b" + k] - B["b1"])
            ax.plot(B["t"], b - b.mean(), color=COL[k], lw=0.8, alpha=0.5, label=f"{SHORT[k]} raw")
            ax.plot(B["t"], z - z.mean(), color=COL[k], lw=1.4, label=f"{SHORT[k]} relative")
        ax.set_title(st_); ax.set_xlabel("time (s)"); ax.set_ylabel("deviation (deg)")
    axs[0].legend(fontsize=7, ncol=2)
    save(fig, a.out, "relative_time")

    # 4. drive
    fig, axs = plt.subplots(1, 3, figsize=(7.4, 2.5))
    axs[0].plot(dr["t"], dr["x_ref"], "k--", label="reference")
    axs[0].plot(dr["t"], dr["x_odom"], color="#1f5fbf", label="odometry")
    axs[0].set_xlabel("time (s)"); axs[0].set_ylabel("x (m)"); axs[0].legend(fontsize=7)
    axs[1].plot(dr["t"], dr["v_ref"], "k--", label="$v_{ref}$")
    axs[1].plot(dr["t"], dr["vx_cmd"], color="#c62828", label="$v_x$ command")
    axs[1].set_xlabel("time (s)"); axs[1].set_ylabel("m/s"); axs[1].legend(fontsize=7)
    axs[2].plot(dr["t"], dr["y_odom"] * 1000, label="lateral (mm)")
    axs[2].plot(dr["t"], np.degrees(dr["yaw_odom"]) * 10, label="yaw ($\\times$0.1 deg)")
    axs[2].set_xlabel("time (s)"); axs[2].legend(fontsize=7)
    fig.tight_layout()
    save(fig, a.out, "drive")

    # 5. ToF
    fig, ax = plt.subplots(figsize=(3.4, 2.4))
    ax.hist(np.array(tof) * 1000, 12, color="gray")
    ax.axvline(a.D_tape * 1000, color="k", ls="--", label="tape")
    ax.axvline(D_est * 1000, color="#1f5fbf", label="two-stop estimate")
    ax.set_xlabel("distance (mm)"); ax.legend(fontsize=7)
    save(fig, a.out, "tof")

    # 6. map
    fig, ax = plt.subplots(figsize=(6.0, 6.2))
    ax.set_aspect("equal")
    stops = [(0.0, 0.0), (s_odom, 0.0)]
    for (sx, sy), lab in zip(stops, ("Stop 1", "Stop 2")):
        ax.plot(-sy, sx, "ks", ms=7); ax.text(-sy + 0.04, sx - 0.03, lab, fontsize=8)
    ax.annotate("", xy=(0, s_odom - 0.03), xytext=(0, 0.03),
                arrowprops=dict(arrowstyle="->", lw=1.5))
    for k in ("2", "3"):
        for (sx, sy) in stops:
            ax.plot([-sy, -P[k][1]], [sx, P[k][0]], color=COL[k], lw=0.8, alpha=0.7)
        c = np.array(cloud[k])
        ax.plot(-c[:, 1], c[:, 0], ".", ms=1.5, color=COL[k], alpha=0.35)
        cov_ellipse(ax, P[k], cov[k], math.sqrt(5.99), color=COL[k], lw=1.3)
        ax.plot(-P[k][1], P[k][0], "o", color=COL[k], mec="k", ms=7)
        side = -1 if k == "2" else 1
        ax.text(-P[k][1] + side * 0.04, P[k][0] + 0.05, f"{SHORT[k]} ({P[k][0]:.3f}, {P[k][1]:+.3f})",
                fontsize=8, ha="right" if k == "2" else "left")
    ax.plot([-P["2"][1], -P["3"][1]], [P["2"][0], P["3"][0]], "k-", lw=2, alpha=0.4)
    ax.plot(0, D_est, "o", color=COL["1"], mec="k", ms=7)
    ax.text(0.04, D_est - 0.07, f"T1 ({D_est:.3f}, 0)", fontsize=8)
    ax.plot([0, 0], [0, D_est], color=COL["1"], lw=0.8, ls=":")
    ax.axhline(a.D_tape, color="k", ls="--", lw=0.8)
    ax.text(-0.95, a.D_tape + 0.02, f"tape D = {a.D_tape:.3f} m", fontsize=8)
    ax.set_xlim(-1.0, 1.0); ax.set_ylim(-0.15, 1.85)
    ax.set_xlabel("$y$ (m), positive to the left $\\leftarrow$"); ax.set_ylabel("$x$ (m), direction of travel")
    ax.set_xticks(np.arange(-1.0, 1.01, 0.25)); ax.set_xticklabels([f"{-v:+.2f}" for v in np.arange(-1.0, 1.01, 0.25)])
    save(fig, a.out, "map")

    # 7. zoom of the clouds
    fig, axs = plt.subplots(1, 2, figsize=(7.0, 3.2))
    for ax, k in zip(axs, ("2", "3")):
        c = np.array(cloud[k])
        ax.plot(-(c[:, 1] - P[k][1]) * 1000, (c[:, 0] - P[k][0]) * 1000, ".", ms=2, color=COL[k], alpha=0.5)
        cov_ellipse(ax, (0, 0), cov[k] * 1e6, math.sqrt(5.99), color="k", lw=1.2)
        ax.set_aspect("equal"); ax.set_title(NAME[k])
        ax.set_xlabel("$-\\Delta y$ (mm)"); ax.set_ylabel("$\\Delta x$ (mm)")
    fig.tight_layout()
    save(fig, a.out, "clouds")

    # 8. bootstrap distributions
    fig, axs = plt.subplots(1, 4, figsize=(7.4, 2.2))
    for ax, (k, lab, ref) in zip(axs, (("D", "$D$", a.D_tape), ("12", "$d_{12}$", None),
                                       ("13", "$d_{13}$", None), ("23", "$d_{23}$", None))):
        v = np.array(boot[k]) * 1000
        ax.hist(v, 30, color="#555")
        ax.set_title(lab + f"  sd {np.std(v):.2f} mm", fontsize=8)
        ax.set_xlabel("mm")
    fig.tight_layout()
    save(fig, a.out, "bootstrap")

    # 9. sensitivity sweeps
    fig, axs = plt.subplots(1, 2, figsize=(7.2, 2.6))
    for kk, lab in (("12", "$d_{12}$"), ("13", "$d_{13}$"), ("23", "$d_{23}$")):
        axs[0].plot(sv, [w[2][kk] for w in sweep_s], label=lab)
        axs[1].plot(fv, [w[2][kk] for w in sweep_f], label=lab)
    axs[0].plot(sv, [w[1] for w in sweep_s], "k", label="$D$")
    axs[1].plot(fv, [w[1] for w in sweep_f], "k", label="$D$")
    axs[0].axvline(s_odom, color="gray", ls=":"); axs[0].axvline(s_cmd, color="gray", ls="--")
    axs[1].axvline(hfov, color="gray", ls=":")
    axs[0].set_xlabel("travel $s$ used (m)"); axs[1].set_xlabel("horizontal field of view used (deg)")
    axs[0].set_ylabel("m"); axs[0].legend(fontsize=7, ncol=2)
    save(fig, a.out, "sensitivity")

    # 10. EKF traces
    fig, axs = plt.subplots(2, 2, figsize=(7.2, 4.0), sharex=True)
    for c, l in enumerate(("cal", "stop")):
        for k in ("2", "3"):
            tr = ekf[l][k]["trace"]
            y = [t[0] for t in tr]; sd = [t[1] * 1000 for t in tr]
            axs[0, c].plot(y, color=COL[k], label=SHORT[k])
            axs[1, c].semilogy(sd, color=COL[k])
        axs[0, c].set_title(f"$\\sigma_\\beta$ = {ekf[l]['sigma_deg']:.3f} deg "
                            f"({'calibration burst' if l == 'cal' else 'trial bursts'})", fontsize=8)
        axs[1, c].set_xlabel("frame (Stop 1 then Stop 2)")
        axs[0, c].axvline(S1["n"], color="gray", ls=":"); axs[1, c].axvline(S1["n"], color="gray", ls=":")
    axs[0, 0].set_ylabel("$\\hat y$ (m)"); axs[1, 0].set_ylabel("$\\sqrt{P}$ (mm)")
    axs[0, 0].legend(fontsize=7)
    fig.tight_layout()
    save(fig, a.out, "ekf")

    # ================================================================= LaTeX values
    def f(v, nd=3):
        return f"{v:.{nd}f}"
    cmds = {}
    def C(name, val):
        cmds[name] = val
    st1, st2, stc = stats["s1"], stats["s2"], stats["cal"]
    C("Dtape", f(a.D_tape)); C("Dtapeunc", f(a.D_tape_unc * 100, 0))
    C("Dest", f(D_est)); C("Destcmd", f(D_cmd)); C("Dtof", f(R["tof"]["median"]))
    C("Dtofsd", f(R["tof"]["sd_mm"], 1)); C("Ntof", str(R["tof"]["n"]))
    C("Derr", f((D_est - a.D_tape) * 1000, 1)); C("Dtoferr", f((R["tof"]["median"] - a.D_tape) * 1000, 1))
    C("sodom", f(s_odom, 4)); C("scmd", f(s_cmd, 3)); C("Tdrive", f(R["drive"]["T"], 2))
    C("vpeak", f(R["drive"]["vpeak"], 3)); C("latmm", f(R["drive"]["lat_mm"], 1))
    C("yawdrive", f(R["drive"]["yaw_deg"], 2)); C("maxerr", f(R["drive"]["max_err_mm"], 1))
    for k in ("2", "3"):
        K = "B" if k == "2" else "C"
        C(f"x{K}", f(P[k][0])); C(f"y{K}", f"{P[k][1]:+.3f}")
        C(f"gamma{K}", f(par[k]["gamma"], 2))
        C(f"rone{K}", f(par[k]["r1"])); C(f"rtwo{K}", f(par[k]["r2"]))
        C(f"ratio{K}", f(R["cloud_axes"][k]["ratio"], 1))
        C(f"major{K}", f(R["cloud_axes"][k]["major"] * 1000, 1))
        C(f"minor{K}", f(R["cloud_axes"][k]["minor"] * 1000, 2))
        C(f"zone{K}", f(R["est"]["zrel_deg"][k][0])); C(f"ztwo{K}", f(R["est"]["zrel_deg"][k][1]))
        C(f"rawX{K}", f(raw[k]["X"])); C(f"rawy{K}", f"{raw[k]['y']:+.3f}")
    for kk in ("12", "13", "23"):
        K = {"12": "AB", "13": "AC", "23": "BC"}[kk]
        C(f"d{K}", f(dist[kk])); C(f"d{K}cmd", f(dist_cmd[kk]))
        C(f"boot{K}", f(R["boot_sd"][kk] * 1000, 2)); C(f"cloud{K}", f(R["cloud_sd"][kk] * 1000, 1))
        C(f"sens{K}s", f(sens["s"][kk], 2)); C(f"sens{K}f", f(sens["fov"][kk] * 1000, 1))
        C(f"ekfcal{K}", f(R["ekf"]["cal"]["d"][kk])); C(f"ekfstop{K}", f(R["ekf"]["stop"]["d"][kk]))
    C("bootD", f(R["boot_sd"]["D"] * 1000, 2)); C("cloudD", f(R["cloud_sd"]["D"] * 1000, 1))
    C("sensDs", f(sens["s"]["D"], 2)); C("sensDf", f(sens["fov"]["D"] * 1000, 1))
    C("rawgammaA", f(raw["1"]["gamma"], 2)); C("rawsinA", f(raw["1"]["sin"], 4))
    C("rawXA", f(raw["1"]["X"])); C("rawyA", f"{raw['1']['y']:+.3f}")
    C("rawDmean", f(R["raw_D_mean"]))
    C("tagAchange", f(R["tag1_expected_change_deg"], 2))
    for l in ("cal", "s1", "s2"):
        L = {"cal": "C", "s1": "I", "s2": "II"}[l]
        C(f"n{L}", str(stats[l]["n"])); C(f"dur{L}", f(stats[l]["dur"], 1)); C(f"rate{L}", f(stats[l]["rate"], 1))
        C(f"drift{L}", f(stats[l]["drift1"], 3))
        for k in TAGS:
            K = "ABC"[int(k) - 1]
            C(f"mean{L}{K}", f"{stats[l]['mean' + k]:+.3f}"); C(f"sd{L}{K}", f(stats[l]["sd" + k], 3))
            if k != "1":
                C(f"zmean{L}{K}", f"{stats[l]['zmean' + k]:+.3f}"); C(f"zsd{L}{K}", f(stats[l]["zsd" + k], 3))
    C("sigcal", f(math.degrees(sig_cal), 4)); C("sigstop", f(math.degrees(sig_stop), 3))
    for l, L in (("cal", "Cal"), ("stop", "Stop")):
        for k in ("2", "3"):
            K = "B" if k == "2" else "C"
            e = R["ekf"][l][k]
            C(f"ekf{L}y{K}", f"{e['y']:+.4f}"); C(f"ekf{L}sd{K}", f(e["sd"] * 1000, 2))
            C(f"ekf{L}used{K}", str(e["used"])); C(f"ekf{L}rej{K}", str(e["rej"]))
    C("hfov", f(hfov, 0)); C("Rcal", f"{cal['R']:.2e}")
    with open(os.path.join(a.out, "results.tex"), "w") as fh:
        fh.write("% generated by: ros2 run phase5_mapping latex_report -- do not edit\n")
        for k, v in cmds.items():
            fh.write(f"\\newcommand{{\\{k}}}{{{v}}}\n")
    def js(o):
        if isinstance(o, dict):
            return {str(k): js(v) for k, v in o.items()}
        if isinstance(o, (list, tuple)):
            return [js(v) for v in o]
        if isinstance(o, (np.floating, np.integer)):
            return o.item()
        return o
    json.dump(js(R), open(os.path.join(a.out, "results.json"), "w"), indent=1)
    print(f"wrote {a.out}/results.tex, results.json and {len(os.listdir(os.path.join(a.out, 'figures')))} figure files")
    for k, v in cmds.items():
        print(f"  {k} = {v}")


if __name__ == "__main__":
    main()
