"""Generate SIMULATED trial folders (same format as the robot) to rehearse
the pipeline: estimate -> tape -> report. Never submit these as real data.

  ros2 run phase5_mapping simulate --data ~/phase5_sim --trials 5
"""
import argparse
import math
import os
import statistics
import time

import yaml

from ..core.datalog import (BEARING_COLS, DRIVE_COLS, trial_dir, write_csv, write_json,
                            estimate_trial)
from ..core.sim import SimArena
from ..core.trajectory import CubicProfile, choose_duration, TrackingGains, tracking_command


def log_frames(sim, n, t0=0.0, rate=10.0):
    rows = []
    for k in range(n):
        b = sim.bearings()
        rows.append([k, t0 + k / rate, b["1"][0], b["2"][0], b["3"][0],
                     b["1"][1], b["2"][1], b["3"][1]])
    return rows


def simulate_trial(data_dir, trial_id, D, y2, y3, seed, frames=200, R=4e-6,
                   init=None, P0=0.09, hfov=96.0, v_max=0.3, a_max=0.3):
    sim = SimArena(D=D, y2=y2, y3=y3, seed=seed, hfov_deg=hfov)
    folder = trial_dir(data_dir, trial_id)
    os.makedirs(folder, exist_ok=True)
    tof = [sim.tof() for _ in range(30)]
    D_meas = statistics.median(tof)
    write_csv(os.path.join(folder, "tof.csv"), ["t", "range_m"],
              [[i * 0.1, r] for i, r in enumerate(tof)])
    write_csv(os.path.join(folder, "stop1_bearings.csv"), BEARING_COLS, log_frames(sim, frames))

    s = D_meas / 2.0
    T = choose_duration(s, v_max, a_max)
    prof, g, dt = CubicProfile(s, T), TrackingGains(), 0.02
    rows, t = [], 0.0
    while t <= T + 1.0:
        vx, vy, wz = tracking_command(prof, t, sim.ox, sim.oy, sim.oyaw, g)
        if t > T and abs(prof.position(T) - sim.ox) < 0.003:
            vx = vy = wz = 0.0
        rows.append([t, prof.position(t), prof.velocity(t), sim.ox, sim.oy, sim.oyaw, vx, vy, wz])
        sim.step(vx, vy, wz, dt)
        t += dt
    write_csv(os.path.join(folder, "drive.csv"), DRIVE_COLS, rows)
    odom_travel = sim.ox
    true_travel = sim.x
    write_csv(os.path.join(folder, "stop2_bearings.csv"), BEARING_COLS,
              log_frames(sim, frames, t0=100.0))
    meta = {
        "trial_id": trial_id, "simulated": True,
        "started": time.strftime("%Y-%m-%d %H:%M:%S"),
        "D_m": D_meas, "D_source": "tof", "tof_offset_m": 0.0, "tof_samples": len(tof),
        "s_m": s, "T_s": T, "odom_travel_m": odom_travel,
        "tag_ids": {"1": "1", "2": "2", "3": "3"}, "frames_per_stop": frames,
        "init": init or {"2": 0.5, "3": -0.4}, "P0": P0, "R": R, "gate": 3.84,
        "hfov_deg": hfov,
    }
    write_json(os.path.join(folder, "meta.json"), meta)
    # fake tape: truth plus 1 mm reading noise
    rng = sim.rng
    tape = {
        "taped_travel_m": round(true_travel + rng.gauss(0, 0.001), 4),
        "D_tape_m": round(D, 3),
        "d12_m": round(abs(y2) + rng.gauss(0, 0.001), 4),
        "d13_m": round(abs(y3) + rng.gauss(0, 0.001), 4),
        "d23_m": round(abs(y2 - y3) + rng.gauss(0, 0.001), 4),
        "notes": "SIMULATED",
    }
    with open(os.path.join(folder, "tape.yaml"), "w") as fh:
        yaml.safe_dump(tape, fh, sort_keys=False)
    return estimate_trial(folder)


def write_sim_calibration(data_dir, D=2.4, y2=0.6, y3=-0.45, n=200, seed=99):
    sim = SimArena(D=D, y2=y2, y3=y3, seed=seed, outlier_prob=0.0)
    sim.x = sim.ox = D / 2
    rows = log_frames(sim, n)
    folder = os.path.join(data_dir, "calibration")
    os.makedirs(folder, exist_ok=True)
    write_csv(os.path.join(folder, "calib_bearings.csv"), BEARING_COLS, rows)
    z = [math.radians(r[3] - r[2]) for r in rows]
    b2 = [math.radians(r[3]) for r in rows]
    sig = statistics.stdev(z)
    cal = {"n_frames": n, "sigma_rad": sig, "R": sig * sig,
           "sigma_beta2_rad": statistics.stdev(b2), "R_beta2": statistics.stdev(b2) ** 2,
           "simulated": True}
    write_json(os.path.join(folder, "calibration.json"), cal)
    return cal


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--data", default=os.path.expanduser("~/phase5_sim"))
    ap.add_argument("--trials", type=int, default=5)
    ap.add_argument("--D", type=float, default=2.4)
    ap.add_argument("--y2", type=float, default=0.60)
    ap.add_argument("--y3", type=float, default=-0.45)
    a = ap.parse_args(argv)
    cal = write_sim_calibration(a.data, a.D, a.y2, a.y3)
    for i in range(1, a.trials + 1):
        D = a.D + 0.01 * (i - 3)
        r = simulate_trial(a.data, i, D, a.y2, a.y3, seed=i, R=cal["R"])
        d = r["distances"]
        print(f"trial {i}: D={r['D_m']:.3f}  d12={d['d12']:.4f}  d13={d['d13']:.4f}  "
              f"d23={d['d23']:.4f} ± {d['s23']*1000:.2f} mm")
    print(f"SIMULATED data written to {a.data}")


if __name__ == "__main__":
    main()
