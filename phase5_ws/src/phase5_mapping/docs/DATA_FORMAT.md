# Phase 5 data format

Send the whole `data_dir` folder (default `~/phase5_data`) zipped. The report is rebuilt from these files alone.

```
phase5_data/
  calibration/
    calibration.json     n_frames, sigma_rad, R (= sigma^2 of z = beta2 - beta1), sigma_beta2_rad, R_beta2
    calib_bearings.csv
  trials/trial_01/ ... trial_05/
    meta.json
    tof.csv
    stop1_bearings.csv
    stop2_bearings.csv
    drive.csv
    tape.yaml            <- you fill this in
    ekf_trace.csv        (regenerated)
    result.json          (regenerated)
```

## Bearing CSVs (`stop1_bearings.csv`, `stop2_bearings.csv`, `calib_bearings.csv`)
| column | meaning |
|---|---|
| frame | 0, 1, 2 … every frame received while logging |
| t | timestamp (s) |
| beta1_deg, beta2_deg, beta3_deg | bearing of Tag 1/2/3 from the heading, degrees, **left +**; empty if the tag was not identified in that frame |
| u1, u2, u3 | the marker centre's normalized image column (0 = left edge), kept so bearings can be recomputed with a corrected FOV |

z = (βᵢ − β₁) is formed per frame, so a frame without Tag 1 gives no reading.

## `drive.csv`
`t, x_ref, v_ref, x_odom, y_odom, yaw_odom, vx_cmd, vy_cmd, wz_cmd`. The odometry is expressed in the Stop-1 frame (m, rad). The commands use the body frame (m/s, rad/s, ROS convention).

## `meta.json` (key fields)
`D_m` (ToF median + offset), `s_m` (= D/2), `T_s`, `odom_travel_m`, `odom_lateral_m`, `odom_yaw_deg`, `init` (eye guesses), `P0`, `R`, `gate`, `hfov_deg`, `tag_ids`, `simulated`.

## `tape.yaml`
```yaml
taped_travel_m: 1.196   # actual drive, Stop 1 -> Stop 2 (tape)
D_tape_m: 2.400         # optional tape check of D
d12_m: 0.601            # Tag 1 centre <-> Tag 2 centre
d13_m: 0.452
d23_m: 1.052
notes: "anything odd: re-placed board, tag partly hidden, ..."
```

## If you logged data another way
Convert it to the bearing CSV columns above (degrees, left +) and write a minimal `meta.json`:
```json
{"trial_id": 1, "D_m": 2.40, "s_m": 1.20, "odom_travel_m": 1.198,
 "init": {"2": 0.5, "3": -0.4}, "P0": 0.09, "R": 4e-6, "gate": 3.84}
```
