# phase5_mapping — SCE 672 Phase 5 (Lecture 14B v5.x)

The project maps three tags from bearings with a RoboMaster EP. The robot measures D, logs bearings at Stop 1, drives **s = D/2 on a rest-to-rest cubic**, and logs bearings at Stop 2. Two **scalar EKFs**, one per side tag, then estimate y₂ and y₃ and the three tag-to-tag distances with their spreads. Everything is logged, so the estimate and the report can be reproduced from the data.

```
phase5_mapping/
  core/          pure Python, no ROS: geometry, ekf, trajectory, driver, datalog, analysis, report, sim
  nodes/         ep_bridge (DJI SDK or simulator), mission (calibrate / trial), cubic_drive (move only)
  tools/         estimate, tape, report, simulate, fov_cal  (command-line)
test/            test_slide14_15.py reproduces slide 14, A6 and slide 15; trajectory + pipeline tests
config/          phase5_params.yaml
launch/          bridge.launch.py, sim_trial.launch.py
docs/            DATA_FORMAT.md
```

## Install

```bash
# ROS 2 Humble or newer
mkdir -p ~/phase5_ws/src && cd ~/phase5_ws/src   # put phase5_mapping here
pip install robomaster          # DJI RoboMaster SDK (real robot only; needs Python 3.6-3.8 on some setups, see note)
cd ~/phase5_ws && colcon build --symlink-install && source install/setup.bash
python3 -m pytest src/phase5_mapping/test -v     # slide 14 / A6 / slide 15 tests, no ROS needed
```

> **SDK note.** DJI's `robomaster` wheel is officially built for Python 3.6–3.8. If `pip install robomaster` fails on Ubuntu 22.04 (Python 3.10), use a community build (`pip install robomaster` from a fork) or run the bridge from a Python 3.8 venv. Only `ep_bridge` needs the SDK. Everything else is plain ROS 2.

## AprilTags, live viewer, report (additions)

- **AprilTag detection on the PC** (`ep_bridge`, `detector: "apriltag"`, default). The bridge decodes the EP's 720p
  video and detects tags with `pupil_apriltags` (`apriltag_family`, default `tag25h9`; `tag_ids` are AprilTag IDs for
  Tag 1 centre, Tag 2 left, Tag 3 right). Set `detector: "dji"` to use the EP's built-in DJI marker recognition instead.
  Install: `pip install pupil-apriltags av opencv-python`.
- **Video decoder.** The SDK's compiled `libmedia_codec` has no build for Python >= 3.9; `phase5_mapping/vendor/libmedia_codec.py`
  is an FFmpeg (PyAV) replacement that the bridge loads automatically.
- **Live top view:** `ros2 run phase5_mapping tag_viewer` (press R to re-zero the pose).
- **Fixed travel:** `-p drive_s_m:=0.5` drives 0.5 m instead of D/2. Bearing frames logged while driving go to `drive_bearings.csv`.
- **Report:** `ros2 run phase5_mapping latex_report --data <data_dir> --trial 1 --out report` computes the two-stop map,
  bootstrap and sensitivity analysis, and writes all figures and `results.tex` for `report/report.tex`.

## The frame (slide 4)

The origin is the camera at Stop 1. x points toward Tag 1 and **y is positive to the left**. Tag 2 is on the left (y₂ > 0), and Tag 3 is on the right (y₃ < 0). The bridge converts DJI conventions (y to the right, yaw clockwise) to ROS conventions (y to the left, yaw counter-clockwise).

## Before the trials

1. **Layout (A3).** Use 1.6 ≤ D ≤ 2.6 m. Keep each side tag within D/4 of Tag 1, and make |y₂| ≠ |y₃|. Mount all three tags on one straight board, square to the path. Set `tag_ids` to the DJI marker names you printed (default "1", "2", "3").
2. **Camera FOV.** Bearings come from the marker's image column through a pinhole model with `hfov_deg`. A wrong FOV scales every bearing and biases y₂ and y₃. Check it once: park at a taped distance, log a stop, then run
   `ros2 run phase5_mapping fov_cal --csv <trial>/stop2_bearings.csv --a 1.20 --y2 0.600 --y3 -0.450`
   and put the result in `config/phase5_params.yaml` (both nodes).
3. **ToF offset.** `tof_offset_m` is added to the sensor reading so that D is measured from the *camera* to the board.

## Running (real robot)

Terminal 1, the bridge:
```bash
ros2 launch phase5_mapping bridge.launch.py backend:=sdk
```
Terminal 2, calibrate once (park at Stop 2):
```bash
ros2 run phase5_mapping mission --ros-args --params-file \
  $(ros2 pkg prefix phase5_mapping)/share/phase5_mapping/config/phase5_params.yaml -p mode:=calibrate
```
This writes `calibration/calibration.json` with R = std(β₂ − β₁)². It also records std(β₂)² for reference.

Then run five trials, one at a time (put the robot back at Stop 1 each time):
```bash
ros2 run phase5_mapping mission --ros-args --params-file <same yaml> -p mode:=trial -p trial_id:=1
```
The mission stops for Enter at each step: Stop 1 → (ToF D, 200 frames) → cubic move → Stop 2 → (200 frames) → filter.

After each trial, **tape** the drive and the three distances:
```bash
ros2 run phase5_mapping tape --trial ~/phase5_data/trials/trial_01 \
  --travel 1.196 --d12 0.601 --d13 0.452 --d23 1.052   # metres; optional --D 2.400
```
Then build the report:
```bash
ros2 run phase5_mapping report --data ~/phase5_data
```
This writes `report/phase5_report.md`, `report/figures/*.png` and `report/tables/*.csv`.

## Testing the move alone

```bash
ros2 run phase5_mapping cubic_drive --ros-args -p distance:=1.2 -p log_csv:=/tmp/drive.csv
```

## Rehearse without the robot

```bash
ros2 launch phase5_mapping sim_trial.launch.py trial_id:=1 data_dir:=~/phase5_sim   # nodes + simulator
ros2 run phase5_mapping simulate --data ~/phase5_sim --trials 5                     # offline, instant
ros2 run phase5_mapping report --data ~/phase5_sim
```
Simulated trials have `"simulated": true` in `meta.json`. **Do not submit them.**

## The cubic (half-distance move, 15 marks)

x_ref(t) = (D/2)(3τ² − 2τ³) and v_ref(t) = (3D/T)·τ(1 − τ), with τ = t/T. Both ends are at rest, and y_ref = 0 with the heading held at 0 (toward Tag 1).
The command is the feed-forward v_ref plus P feedback on the odometry error: vx = v_ref + kx(x_ref − x), vy = −ky·y, ωz = −kyaw·yaw. After T, the robot holds the end position until it is within 3 mm (or 2 s pass), then stops. T is the shortest time that keeps the peak speed 1.5 s/T ≤ `v_peak_max` and the peak acceleration 6 s/T² ≤ `a_peak_max`. You can also set it directly with `drive.T_s`. Every sample (x_ref, v_ref, odometry, command) goes to `drive.csv`.

## The filter (slides 13–14, A4–A5)

For each reading of tag i: z = (βᵢ − β₁)·π/180. The range is a = D at Stop 1 and D − s at Stop 2.
h = atan(ŷ/a), e = z − h, q = a² + ŷ², H = a/q, S = H²P + R, K = PH/S.
A reading is **rejected and counted** if e²/S > 3.84. Otherwise ŷ ← ŷ + Ke and P ← P − K²S (P must fall).
Each tag's estimate and variance carry from Stop 1 into Stop 2. The distances are d₁₂ = |ŷ₂|, d₁₃ = |ŷ₃| and d₂₃ = |ŷ₂ − ŷ₃|, with spreads σ₁₂ = √P₂, σ₁₃ = √P₃ and σ₂₃ = √(P₂ + P₃).
The report also re-runs the filter with s = taped travel (sensitivity check). This shows how much of the error comes from the drive.

## Hand-in checklist (A11)
- [ ] 5 trials: D, odometry and taped travel, three estimated and three taped distances, errors (estimate − tape)
- [ ] Per pair: mean absolute error, range of errors, signed mean error → `report/tables/pair_stats.csv`
- [ ] GitHub repo with the filter and `test/test_slide14_15.py` (CI workflow in `.github/workflows/test.yml`)
- [ ] Video on the course YouTube channel
