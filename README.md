# Mapping Three Tags from Bearings with the RoboMaster EP

SCE 672 Advanced Robotics, Term Project Phase 5.
Muhammad Qaisar Ali (202527870).

A RoboMaster EP measures the bearing of three AprilTags at a first stop, drives 0.5 m straight ahead on a
rest-to-rest cubic profile, and measures the bearings again at a second stop. Two triangles, one per stop,
give the position of each side tag. Bearings are referenced to the centre tag so that rotation of the
camera cancels. No range sensor is used in the estimate.

## Results (trial 1)

| Quantity | Estimate | Tape |
|---|---|---|
| D, Stop 1 to tag line | 1.470 m | 1.470 m ± 0.01 m (ToF sensor: 1.460 m) |
| d12, centre to left tag | 0.513 m | within 1 cm |
| d13, centre to right tag | 0.456 m | within 1 cm |
| d23, left to right tag | 0.970 m | within 1 cm |

Statistical uncertainty (bootstrap over about 200 frames per stop) is below 0.2 mm. The accuracy is limited
by the travel distance (about 29 mm in D per 10 mm of travel error) and the camera field of view. Full
analysis in [report/phase5_report.pdf](report/phase5_report.pdf).

![map](report/figures/map.png)

## Repository layout

```
phase5_ws/src/phase5_mapping/   ROS 2 (Jazzy) Python package
  phase5_mapping/nodes/         ep_bridge, mission, tag_viewer, cubic_drive
  phase5_mapping/core/          triangulation, filters, trajectory, logging (no ROS)
  phase5_mapping/tools/         latex_report and other command-line tools
  phase5_mapping/vendor/        FFmpeg-based replacement for the SDK's video decoder
  config/phase5_params.yaml     all parameters (AprilTag family and IDs, gains, ...)
  test/                         pytest suite
data/                           logged data: noise burst and trial 1 (CSV + JSON)
report/                         LaTeX report, generated values (results.tex) and figures
```

## Requirements

Ubuntu 24.04, ROS 2 Jazzy, Python 3.12, and

```bash
pip install robomaster pupil-apriltags av opencv-python
```

## Build and test

```bash
cd phase5_ws
colcon build --symlink-install && source install/setup.bash
python3 -m pytest src/phase5_mapping/test -q
```

## Running with the robot

Connect the workstation to the robot's Wi-Fi access point.

```bash
# terminal 1: bridge (video decoding and AprilTag detection on the PC)
ros2 launch phase5_mapping bridge.launch.py backend:=sdk
# terminal 2: live top view, to check that all three tags are detected
ros2 run phase5_mapping tag_viewer
# terminal 3: noise burst, then the trial with a 0.5 m drive
CFG=$(ros2 pkg prefix phase5_mapping)/share/phase5_mapping/config/phase5_params.yaml
ros2 run phase5_mapping mission --ros-args --params-file $CFG -p mode:=calibrate
ros2 run phase5_mapping mission --ros-args --params-file $CFG -p mode:=trial -p trial_id:=1 -p drive_s_m:=0.5
```

Without the robot, `ros2 launch phase5_mapping sim_trial.launch.py` runs the same mission against a simulator.

## Rebuilding the report

```bash
ros2 run phase5_mapping latex_report --data data --trial 1 --out report
```

This recomputes every number and figure. Compile `report/report.tex` with pdfLaTeX (for example on Overleaf:
upload the `report` folder and compile `report.tex`).
