"""Phase 5 mission: runs one calibration or one trial and logs everything.

  mode:=calibrate  park at Stop 2, log N frames, R = std(z2)^2   (A2 step 4)
  mode:=trial      Stop 1: ToF -> D, log N frames; cubic move s = D/2;
                   Stop 2: log N frames; run both scalar EKFs; write result.

Run with `ros2 run` (not launch) so the Enter prompts work:
  ros2 run phase5_mapping mission --ros-args --params-file <yaml> -p mode:=trial -p trial_id:=1
"""
import json
import math
import os
import statistics
import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Range
from std_msgs.msg import String

from ..core.datalog import (BEARING_COLS, DRIVE_COLS, trial_dir, write_csv, write_json,
                            read_json, estimate_trial, ensure_tape_template)
from ..core.driver import run_cubic, to_start_frame
from ..core.geometry import planned_bearings, check_layout
from ..core.trajectory import TrackingGains, choose_duration


def quat_to_yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Phase5Mission(Node):
    def __init__(self):
        super().__init__("phase5_mission")
        p = self.declare_parameter
        self.mode = p("mode", "trial").value
        self.trial_id = int(p("trial_id", 1).value)
        self.data_dir = os.path.expanduser(p("data_dir", "~/phase5_data").value)
        self.frames = int(p("frames_per_stop", 200).value)
        self.frame_timeout = float(p("frame_timeout_s", 60.0).value)
        self.interactive = bool(p("interactive", True).value)
        self.overwrite = bool(p("overwrite", False).value)
        self.D_source = p("D_source", "tof").value              # 'tof' | 'param'
        self.D_param = float(p("D_m", 2.4).value)
        self.tof_samples = int(p("tof_samples", 30).value)
        self.drive_s = float(p("drive_s_m", 0.0).value)         # 0 -> s = D/2 (slide), else fixed travel
        self.tof_offset = float(p("tof_offset_m", 0.0).value)
        self.init_y2 = float(p("init_y2", 0.5).value)
        self.init_y3 = float(p("init_y3", -0.4).value)
        self.P0 = float(p("P0", 0.09).value)
        self.R_param = float(p("R", 0.0).value)                 # 0 -> read calibration.json
        self.gate = float(p("gate", 3.84).value)
        self.hfov = float(p("hfov_deg", 96.0).value)
        self.tag_ids = [str(x) for x in p("tag_ids", ["1", "2", "3"]).value]
        self.T_param = float(p("drive.T_s", 0.0).value)         # 0 -> choose from limits
        self.v_max = float(p("drive.v_peak_max", 0.30).value)
        self.a_max = float(p("drive.a_peak_max", 0.30).value)
        self.gains = TrackingGains(kx=float(p("drive.kx", 1.5).value),
                                   ky=float(p("drive.ky", 1.5).value),
                                   kyaw=float(p("drive.kyaw", 2.0).value),
                                   v_max=float(p("drive.v_cmd_max", 0.5).value),
                                   w_max=float(p("drive.w_cmd_max", 0.8).value))
        self.rate_hz = float(p("drive.rate_hz", 50.0).value)

        self.lock = threading.Lock()
        self.pose = None
        self.ranges = []
        self.frames_buf = []
        self.recording = False
        self.create_subscription(String, "/phase5/tag_bearings", self.on_bearings, 50)
        self.create_subscription(Range, "/phase5/range", self.on_range, 20)
        self.create_subscription(Odometry, "/odom", self.on_odom, 50)
        self.pub_cmd = self.create_publisher(Twist, "/cmd_vel", 10)
        self.abort = False

    # ---------------------------------------------------------------- callbacks
    def on_bearings(self, msg):
        if not self.recording:
            return
        d = json.loads(msg.data)
        tags = d.get("tags", {})
        row = {"t": d.get("stamp", 0.0)}
        for k in ("1", "2", "3"):
            v = tags.get(k)
            row[f"beta{k}_deg"] = float(v["bearing_deg"]) if v else float("nan")
            row[f"u{k}"] = float(v.get("u", float("nan"))) if v else float("nan")
        with self.lock:
            row["pose"] = self.pose          # odometry at the frame's arrival (Part D, step D4)
            self.frames_buf.append(row)

    def on_range(self, msg):
        with self.lock:
            self.ranges.append((time.monotonic(), float(msg.range)))
            self.ranges = self.ranges[-500:]

    def on_odom(self, msg):
        p = msg.pose.pose
        with self.lock:
            self.pose = (p.position.x, p.position.y, quat_to_yaw(p.orientation))

    # ---------------------------------------------------------------- helpers
    def get_pose(self):
        with self.lock:
            return self.pose

    def send(self, vx, vy, wz):
        m = Twist()
        m.linear.x, m.linear.y, m.angular.z = float(vx), float(vy), float(wz)
        self.pub_cmd.publish(m)

    def stop(self):
        for _ in range(3):
            self.send(0.0, 0.0, 0.0)
            time.sleep(0.03)

    def pause(self, text):
        self.get_logger().info(text)
        if self.interactive:
            input(f"\n>>> {text}\n    Press Enter to continue (Ctrl-C to abort)... ")

    def wait_for_inputs(self, need_range):
        t0 = time.monotonic()
        while time.monotonic() - t0 < 15.0:
            with self.lock:
                ok = self.pose is not None and (self.ranges or not need_range)
            if ok:
                return
            time.sleep(0.1)
        raise RuntimeError("No /odom" + (" or /phase5/range" if need_range else "") +
                           " received — is the ep_bridge running?")

    def log_frames(self, n, need=("1", "2", "3")):
        """Record frames until n frames contain Tag 1 and both side tags.
        Every received frame is kept (missing tags are NaN)."""
        with self.lock:
            self.frames_buf = []
        self.recording = True
        t0 = time.monotonic()
        while True:
            with self.lock:
                good = sum(all(not math.isnan(r[f"beta{k}_deg"]) for k in need)
                           for r in self.frames_buf)
                total = len(self.frames_buf)
            if good >= n:
                break
            if time.monotonic() - t0 > self.frame_timeout:
                self.get_logger().warn(f"timeout: only {good}/{n} complete frames "
                                       f"({total} received)")
                break
            time.sleep(0.05)
        self.recording = False
        with self.lock:
            rows = list(self.frames_buf)
        out = [[k, r["t"], r["beta1_deg"], r["beta2_deg"], r["beta3_deg"],
                r["u1"], r["u2"], r["u3"]] for k, r in enumerate(rows)]
        self.get_logger().info(f"logged {len(out)} frames ({good} with all three tags)")
        return out

    def summarize(self, rows, label):
        for k in ("2", "3"):
            col = int(k) + 1    # row = [frame, t, beta1, beta2, beta3, u1, u2, u3]
            z = [r[col] - r[2] for r in rows
                 if not (math.isnan(r[2]) or math.isnan(r[col]))]
            if z:
                self.get_logger().info(f"{label}: Tag {k} z mean {statistics.mean(z):+.3f} deg "
                                       f"(n={len(z)})")
        b1 = [r[2] for r in rows if not math.isnan(r[2])]
        if b1:
            self.get_logger().info(f"{label}: Tag 1 raw bearing mean {statistics.mean(b1):+.3f} deg "
                                   "(should be close to 0)")

    def read_R(self):
        if self.R_param > 0:
            return self.R_param, "param"
        path = os.path.join(self.data_dir, "calibration", "calibration.json")
        if os.path.exists(path):
            return float(read_json(path)["R"]), path
        self.get_logger().warn("No calibration found; using R = 4e-6 (slide 12 example). "
                               "Run mode:=calibrate first!")
        return 4e-6, "default"

    # ---------------------------------------------------------------- modes
    def run(self):
        if self.mode == "calibrate":
            self.run_calibration()
        elif self.mode == "trial":
            self.run_trial()
        else:
            raise SystemExit(f"unknown mode {self.mode}")

    def run_calibration(self):
        self.wait_for_inputs(need_range=False)
        self.pause("CALIBRATION: park the robot at Stop 2, facing Tag 1, all tags visible.")
        rows = self.log_frames(self.frames, need=("1", "2"))
        folder = os.path.join(self.data_dir, "calibration")
        os.makedirs(folder, exist_ok=True)
        write_csv(os.path.join(folder, "calib_bearings.csv"), BEARING_COLS, rows)
        z = [math.radians(r[3] - r[2]) for r in rows if not (math.isnan(r[2]) or math.isnan(r[3]))]
        b2 = [math.radians(r[3]) for r in rows if not math.isnan(r[3])]
        if len(z) < 10:
            raise RuntimeError("too few frames with Tag 1 and Tag 2")
        sig = statistics.stdev(z)
        cal = {"n_frames": len(z), "sigma_rad": sig, "R": sig * sig,
               "sigma_beta2_rad": statistics.stdev(b2), "R_beta2": statistics.stdev(b2) ** 2,
               "mean_z_rad": statistics.mean(z), "hfov_deg": self.hfov,
               "time": time.strftime("%Y-%m-%d %H:%M:%S")}
        write_json(os.path.join(folder, "calibration.json"), cal)
        self.get_logger().info(f"sigma = {sig:.5f} rad ({math.degrees(sig):.3f} deg), R = {sig*sig:.3e}"
                               f"  | std(beta2) alone = {cal['sigma_beta2_rad']:.5f} rad")

    def run_trial(self):
        folder = trial_dir(self.data_dir, self.trial_id)
        if os.path.exists(os.path.join(folder, "meta.json")) and not self.overwrite:
            raise SystemExit(f"{folder} exists. Use another trial_id or -p overwrite:=true")
        os.makedirs(folder, exist_ok=True)
        R, R_src = self.read_R()
        self.wait_for_inputs(need_range=(self.D_source == "tof"))

        # ---- Stop 1: D
        self.pause(f"TRIAL {self.trial_id}: robot at Stop 1, facing Tag 1, board square to the path.")
        tof_rows = []
        if self.D_source == "tof":
            with self.lock:
                self.ranges = []
            t0 = time.monotonic()
            while len(tof_rows) < self.tof_samples and time.monotonic() - t0 < 10:
                with self.lock:
                    tof_rows = list(self.ranges)
                time.sleep(0.05)
            vals = [r for _, r in tof_rows]
            D = statistics.median(vals) + self.tof_offset
            self.get_logger().info(f"ToF median {statistics.median(vals):.4f} m "
                                   f"(sd {statistics.pstdev(vals)*1000:.1f} mm) + offset "
                                   f"{self.tof_offset:.3f} -> D = {D:.4f} m")
        else:
            D = self.D_param
            self.get_logger().info(f"D from parameter: {D:.4f} m")
        write_csv(os.path.join(folder, "tof.csv"), ["t", "range_m"],
                  [[t - tof_rows[0][0], r] for t, r in tof_rows] if tof_rows else [])
        if not 1.6 <= D <= 2.6:
            self.get_logger().warn(f"D = {D:.3f} m is outside 1.6-2.6 m (slide A3)")
        for prob in check_layout(D, self.init_y2, self.init_y3):
            self.get_logger().warn("layout (eye guesses): " + prob)
        plan = planned_bearings(D, self.init_y2, self.init_y3)
        self.get_logger().info(f"planned (eye guess) Stop 1: T2 {plan['stop1']['2']:+.2f}, "
                               f"T3 {plan['stop1']['3']:+.2f} | Stop 2: T2 {plan['stop2']['2']:+.2f}, "
                               f"T3 {plan['stop2']['3']:+.2f} deg")

        # ---- Stop 1: bearings
        st1 = self.log_frames(self.frames)
        write_csv(os.path.join(folder, "stop1_bearings.csv"), BEARING_COLS, st1)
        self.summarize(st1, "Stop 1")

        # ---- drive s on the cubic (D/2 by default)
        s = self.drive_s if self.drive_s > 0 else D / 2.0
        if s >= D - 0.3:
            raise SystemExit(f"s = {s:.3f} m would bring the robot within 0.3 m of the board (D = {D:.3f})")
        T = self.T_param if self.T_param > 0 else choose_duration(s, self.v_max, self.a_max)
        self.pause(f"About to drive s = {s:.4f} m on a cubic, T = {T:.2f} s "
                   f"(peak {1.5*s/T:.3f} m/s). Clear the path.")
        start_pose = self.get_pose()
        with self.lock:
            self.frames_buf = []
        self.recording = True                 # bearings while moving, with odometry pose
        res = run_cubic(self.get_pose, self.send, s, T, self.gains, self.rate_hz,
                        stop_flag=lambda: self.abort)
        self.recording = False
        with self.lock:
            moving = list(self.frames_buf)
        mv_rows = []
        for k, r in enumerate(moving):
            if r.get("pose") is None:
                continue
            x, y, yaw = to_start_frame(r["pose"], start_pose)
            mv_rows.append([k, r["t"], x, y, yaw, r["beta1_deg"], r["beta2_deg"], r["beta3_deg"],
                            r["u1"], r["u2"], r["u3"]])
        write_csv(os.path.join(folder, "drive_bearings.csv"),
                  ["frame", "t", "x", "y", "yaw", "beta1_deg", "beta2_deg", "beta3_deg",
                   "u1", "u2", "u3"], mv_rows)
        self.get_logger().info(f"logged {len(mv_rows)} bearing frames while driving")
        write_csv(os.path.join(folder, "drive.csv"), DRIVE_COLS, res["rows"])
        self.get_logger().info(f"odometry travel {res['odom_travel_m']:.4f} m "
                               f"(cmd {s:.4f}), lateral {res['odom_lateral_m']*1000:+.1f} mm, "
                               f"yaw {res['odom_yaw_deg']:+.2f} deg")

        # ---- Stop 2: bearings
        self.pause("At Stop 2. Check all three tags are identified (do NOT move the robot).")
        st2 = self.log_frames(self.frames)
        write_csv(os.path.join(folder, "stop2_bearings.csv"), BEARING_COLS, st2)
        self.summarize(st2, "Stop 2")

        meta = {
            "trial_id": self.trial_id, "simulated": False,
            "started": time.strftime("%Y-%m-%d %H:%M:%S"),
            "D_m": D, "D_source": self.D_source, "tof_offset_m": self.tof_offset,
            "tof_samples": len(tof_rows), "s_m": s, "T_s": T,
            "odom_travel_m": res["odom_travel_m"], "odom_lateral_m": res["odom_lateral_m"],
            "odom_yaw_deg": res["odom_yaw_deg"],
            "tag_ids": dict(zip(("1", "2", "3"), self.tag_ids)),
            "frames_per_stop": self.frames, "init": {"2": self.init_y2, "3": self.init_y3},
            "P0": self.P0, "R": R, "R_source": R_src, "gate": self.gate, "hfov_deg": self.hfov,
            "gains": vars(self.gains),
        }
        write_json(os.path.join(folder, "meta.json"), meta)
        ensure_tape_template(folder)

        r = estimate_trial(folder)
        d = r["distances"]
        for tag in ("2", "3"):
            t = r["tags"][tag]
            self.get_logger().info(f"Tag {tag}: y = {t['y_hat']:+.4f} m, sqrt(P) = "
                                   f"{t['spread_m']*1000:.2f} mm, used {t['used']}, "
                                   f"rejected {t['rejected']}")
        self.get_logger().info(f"d12 = {d['d12']:.4f} ± {d['s12']*1000:.2f} mm | "
                               f"d13 = {d['d13']:.4f} ± {d['s13']*1000:.2f} mm | "
                               f"d23 = {d['d23']:.4f} ± {d['s23']*1000:.2f} mm")
        self.get_logger().info(f"Saved to {folder}. Now tape the travel and the three distances:\n"
                               f"  ros2 run phase5_mapping tape --trial {folder} "
                               f"--travel <m> --d12 <m> --d13 <m> --d23 <m>")


def main(args=None):
    rclpy.init(args=args)
    node = Phase5Mission()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    try:
        node.run()
    except KeyboardInterrupt:
        node.abort = True
        node.get_logger().warn("aborted")
    finally:
        node.stop()
        ex.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
