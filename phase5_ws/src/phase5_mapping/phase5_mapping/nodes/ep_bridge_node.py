"""EP bridge: connects to the RoboMaster EP (DJI 'robomaster' Python SDK) or
to a built-in simulator, and exposes plain ROS 2 topics.

Publishes
  /phase5/tag_bearings  std_msgs/String   JSON: {"stamp", "seq", "tags": {"1": {"bearing_deg", "u"}, ...}}
  /phase5/range         sensor_msgs/Range ToF distance (m), raw sensor reading
  /odom                 nav_msgs/Odometry x fwd, y left, yaw CCW (ROS REP-103)
Subscribes
  /cmd_vel              geometry_msgs/Twist  body frame, ROS convention

DJI conventions converted here: DJI chassis y is to the RIGHT and yaw is
clockwise-positive; ROS y is LEFT and yaw is counter-clockwise-positive.
"""
import json
import os
import sys
import math
import threading
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Range
from std_msgs.msg import String

from ..core.geometry import bearing_from_image_u
from ..core.sim import SimArena


def yaw_to_quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class EPBridge(Node):
    def __init__(self):
        super().__init__("ep_bridge")
        p = self.declare_parameter
        self.backend = p("backend", "sim").value               # 'sdk' or 'sim'
        self.conn_type = p("conn_type", "ap").value            # 'ap' | 'sta' | 'rndis'
        self.sn = p("robot_sn", "").value
        self.hfov = float(p("hfov_deg", 96.0).value)
        self.tag_ids = [str(x) for x in p("tag_ids", ["1", "2", "3"]).value]
        self.tof_index = int(p("tof_index", 0).value)
        self.rate_hz = float(p("rate_hz", 10.0).value)
        self.odom_hz = int(p("odom_hz", 50).value)
        self.cmd_timeout = float(p("cmd_timeout_s", 0.5).value)
        # tag detection: 'apriltag' (camera video, detected on this PC) or 'dji' (EP vision markers)
        self.detector = p("detector", "apriltag").value
        self.at_family = p("apriltag_family", "tag25h9").value
        self.at_min_margin = float(p("apriltag_min_margin", 30.0).value)
        self.at_decimate = float(p("apriltag_decimate", 1.0).value)
        # sim parameters
        self.sim_D = float(p("sim.D", 2.4).value)
        self.sim_y2 = float(p("sim.y2", 0.60).value)
        self.sim_y3 = float(p("sim.y3", -0.45).value)
        self.sim_sigma = float(p("sim.sigma_bearing_rad", 0.002).value)
        self.sim_drive_scale = float(p("sim.drive_scale", 0.985).value)
        self.sim_seed = int(p("sim.seed", 1).value)

        self.pub_b = self.create_publisher(String, "/phase5/tag_bearings", 10)
        self.pub_r = self.create_publisher(Range, "/phase5/range", 10)
        self.pub_o = self.create_publisher(Odometry, "/odom", 20)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)

        self.lock = threading.Lock()
        self.cmd = (0.0, 0.0, 0.0)
        self.cmd_t = 0.0
        self.seq = 0
        self.markers = []
        self.pose = [0.0, 0.0, 0.0]   # x, y(left), yaw(ccw)

        if self.backend == "sdk":
            self._start_sdk()
        else:
            self.sim = SimArena(D=self.sim_D, y2=self.sim_y2, y3=self.sim_y3,
                                sigma_bearing_rad=self.sim_sigma,
                                drive_scale=self.sim_drive_scale, seed=self.sim_seed,
                                hfov_deg=self.hfov)
            self.create_timer(1.0 / self.odom_hz, self._sim_step)
            self.create_timer(1.0 / self.rate_hz, self._sim_sense)
            self.get_logger().warn("SIM backend — data are synthetic, not for the report")
        self.create_timer(0.05, self._cmd_watchdog)

    # ------------------------------------------------------------------ SDK
    def _start_sdk(self):
        try:
            import libmedia_codec  # noqa: F401  (DJI's compiled decoder, rarely installable)
        except ImportError:        # fall back to our PyAV-based drop-in
            sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "vendor"))
        try:
            from robomaster import robot
        except ImportError as exc:
            raise SystemExit("pip install robomaster  (DJI RoboMaster SDK) — " + str(exc))
        self.robot_mod = robot
        self.ep = robot.Robot()
        kw = {"conn_type": self.conn_type}
        if self.sn:
            kw["sn"] = self.sn
        self.ep.initialize(**kw)
        self.get_logger().info(f"Connected to EP, SN={self.ep.get_sn()}")
        try:   # camera must look along the heading (slide 8)
            self.ep.set_robot_mode(mode=robot.CHASSIS_LEAD)
            if not self.ep.gimbal.recenter().wait_for_completed(timeout=5):
                self.get_logger().warn("gimbal recenter did not confirm within 5 s; continuing")
        except Exception as exc:  # engineering EP has no gimbal
            self.get_logger().info(f"gimbal recenter skipped: {exc}")
        self.ep.chassis.sub_position(cs=1, freq=self.odom_hz, callback=self._sdk_pos)
        self.ep.chassis.sub_attitude(freq=self.odom_hz, callback=self._sdk_att)
        self.ep.sensor.sub_distance(freq=10, callback=self._sdk_tof)
        if self.detector == "apriltag":
            self._start_apriltag()
        else:
            self.ep.vision.sub_detect_info(name="marker", callback=self._sdk_markers)
            self.create_timer(1.0 / self.rate_hz, self._publish_markers)
        self.create_timer(1.0 / self.odom_hz, self._publish_odom)

    def _start_apriltag(self):
        import cv2
        import pupil_apriltags
        from robomaster import camera
        self._cv2 = cv2
        self._at = pupil_apriltags.Detector(families=self.at_family,
                                            quad_decimate=self.at_decimate)
        self._unknown_ids = set()
        self._video_on = True
        self.ep.camera.start_video_stream(display=False, resolution=camera.STREAM_720P)
        threading.Thread(target=self._apriltag_loop, daemon=True).start()
        self.get_logger().info(f"AprilTag detection on PC: family {self.at_family}, "
                               f"IDs {self.tag_ids} -> Tag 1 (centre), Tag 2 (left), Tag 3 (right)")

    def _apriltag_loop(self):
        """One /phase5/tag_bearings message per camera frame."""
        while self._video_on:
            try:
                img = self.ep.camera.read_cv2_image(timeout=2, strategy="newest")
            except Exception:
                continue
            if img is None:
                continue
            h, w = img.shape[:2]
            gray = self._cv2.cvtColor(img, self._cv2.COLOR_BGR2GRAY)
            tags = {}
            for d in self._at.detect(gray):
                if d.hamming != 0 or d.decision_margin < self.at_min_margin:
                    continue
                name = str(d.tag_id)
                if name not in self.tag_ids:
                    if name not in self._unknown_ids:
                        self._unknown_ids.add(name)
                        self.get_logger().warn(f"AprilTag id {name} seen at u={d.center[0] / w:.2f} "
                                               f"but not in tag_ids {self.tag_ids}")
                    continue
                u = float(d.center[0]) / w
                xs, ys = d.corners[:, 0], d.corners[:, 1]
                tag = str(self.tag_ids.index(name) + 1)
                tags[tag] = {"bearing_deg": bearing_from_image_u(u, self.hfov), "u": u,
                             "w": float(xs.max() - xs.min()) / w,
                             "h": float(ys.max() - ys.min()) / h,
                             "id": name, "margin": float(d.decision_margin)}
            with self.lock:
                self._pub_bearings(tags)

    def _sdk_pos(self, info):
        x, y, _z = info
        with self.lock:
            self.pose[0], self.pose[1] = float(x), -float(y)

    def _sdk_att(self, info):
        yaw, _pitch, _roll = info
        with self.lock:
            self.pose[2] = -math.radians(float(yaw))

    def _sdk_tof(self, info):
        mm = info[self.tof_index]
        self._pub_range(float(mm) / 1000.0)

    def _sdk_markers(self, info):
        # info: list of [x, y, w, h, marker_name], x,y normalized image centre
        with self.lock:
            self.markers = list(info)

    def _publish_markers(self):
        with self.lock:
            mk, self.markers = self.markers, []
        tags = {}
        for m in mk:
            x, _y, w, h, name = m
            name = str(name)
            if name in self.tag_ids:
                tag = str(self.tag_ids.index(name) + 1)
                tags[tag] = {"bearing_deg": bearing_from_image_u(float(x), self.hfov),
                             "u": float(x), "w": float(w), "h": float(h), "id": name}
        self._pub_bearings(tags)

    def _publish_odom(self):
        with self.lock:
            x, y, yaw = self.pose
        self._pub_odom(x, y, yaw)

    # ------------------------------------------------------------------ SIM
    def _sim_step(self):
        vx, vy, wz = self._current_cmd()
        self.sim.step(vx, vy, wz, 1.0 / self.odom_hz)
        self._pub_odom(self.sim.ox, self.sim.oy, self.sim.oyaw)

    def _sim_sense(self):
        b = self.sim.bearings()
        self._pub_bearings({t: {"bearing_deg": v[0], "u": v[1], "id": self.tag_ids[int(t) - 1]}
                            for t, v in b.items()})
        self._pub_range(self.sim.tof())

    # ------------------------------------------------------------------ common
    def on_cmd(self, msg):
        with self.lock:
            self.cmd = (msg.linear.x, msg.linear.y, msg.angular.z)
            self.cmd_t = time.monotonic()
        if self.backend == "sdk":
            vx, vy, wz = self.cmd
            self.ep.chassis.drive_speed(x=vx, y=-vy, z=-math.degrees(wz), timeout=self.cmd_timeout)

    def _current_cmd(self):
        with self.lock:
            if time.monotonic() - self.cmd_t > self.cmd_timeout:
                return (0.0, 0.0, 0.0)
            return self.cmd

    def _cmd_watchdog(self):
        if self.backend == "sdk" and self.cmd_t and time.monotonic() - self.cmd_t > self.cmd_timeout:
            self.ep.chassis.drive_speed(x=0, y=0, z=0)
            self.cmd_t = 0.0

    def _pub_bearings(self, tags):
        self.seq += 1
        msg = String()
        msg.data = json.dumps({"stamp": self.get_clock().now().nanoseconds * 1e-9,
                               "seq": self.seq, "tags": tags})
        self.pub_b.publish(msg)

    def _pub_range(self, r):
        msg = Range()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "tof"
        msg.radiation_type = Range.INFRARED
        msg.field_of_view = 0.035
        msg.min_range, msg.max_range = 0.1, 10.0
        msg.range = float(r)
        self.pub_r.publish(msg)

    def _pub_odom(self, x, y, yaw):
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id, msg.child_frame_id = "odom", "base_link"
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(x), float(y)
        q = yaw_to_quat(yaw)
        o = msg.pose.pose.orientation
        o.x, o.y, o.z, o.w = q
        self.pub_o.publish(msg)

    def shutdown(self):
        if self.backend == "sdk":
            try:
                self.ep.chassis.drive_speed(x=0, y=0, z=0)
                if self.detector == "apriltag":
                    self._video_on = False
                    time.sleep(0.3)
                    self.ep.camera.stop_video_stream()
                else:
                    self.ep.vision.unsub_detect_info(name="marker")
                self.ep.chassis.unsub_position()
                self.ep.chassis.unsub_attitude()
                self.ep.sensor.unsub_distance()
                self.ep.close()
            except Exception:
                pass


def main(args=None):
    rclpy.init(args=args)
    node = EPBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
