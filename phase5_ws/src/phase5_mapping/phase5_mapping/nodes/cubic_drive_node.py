"""Standalone test of the half-distance move (no bearings, no filter).

  ros2 run phase5_mapping cubic_drive --ros-args -p distance:=1.2 -p log_csv:=/tmp/drive.csv
"""
import math
import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

from ..core.datalog import DRIVE_COLS, write_csv
from ..core.driver import run_cubic
from ..core.trajectory import TrackingGains, choose_duration


class CubicDrive(Node):
    def __init__(self):
        super().__init__("cubic_drive")
        p = self.declare_parameter
        self.distance = float(p("distance", 1.2).value)
        self.T = float(p("T_s", 0.0).value)
        self.v_max = float(p("v_peak_max", 0.30).value)
        self.a_max = float(p("a_peak_max", 0.30).value)
        self.log_csv = p("log_csv", "").value
        self.gains = TrackingGains(kx=float(p("kx", 1.5).value), ky=float(p("ky", 1.5).value),
                                   kyaw=float(p("kyaw", 2.0).value))
        self.pose = None
        self.lock = threading.Lock()
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 50)

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        with self.lock:
            self.pose = (p.x, p.y, yaw)

    def get_pose(self):
        with self.lock:
            return self.pose

    def send(self, vx, vy, wz):
        m = Twist()
        m.linear.x, m.linear.y, m.angular.z = float(vx), float(vy), float(wz)
        self.pub.publish(m)

    def run(self):
        t0 = time.monotonic()
        while self.get_pose() is None:
            if time.monotonic() - t0 > 10:
                raise RuntimeError("no /odom")
            time.sleep(0.1)
        T = self.T if self.T > 0 else choose_duration(self.distance, self.v_max, self.a_max)
        self.get_logger().info(f"cubic: s = {self.distance:.3f} m, T = {T:.2f} s")
        res = run_cubic(self.get_pose, self.send, self.distance, T, self.gains)
        self.get_logger().info(f"odometry travel {res['odom_travel_m']:.4f} m, lateral "
                               f"{res['odom_lateral_m']*1000:+.1f} mm, yaw {res['odom_yaw_deg']:+.2f} deg")
        if self.log_csv:
            write_csv(self.log_csv, DRIVE_COLS, res["rows"])
            self.get_logger().info(f"log: {self.log_csv}")


def main(args=None):
    rclpy.init(args=args)
    node = CubicDrive()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(3):
            node.send(0, 0, 0)
            time.sleep(0.03)
        ex.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
