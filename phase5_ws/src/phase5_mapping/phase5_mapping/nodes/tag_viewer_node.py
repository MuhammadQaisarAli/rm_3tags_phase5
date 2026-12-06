"""Top-view live viewer: robot pose, camera FOV, and bearing rays to the tags.

  ros2 run phase5_mapping tag_viewer            (bridge must be running)

Tags are drawn where each bearing ray meets the board line x = D, where D is
the robot's starting x plus the ToF range (or the -p D_m value if no ToF).
A tag that has not been seen for `stale_s` seconds turns grey.
"""
import json
import math
import signal
import threading
import time
from collections import deque
from statistics import median

import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Range
from std_msgs.msg import String

import matplotlib
matplotlib.use("TkAgg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.patches import Polygon, Wedge

COLORS = {"1": "tab:green", "2": "tab:blue", "3": "tab:red"}
NAMES = {"1": "Tag 1 (centre)", "2": "Tag 2 (left)", "3": "Tag 3 (right)"}


class TagViewer(Node):
    def __init__(self):
        super().__init__("tag_viewer")
        self.hfov = float(self.declare_parameter("hfov_deg", 96.0).value)
        self.D_param = float(self.declare_parameter("D_m", 2.4).value)
        self.stale_s = float(self.declare_parameter("stale_s", 0.5).value)
        self.lock = threading.Lock()
        self.pose = None            # x, y, yaw relative to origin
        self.origin = None          # raw odom pose taken as (0,0,0); 'r' re-zeros
        self.zero_req = True
        self.range = None
        self.use_tof = bool(self.declare_parameter("board_from_tof", True).value)
        self.board_samples = deque(maxlen=30)   # recent odom_x + ToF, ~3 s
        self.tags = {}              # tag -> (bearing_deg, t_seen)
        self.last_msg_t = 0.0
        self.create_subscription(String, "/phase5/tag_bearings", self.on_tags, 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 20)
        self.create_subscription(Range, "/phase5/range", self.on_range, 10)

    def on_tags(self, msg):
        d = json.loads(msg.data)
        now = time.monotonic()
        with self.lock:
            self.last_msg_t = now
            for t, v in d.get("tags", {}).items():
                self.tags[t] = (float(v["bearing_deg"]), now)

    def on_odom(self, msg):
        p = msg.pose.pose
        q = p.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        x, y = p.position.x, p.position.y
        with self.lock:
            if self.zero_req:
                self.origin, self.zero_req = (x, y, yaw), False
                self.board_samples.clear()
            ox, oy, oyaw = self.origin
            c, s = math.cos(-oyaw), math.sin(-oyaw)
            dx, dy = x - ox, y - oy
            self.pose = (c * dx - s * dy, s * dx + c * dy,
                         math.atan2(math.sin(yaw - oyaw), math.cos(yaw - oyaw)))

    def rezero(self):
        with self.lock:
            self.zero_req = True

    def on_range(self, msg):
        with self.lock:
            if msg.min_range < msg.range < msg.max_range:
                self.range = msg.range
                if self.pose is not None:
                    self.board_samples.append(self.pose[0] + msg.range)

    def snapshot(self):
        with self.lock:
            pose = self.pose or (0.0, 0.0, 0.0)
            board_x = (median(self.board_samples)
                       if self.use_tof and len(self.board_samples) >= 3 else None)
            return pose, self.range, board_x, dict(self.tags), self.last_msg_t


def run_gui(node):
    fig, ax = plt.subplots(figsize=(8, 7))
    fig.canvas.manager.set_window_title("Phase 5 tag viewer (top view)  —  press R to re-zero")
    fig.canvas.mpl_connect("key_press_event",
                           lambda e: node.rezero() if e.key in ("r", "R") else None)

    def draw(_):
        pose, rng, board_x, tags, last_t = node.snapshot()
        now = time.monotonic()
        bx = board_x if board_x is not None else node.D_param
        x, y, yaw = pose
        ax.clear()
        ax.set_aspect("equal")
        ax.grid(True, alpha=0.3)
        # left (+y) on the left of the screen: plot (-y) horizontally, x up
        P = lambda px, py: (-py, px)
        ax.set_xlabel("← left (+y)      y (m)      right (−y) →")
        ax.set_ylabel("x forward (m)")
        reach = bx + 0.6
        ax.set_ylim(-0.5, reach)
        ax.set_xlim(-1.6, 1.6)
        # board line
        ax.plot(*zip(P(bx, 1.5), P(bx, -1.5)), color="k", lw=3, alpha=0.6)
        ax.text(*P(bx + 0.08, 1.45), f"board x = {bx:.2f} m"
                + ("" if board_x is not None else " (param D_m)"), fontsize=9)
        # FOV wedge (matplotlib angle: 0 = +screen-x; heading in screen = 90+yaw deg)
        hd = 90 + math.degrees(yaw)
        ax.add_patch(Wedge(P(x, y), reach, hd - node.hfov / 2, hd + node.hfov / 2,
                           color="gold", alpha=0.15))
        # robot body (0.32 x 0.24 m)
        c, s = math.cos(yaw), math.sin(yaw)
        body = [(0.16, 0.12), (0.16, -0.12), (-0.16, -0.12), (-0.16, 0.12)]
        ax.add_patch(Polygon([P(x + c * a - s * b, y + s * a + c * b) for a, b in body],
                             color="dimgray"))
        ax.annotate("", xy=P(x + 0.3 * c, y + 0.3 * s), xytext=P(x, y),
                    arrowprops=dict(arrowstyle="->", lw=2, color="k"))
        # tags
        lines = []
        for t in ("1", "2", "3"):
            if t not in tags:
                lines.append(f"{NAMES[t]}: never seen")
                continue
            b, ts = tags[t]
            age = now - ts
            live = age < node.stale_s
            col = COLORS[t] if live else "lightgray"
            ang = yaw + math.radians(b)
            dx = bx - x
            if math.cos(ang) > 1e-3 and dx > 0:
                r = dx / math.cos(ang)
                tx, ty = x + r * math.cos(ang), y + r * math.sin(ang)
                ax.plot(*zip(P(x, y), P(tx, ty)), color=col, lw=1.5, ls="-" if live else "--")
                ax.plot(*P(tx, ty), "s", ms=12, color=col, mec="k")
                ax.text(*P(tx + 0.1, ty), t, ha="center", fontsize=11, weight="bold")
                where = f"y≈{ty:+.2f} m"
            else:
                where = ""
            state = "SEEN" if live else f"lost {age:.1f}s ago"
            lines.append(f"{NAMES[t]}: {state}  β={b:+.2f}°  {where}")
        bridge = "bridge OK" if now - last_t < 1.0 else "NO DATA from bridge!"
        rng_s = f"ToF {rng:.3f} m" if rng is not None else "ToF: none"
        ax.set_title(f"{bridge} | {rng_s} | odom x={x:+.3f} y={y:+.3f} yaw={math.degrees(yaw):+.1f}°",
                     fontsize=10, color="k" if now - last_t < 1.0 else "red")
        ax.text(0.01, 0.01, "\n".join(lines), transform=ax.transAxes, fontsize=9,
                family="monospace", va="bottom",
                bbox=dict(facecolor="white", alpha=0.85, edgecolor="gray"))

    anim = FuncAnimation(fig, draw, interval=200, cache_frame_data=False)  # noqa: F841
    plt.show()


def main(args=None):
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, lambda *_: plt.close("all"))   # Ctrl+C closes window
    node = TagViewer()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    stop = threading.Event()

    def spin_loop():
        while not stop.is_set() and rclpy.ok():
            try:
                ex.spin_once(timeout_sec=0.1)
            except Exception:   # context shut down (Ctrl+C) -> just stop
                break

    spin = threading.Thread(target=spin_loop, daemon=True)
    spin.start()
    try:
        run_gui(node)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()                     # stop the spin thread before exit
        spin.join(timeout=2.0)
        ex.shutdown(timeout_sec=1.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
