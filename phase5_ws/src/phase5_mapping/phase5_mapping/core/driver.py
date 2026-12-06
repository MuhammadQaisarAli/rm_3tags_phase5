"""Closed-loop execution of the cubic half-distance move (ROS-agnostic).

get_pose() -> (x, y, yaw) in the odometry frame; send(vx, vy, wz) commands
the body velocity. The move is expressed in the frame of the start pose
(Stop 1), so x is the distance driven toward Tag 1.
"""
import math
import time

from .trajectory import CubicProfile, TrackingGains, tracking_command


def to_start_frame(pose, start):
    dx, dy = pose[0] - start[0], pose[1] - start[1]
    c, s = math.cos(start[2]), math.sin(start[2])
    yaw = math.atan2(math.sin(pose[2] - start[2]), math.cos(pose[2] - start[2]))
    return c * dx + s * dy, -s * dx + c * dy, yaw


def run_cubic(get_pose, send, distance, duration, gains=None, rate_hz=50.0,
              settle_tol=0.003, settle_timeout=2.0, stop_flag=lambda: False):
    g = gains or TrackingGains()
    prof = CubicProfile(distance, duration)
    start = get_pose()
    rows, dt = [], 1.0 / rate_hz
    t0 = time.monotonic()
    nxt = t0
    while True:
        t = time.monotonic() - t0
        x, y, yaw = to_start_frame(get_pose(), start)
        vx, vy, wz = tracking_command(prof, t, x, y, yaw, g)
        done = False
        if t >= duration:
            settled = abs(prof.position(duration) - x) < settle_tol
            if settled or t >= duration + settle_timeout:
                vx = vy = wz = 0.0
                done = True
        if stop_flag():
            vx = vy = wz = 0.0
            done = True
        send(vx, vy, wz)
        rows.append([t, prof.position(t), prof.velocity(t), x, y, yaw, vx, vy, wz])
        if done:
            break
        nxt += dt
        time.sleep(max(0.0, nxt - time.monotonic()))
    for _ in range(5):          # make sure the robot is stopped
        send(0.0, 0.0, 0.0)
        time.sleep(0.05)
    time.sleep(0.5)             # let odometry settle before reading travel
    x, y, yaw = to_start_frame(get_pose(), start)
    return {"rows": rows, "odom_travel_m": x, "odom_lateral_m": y,
            "odom_yaw_deg": math.degrees(yaw), "profile": prof}
