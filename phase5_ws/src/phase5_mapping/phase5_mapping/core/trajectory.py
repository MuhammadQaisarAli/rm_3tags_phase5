"""Rest-to-rest cubic for the half-distance move (Stop 1 -> Stop 2).

x_ref(t) = s (3 tau^2 - 2 tau^3),  v_ref(t) = (6 s / T) tau (1 - tau),
tau = t/T, s = D/2, so v_ref = (3D/T) tau (1 - tau). y_ref = 0, heading 0.
"""
import math
from dataclasses import dataclass


@dataclass
class CubicProfile:
    distance: float   # s (m)
    duration: float   # T (s)

    def tau(self, t):
        return min(max(t / self.duration, 0.0), 1.0)

    def position(self, t):
        u = self.tau(t)
        return self.distance * (3 * u * u - 2 * u ** 3)

    def velocity(self, t):
        if t <= 0 or t >= self.duration:
            return 0.0
        u = self.tau(t)
        return 6.0 * self.distance / self.duration * u * (1 - u)

    def acceleration(self, t):
        if t < 0 or t > self.duration:
            return 0.0
        u = self.tau(t)
        return 6.0 * self.distance / self.duration ** 2 * (1 - 2 * u)

    @property
    def peak_velocity(self):
        return 1.5 * self.distance / self.duration

    @property
    def peak_acceleration(self):
        return 6.0 * self.distance / self.duration ** 2


def choose_duration(distance, v_max, a_max, t_min=1.0):
    """Smallest T meeting both the speed and acceleration limits."""
    t_v = 1.5 * abs(distance) / v_max
    t_a = math.sqrt(6.0 * abs(distance) / a_max)
    return max(t_min, t_v, t_a)


@dataclass
class TrackingGains:
    kx: float = 1.5      # 1/s, along-track position feedback
    ky: float = 1.5      # 1/s, cross-track (holds y_ref = 0)
    kyaw: float = 2.0    # 1/s, heading hold
    v_max: float = 0.5   # m/s, command saturation
    w_max: float = 0.8   # rad/s


def tracking_command(profile, t, x, y, yaw, g):
    """Feed-forward cubic speed plus P feedback, all in the Stop-1 frame.
    Returns (vx, vy, wz) in the robot body frame (ROS convention)."""
    ex = profile.position(t) - x
    vx_w = profile.velocity(t) + g.kx * ex
    vy_w = -g.ky * y
    # rotate world-frame velocity into the body frame
    c, s = math.cos(yaw), math.sin(yaw)
    vx = c * vx_w + s * vy_w
    vy = -s * vx_w + c * vy_w
    wz = -g.kyaw * yaw
    vx = max(-g.v_max, min(g.v_max, vx))
    vy = max(-g.v_max, min(g.v_max, vy))
    wz = max(-g.w_max, min(g.w_max, wz))
    return vx, vy, wz
