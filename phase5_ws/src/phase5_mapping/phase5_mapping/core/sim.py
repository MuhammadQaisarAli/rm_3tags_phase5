"""A small simulator of the arena and the EP, used by the 'sim' bridge
backend and by the offline trial generator. No ROS dependency."""
import math
import random
from dataclasses import dataclass, field


@dataclass
class SimArena:
    D: float = 2.4
    y2: float = 0.60
    y3: float = -0.45
    sigma_bearing_rad: float = 0.002
    heading_jitter_rad: float = 0.003     # common to all tags; cancels in z
    outlier_prob: float = 0.01
    tof_sigma_m: float = 0.005
    tof_offset_m: float = 0.0             # true camera - sensor offset
    odom_scale: float = 1.0               # odometry reads this x true travel
    drive_scale: float = 0.985            # robot moves this x commanded
    hfov_deg: float = 96.0
    seed: int = 1
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    ox: float = 0.0
    oy: float = 0.0
    oyaw: float = 0.0
    rng: random.Random = field(default=None, repr=False)

    def __post_init__(self):
        self.rng = random.Random(self.seed)

    def step(self, vx, vy, wz, dt):
        """Integrate a body-frame velocity command."""
        n = lambda: 1 + self.rng.gauss(0, 0.01)  # noqa: E731
        ax, ay = vx * self.drive_scale * n(), vy * self.drive_scale * n()
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.x += (c * ax - s * ay) * dt
        self.y += (s * ax + c * ay) * dt
        self.yaw += wz * dt
        oc, os_ = math.cos(self.oyaw), math.sin(self.oyaw)
        k = self.odom_scale / self.drive_scale
        self.ox += (oc * ax - os_ * ay) * dt * k
        self.oy += (os_ * ax + oc * ay) * dt * k
        self.oyaw += wz * dt

    def tof(self):
        return self.D - self.x - self.tof_offset_m + self.rng.gauss(0, self.tof_sigma_m)

    def bearings(self):
        """Dict tag -> (bearing_deg, u). Each tag has its own noise; a common
        heading jitter is added to all (it cancels in beta_i - beta_1)."""
        jitter = self.rng.gauss(0, self.heading_jitter_rad)
        f = 0.5 / math.tan(math.radians(self.hfov_deg) / 2.0)
        out = {}
        for tag, ty in (("1", 0.0), ("2", self.y2), ("3", self.y3)):
            b = math.atan2(ty - self.y, self.D - self.x) - self.yaw + jitter
            b += self.rng.gauss(0, self.sigma_bearing_rad)
            if self.rng.random() < self.outlier_prob:
                b += self.rng.choice((-1, 1)) * 0.05
            u = 0.5 - f * math.tan(b)
            out[tag] = (math.degrees(b), u)
        return out
