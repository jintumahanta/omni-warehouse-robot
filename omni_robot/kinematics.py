import math


class OmniKinematics:
    """X-layout omni robot: 4 wheels at 45 degrees.
    Wheel order: [front-left, front-right, rear-left, rear-right]."""

    def __init__(self, wheel_radius=0.05, half_length=0.15, half_width=0.15):
        self.r = wheel_radius
        self.d = math.hypot(half_length, half_width)   # centre-to-wheel distance
        self.s = 1.0 / math.sqrt(2.0)                  # cos 45 degrees

    def inverse(self, vx, vy, w):
        """robot velocity (m/s, m/s, rad/s) -> wheel speeds (rad/s)"""
        r, d, s = self.r, self.d, self.s
        return [
            ((vx - vy) * s - d * w) / r,
            ((vx + vy) * s + d * w) / r,
            ((vx + vy) * s - d * w) / r,
            ((vx - vy) * s + d * w) / r,
        ]

    def forward(self, ws):
        """wheel speeds (rad/s) -> robot velocity (vx, vy, w)"""
        r, d, s = self.r, self.d, self.s
        v1, v2, v3, v4 = [x * r for x in ws]
        vx = (v1 + v2 + v3 + v4) / (4.0 * s)
        vy = (-v1 + v2 + v3 - v4) / (4.0 * s)
        w = (-v1 + v2 - v3 + v4) / (4.0 * d)
        return vx, vy, w

    @staticmethod
    def scale(ws, max_w):
        """shrink all wheels by the same factor if any exceeds max_w"""
        m = max(abs(x) for x in ws)
        if m > max_w:
            f = max_w / m
            return [x * f for x in ws]
        return list(ws)