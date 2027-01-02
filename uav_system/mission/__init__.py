"""Relative takeoff and position guards shared by airborne position missions."""
import math


def positive(config, key, default=None):
    value = config.get(key, default)
    if type(value) not in (float, int) or not math.isfinite(value) or value <= 0:
        raise ValueError(f"{key} must be finite and positive")
    return float(value)


class PositionMission:
    def __init__(self, config):
        self.height = positive(config, "height")
        self.climb_rate = positive(config, "climb_rate")
        self.height_tol = positive(config, "height_tolerance")
        self.flight_timeout = positive(config, "flight_timeout")
        self.max_xy = positive(config, "max_xy_deviation", 1.5)
        self.max_z = positive(config, "max_z_deviation", 0.3)

    def start(self, now, origin):
        self.origin = tuple(origin)
        self.since = now
        self.phase = "TAKEOFF"
        return self.origin, self.phase, False

    def center_target(self, now, local):
        """Target over the takeoff point, distance to center and climb completion."""
        x, y, z0, yaw = self.origin
        radius = math.hypot(local[0] - x, local[1] - y)
        if radius > self.max_xy:
            raise ValueError(f"horizontal deviation {radius:.2f}m exceeded {self.max_xy:.2f}m")

        climbing = self.phase == "TAKEOFF"
        height = z0 + self.height
        z = min(height, z0 + self.climb_rate * max(0.0, now - self.since)) if climbing else height
        # Allow takeoff lag while the motors spool up. Guard both sides once airborne.
        lower = (z0 if climbing else height) - self.max_z
        upper = z + self.max_z
        if not lower <= local[2] <= upper:
            raise ValueError(f"height {local[2]-z0:.2f}m outside [{lower-z0:.2f}, {upper-z0:.2f}]m")
        reached = z >= height and abs(local[2] - height) < self.height_tol
        return (x, y, z, yaw), radius, reached
