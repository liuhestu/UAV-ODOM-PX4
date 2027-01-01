"""Relative takeoff to target height, hover, then request AUTO.LAND."""
import math


class TakeoffHoverLand:
    def __init__(self, config):
        def positive(key, default=None):
            value = float(config[key] if default is None else config.get(key, default))
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{key} must be finite and positive")
            return value

        self.height = positive("height")
        self.climb_rate = positive("climb_rate")
        self.height_tol = positive("height_tolerance")
        self.hover_seconds = positive("hover_seconds")
        self.flight_timeout = positive("flight_timeout")
        self.max_xy_deviation = positive("max_xy_deviation", 1.5)
        self.max_z_deviation = positive("max_z_deviation", 0.3)
        self.origin = None
        self.since = 0.0
        self.phase = "TAKEOFF"

    def start(self, now, origin):
        self.origin = tuple(origin)
        self.since = now
        self.phase = "TAKEOFF"
        return self.origin, self.phase, False

    def step(self, now, local):
        x, y, z0, yaw = self.origin
        xy_err = math.hypot(local[0] - x, local[1] - y)
        if xy_err > self.max_xy_deviation:
            raise ValueError(f"horizontal deviation {xy_err:.2f}m exceeded {self.max_xy_deviation:.2f}m")

        target_height = z0 + self.height
        climbing = self.phase == "TAKEOFF"
        target_z = target_height
        if climbing:
            target_z = min(target_height, z0 + self.climb_rate * max(0.0, now - self.since))

        # Allow takeoff lag while the motors spool up. In hover, guard both sides of the target.
        lower = (z0 if climbing else target_height) - self.max_z_deviation
        upper = target_z + self.max_z_deviation
        if not lower <= local[2] <= upper:
            raise ValueError(f"height {local[2]-z0:.2f}m outside [{lower-z0:.2f}, {upper-z0:.2f}]m")

        if climbing:
            if abs(local[2] - target_height) < self.height_tol and target_z >= target_height:
                self.phase = "HOVER"
                self.since = now
            elif (now - self.since) > self.flight_timeout:
                raise ValueError("takeoff timeout")
        done = self.phase == "HOVER" and (now - self.since) >= self.hover_seconds
        return (x, y, target_z, yaw), self.phase, done


def create_task(config):
    return TakeoffHoverLand(config)
