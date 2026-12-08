"""Relative takeoff to target height, hover, then request AUTO.LAND."""
import math


class TakeoffHoverLand:
    def __init__(self, config):
        for key in ("height", "climb_rate", "height_tolerance", "hover_seconds", "flight_timeout"):
            val = float(config[key])
            if val <= 0.0:
                raise ValueError(f"{key} must be positive")
        self.height = float(config["height"])
        self.climb_rate = float(config["climb_rate"])
        self.height_tol = float(config["height_tolerance"])
        self.hover_seconds = float(config["hover_seconds"])
        self.flight_timeout = float(config["flight_timeout"])
        self.max_xy_deviation = float(config.get("max_xy_deviation", 1.5))
        if self.max_xy_deviation <= 0.0:
            raise ValueError("max_xy_deviation must be positive")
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
        if self.phase == "TAKEOFF":
            target_z = min(target_height, z0 + self.climb_rate * max(0.0, now - self.since))
            if abs(local[2] - target_height) < self.height_tol and target_z >= target_height:
                self.phase = "HOVER"
                self.since = now
            elif (now - self.since) > self.flight_timeout:
                raise ValueError("takeoff timeout")
        else:
            target_z = target_height
        done = self.phase == "HOVER" and (now - self.since) >= self.hover_seconds
        return (x, y, target_z, yaw), self.phase, done


def create_task(config):
    return TakeoffHoverLand(config)
