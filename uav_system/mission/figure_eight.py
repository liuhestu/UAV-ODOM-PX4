"""One horizontal figure eight in the fixed takeoff frame. All distances in metres."""
import math

from uav_system.mission import PositionMission, positive


class FigureEight(PositionMission):
    RAMP = 3.0
    MAX_SPEED = 0.4

    def __init__(self, config):
        super().__init__(config)
        self.a = positive(config, "width") / 2
        self.b = positive(config, "depth") / 2
        self.duration = positive(config, "duration_seconds")
        self.hold = positive(config, "hold_seconds")
        self.center_tol = positive(config, "center_tolerance")
        self.center_timeout = positive(config, "center_timeout")
        self.max_track = positive(config, "max_tracking_error")

        if self.height_tol > self.max_z or self.center_tol > min(self.max_z, self.max_track):
            raise ValueError("inconsistent center tolerance")
        if self.height <= self.max_z or self.height / self.climb_rate >= self.flight_timeout:
            raise ValueError("height incompatible with height guard or takeoff timeout")
        if self.hold >= self.center_timeout or self.duration <= 2 * self.RAMP:
            raise ValueError("invalid hold or trajectory duration")
        # For u = sin²(angle), radius² = (a² + 4b²)u - 4b²u², 0 <= u <= 1.
        a, b = self.a, self.b
        self.max_radius = a if a >= 2*b else b + a * (a / (4*b))
        if self.max_radius + self.max_track > self.max_xy:
            raise ValueError("trajectory and tracking margin exceed horizontal fence")
        self.peak_speed = math.tau * math.hypot(self.a, 2 * self.b) / (self.duration - self.RAMP)
        if self.peak_speed > self.MAX_SPEED:
            raise ValueError(f"planned speed exceeds {self.MAX_SPEED} m/s; increase duration_seconds")

    def start(self, now, origin):
        self.last = now
        self.center_since = None
        return super().start(now, origin)

    @property
    def requires_airborne(self):
        return self.phase != "TAKEOFF"

    def offset(self, t):
        """Forward/left offsets. Integrate smoothstep velocity at each end."""
        if t <= 0 or t >= self.duration:
            return 0.0, 0.0
        ramp = self.RAMP
        edge = min(t, self.duration - t)
        u = edge / ramp
        travel = ramp * u**3 * (1 - u/2) if edge < ramp else edge - ramp/2
        angle = math.tau * travel / (self.duration - ramp)
        if t > self.duration / 2:
            angle = math.tau - angle
        return self.b * math.sin(2 * angle), self.a * math.sin(angle)

    def step(self, now, local):
        if not 0 <= now - self.last <= 0.5:
            raise ValueError("trajectory clock interrupted")
        self.last = now
        center, radius, reached = self.center_target(now, local)
        x, y, z, yaw = center
        dt = now - self.since
        if self.phase == "TAKEOFF":
            if dt >= self.flight_timeout:
                raise ValueError("takeoff timeout")
            if reached:
                self.phase, self.since = "HOLD_START", now
        elif self.phase == "FIGURE_EIGHT":
            forward, left = self.offset(dt)
            x += math.cos(yaw)*forward - math.sin(yaw)*left
            y += math.sin(yaw)*forward + math.cos(yaw)*left
            if dt >= self.duration:
                self.phase, self.since = "HOLD_END", now
        else:
            if dt >= self.center_timeout:
                raise ValueError("center hold timeout")
            if max(radius, abs(local[2] - z)) > self.center_tol:
                self.center_since = None
            elif self.center_since is None:
                self.center_since = now
            elif now - self.center_since >= self.hold:
                if self.phase == "HOLD_END":
                    return center, self.phase, True
                self.phase, self.since = "FIGURE_EIGHT", now
                self.center_since = None

        error = math.hypot(local[0]-x, local[1]-y)
        if error > self.max_track:
            raise ValueError(f"horizontal tracking error {error:.2f} m")
        return (x, y, z, yaw), self.phase, False


def create_task(config):
    return FigureEight(config)
