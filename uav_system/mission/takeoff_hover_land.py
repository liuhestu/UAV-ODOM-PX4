"""Relative takeoff to target height, hover, then request AUTO.LAND."""
from uav_system.mission import PositionMission, positive


class TakeoffHoverLand(PositionMission):
    def __init__(self, config):
        super().__init__(config)
        self.hover_seconds = positive(config, "hover_seconds")

    def step(self, now, local):
        target, _, reached = self.center_target(now, local)
        if self.phase == "TAKEOFF":
            if reached:
                self.phase, self.since = "HOVER", now
            elif now - self.since > self.flight_timeout:
                raise ValueError("takeoff timeout")
        done = self.phase == "HOVER" and now - self.since >= self.hover_seconds
        return target, self.phase, done


def create_task(config):
    return TakeoffHoverLand(config)
