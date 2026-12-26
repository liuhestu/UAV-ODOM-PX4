"""Propellerless link/motor check: hold initial ground pose for duration_seconds, then land."""


class PropellerlessMotorCheck:
    def __init__(self, config):
        duration = float(config.get("duration_seconds", 10.0))
        if duration <= 0.0:
            raise ValueError("duration_seconds must be positive")
        self.duration = duration
        self.origin = None
        self.since = 0.0

    def start(self, now, origin):
        self.origin = tuple(origin)
        self.since = now
        return self.origin, "LINK_TEST", False

    def step(self, now, local):
        done = (now - self.since) >= self.duration
        return self.origin, "LINK_TEST", done


def create_task(config):
    return PropellerlessMotorCheck(config)
