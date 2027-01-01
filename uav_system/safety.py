"""Shared input timing and local ownership guards for the flight stack."""
import os
from pathlib import Path
import socket
import subprocess
import time

FCU_TIMEOUT = 4.0
GROUND_TIMEOUT = 1.0
POSE_TIMEOUT = 0.5
EKF_TIMEOUT = 2.0
RC_TIMEOUT = 0.5


def claim(role, device=None):
    """Hold the returned socket for the lifetime of the owner."""
    domain = int(os.environ.get("ROS_DOMAIN_ID", "0"))
    key = f"{domain}:{role}" if device is None else f"serial:{Path(device).resolve()}"
    lock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    try:
        lock.bind(f"\0uav-system:{key}")
    except OSError as exc:
        lock.close()
        raise RuntimeError(f"UAV resource unavailable: {key} ({exc})") from exc
    return lock


def claim_serial(url):
    path = url.removeprefix("serial://").removeprefix("serial-hwfc://").split(":", 1)[0]
    if not path.startswith("/dev/"):
        return None
    lock = claim("serial", path)
    if subprocess.run(["fuser", path], capture_output=True).returncode != 1:
        lock.close()
        raise RuntimeError(f"FCU serial port busy or unavailable: {path}")
    return lock


class InputClock:
    """Translate valid ROS sample times into monotonic time for timeout checks."""

    def __init__(self, clock):
        self.clock = clock
        self.last = {}

    def sample(self, key, msg, timeout, after_ns=0):
        stamp = msg.header.stamp
        ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        age = (self.clock.now().nanoseconds - ns) * 1e-9
        if ns <= max(after_ns, self.last.get(key, 0)) or not 0 <= age <= timeout:
            return None
        self.last[key] = ns
        return time.monotonic() - age
