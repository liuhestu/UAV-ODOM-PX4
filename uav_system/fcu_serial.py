"""Shared, read-only FCU device discovery for launch and the reboot CLI."""
from pathlib import Path


def detect_serial(dev=Path("/dev")):
    """Return (device, baud), preferring stable aliases for the selected port."""
    aliases = {}
    px4 = {}
    for alias in sorted((dev / "serial/by-id").glob("*")):
        if not alias.exists():
            continue
        port = alias.resolve()
        aliases.setdefault(port, alias)
        if any(name in alias.name.lower() for name in ("px4", "3d_robotics", "pixhawk")):
            px4[port] = alias

    if px4:
        ports = list(px4.values())
        baud = 57600
    else:
        devices = sorted(dev.glob("ttyACM*")) + sorted(dev.glob("ttyUSB*"))
        if not devices:
            raise RuntimeError("No FCU serial device found. Check USB/TELEM2 or specify fcu_url / --device.")
        ports = [aliases.get(port, port) for port in devices]
        baud = 57600 if devices[0].name.startswith("ttyACM") else 921600

    if len(ports) > 1:
        candidates = ", ".join(map(str, ports))
        raise RuntimeError(f"Multiple serial devices ({candidates}). Specify fcu_url or --device.")
    return str(ports[0]), baud


def resolve_fcu_url(requested):
    url = requested.strip()
    if url and url.lower() != "auto":
        return url
    device, baud = detect_serial()
    return f"{device}:{baud}"
