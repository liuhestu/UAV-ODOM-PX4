#!/usr/bin/env python3
"""Safely soft-reboot Pixhawk/PX4 (disarmed only) via MAVROS2 or direct serial MAVLink.

Usage:
    python3 uav_system/script/reboot_px4.py
    python3 uav_system/script/reboot_px4.py --wait
    python3 uav_system/script/reboot_px4.py --device /dev/ttyUSB0 --baud 921600
"""

import argparse
import os
from pathlib import Path
import subprocess
import sys
import time

# This script can also be run directly before sourcing the ROS workspace.
if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from uav_system.fcu_serial import detect_serial


def _mavros_running():
    for entry in os.listdir("/proc"):
        if not entry.isdigit():
            continue
        try:
            with open(f"/proc/{entry}/cmdline", "rb") as f:
                args = [a.decode("utf-8", errors="ignore") for a in f.read().split(b"\x00") if a]
        except OSError:
            continue
        if any(os.path.basename(arg) == "mavros_node" for arg in args):
            return True
    return False


def _accepted(response):
    return response is not None and response.success and response.result == 0


def _reboot_via_mavros(wait_reconnect):
    import rclpy
    from mavros_msgs.msg import State
    from mavros_msgs.srv import CommandLong
    from rclpy.qos import qos_profile_sensor_data

    rclpy.init()
    node = rclpy.create_node("reboot_px4")
    latest = None
    disconnected = False

    def update(msg):
        nonlocal latest, disconnected
        latest = msg
        if not msg.connected:
            disconnected = True

    try:
        node.create_subscription(State, "/mavros/state", update, qos_profile_sensor_data)
        client = node.create_client(CommandLong, "/mavros/cmd/command")
        if not client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError("MAVROS command service unavailable")
        # Require a new state after service discovery. Reject stale or disconnected data.
        latest = None
        deadline = time.monotonic() + 5.0
        while latest is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if latest is None or not latest.connected or latest.armed:
            raise RuntimeError("No connected, disarmed FCU state")
        age = node.get_clock().now().nanoseconds - rclpy.time.Time.from_msg(latest.header.stamp).nanoseconds
        if not 0 <= age <= 2_000_000_000:
            raise RuntimeError("Stale FCU state")
        disconnected = False
        request = CommandLong.Request(command=246, param1=1.0, broadcast=False)
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
        if not future.done() or not _accepted(future.result()):
            raise RuntimeError("PX4 reboot rejected or unconfirmed")
        print("PX4 accepted reboot")
        if wait_reconnect:
            deadline = time.monotonic() + 20.0
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.2)
                if disconnected and latest.connected and not latest.armed:
                    print("PX4 reconnected and disarmed")
                    return 0
            raise RuntimeError("MAVROS disconnect/reconnect not confirmed")
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def _px4_heartbeat(link, timeout, system=None):
    from pymavlink import mavutil

    deadline = time.monotonic() + timeout
    while (remaining := deadline - time.monotonic()) > 0:
        hb = link.recv_match(type="HEARTBEAT", blocking=True, timeout=remaining)
        if hb is None or hb.autopilot != mavutil.mavlink.MAV_AUTOPILOT_PX4 or hb.get_srcComponent() != 1:
            continue
        if system is not None and hb.get_srcSystem() != system:
            continue
        if hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
            raise RuntimeError("PX4 is armed")
        return hb.get_srcSystem()
    raise RuntimeError("No fresh PX4 heartbeat")


def _reboot_via_serial(device, baud, wait_reconnect):
    from pymavlink import mavutil

    if subprocess.run(["fuser", device], capture_output=True).returncode != 1:
        raise RuntimeError("Serial port busy or unavailable")
    link = mavutil.mavlink_connection(device, baud=baud)
    try:
        system = _px4_heartbeat(link, 5.0)
        command = mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN
        link.mav.command_long_send(system, 1, command, 0, 1.0, 0, 0, 0, 0, 0, 0)
        deadline = time.monotonic() + 3.0
        while (remaining := deadline - time.monotonic()) > 0:
            ack = link.recv_match(type="COMMAND_ACK", blocking=True, timeout=remaining)
            if (ack is None or ack.command != command or ack.get_srcSystem() != system
                    or ack.get_srcComponent() != 1):
                continue
            if ack.result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
                raise RuntimeError(f"PX4 reboot rejected: result={ack.result}")
            break
        else:
            raise RuntimeError("Reboot sent, no matching PX4 ACK. Reboot unconfirmed.")
    finally:
        link.close()
    print("PX4 accepted reboot")
    if wait_reconnect:
        time.sleep(3.0)
        deadline = time.monotonic() + 15.0
        while time.monotonic() < deadline:
            try:
                link = mavutil.mavlink_connection(device, baud=baud)
            except OSError:
                time.sleep(0.5)
                continue
            try:
                _px4_heartbeat(link, max(0, deadline - time.monotonic()), system)
                print("PX4 heartbeat recovered, disarmed")
                return 0
            finally:
                link.close()
        raise RuntimeError("PX4 serial reconnect timed out")
    return 0


def main():
    parser = argparse.ArgumentParser(description="Safe software reboot for disarmed Pixhawk/PX4.")
    parser.add_argument("--device", default="", help="Optional serial device (auto-detects ttyACM*/ttyUSB* if empty).")
    parser.add_argument("--baud", type=int, default=0, help="Optional baud rate (57600 for ACM, 921600 for USB-TTL).")
    parser.add_argument("--wait", action="store_true", help="Wait for PX4 heartbeat to return after reboot.")
    args = parser.parse_args()

    if not args.device and _mavros_running():
        raise SystemExit(_reboot_via_mavros(args.wait))

    device, default_baud = (args.device, args.baud or 921600) if args.device else detect_serial()
    baud = args.baud or default_baud
    raise SystemExit(_reboot_via_serial(device, baud, args.wait))


if __name__ == "__main__":
    try:
        main()
    except (RuntimeError, OSError) as exc:
        sys.exit(str(exc))
