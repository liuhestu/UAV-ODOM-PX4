# Repository Guidelines

## Jetson and PX4 Connections

The development PC connects to Jetson over SSH. Jetson connects through a USB-TTL adapter to the PX4 TELEM2 port.

Active development happens directly on Jetson (`/home/jetson/uav_odom_px4`):
- **Preferred (WiFi)**: `ssh uav-jetson-wifi` (`10.1.1.51/24` static, `ZTE-AzDY7x-5G`, WiFi power save disabled).
- **Fallback (wired Ethernet)**: `ssh uav-jetson-wired` (`10.10.50.51/24` ↔ local PC `10.10.50.50/24`).
- NOKOV motion-capture server: `10.1.1.198` (via Jetson WiFi `wlP1p1s0`), rigid body name `uav_jetson`.

## Project Structure & Module Organization

This repository is a ROS 2 Humble `colcon` workspace:
- `uav_system/`: pure-Python (`ament_python`) package with zero custom messages, containing core nodes `odom_bridge.py` (extrinsic/coordinate bridge to `/mavros/odometry/out`) and `mission_executor.py` (lightweight PX4 Offboard position-loop runner via MAVROS2), shared modules `geometry.py` and `common.py`, and subdirectories `config/{state_sources,mission}/`, `launch/`, `mission/` (shared `PositionMission` base + tasks), `recorder/` (`flight_recorder.py`, `dataset_recorder.py`), `eval/` (hover & figure-eight offline reports), `script/`, and `docs/`.
- `perception/open_vins/`: Git submodule (`https://github.com/liuhestu/openvins_uav`).
- `perception/nokov/`: standalone ROS 2 `ament_python` package (`nokov_odometry`).
- `third_party/`: local vendor SDKs/firmware excluded from Git via `.gitignore` and from `colcon` via `COLCON_IGNORE`.

Archived baselines:
- `ros1-noetic-verified` (ROS 1 Noetic)
- `ros2-humble-full-verified` (pre-simplification ROS 2 full supervisor/backend stack)

## Build, Test, and Development Commands

```bash
./build.sh
source install/setup.bash
PYTHONPATH=.:perception/nokov python3 -B -m unittest -v uav_system/script/check_system_logic.py

# Terminal 1: base data chain
ros2 launch uav_system uav_system.launch.py state_source:=openvins

# Terminal 2: mission (default auto_arm: false)
ros2 launch uav_system mission_executor.launch.py mission_source:=propellerless_motor_check

# Terminal 3: standalone recording (auto-detects dataset vs flight mode)
ros2 launch uav_system record_flight.launch.py tag:=indoor_hover
```

## Coding Style & Hardware Boundaries

Use 4-space indentation for Python, `snake_case` functions/files, and `PascalCase` classes. Keep `nokov.yaml` `extrinsic.calibrated` and `world_alignment.verified` false until physically verified. Mission configs default to `auto_arm: false`; require explicit task authorization for arming, flight actions, parameter writes, or firmware flashing.
