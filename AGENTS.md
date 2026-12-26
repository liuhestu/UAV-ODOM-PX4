# Repository Guidelines

## Project Structure & Module Organization

This repository is a ROS 2 Humble `colcon` workspace with flattened top-level directories (no outer `src/` folder):

- `uav_system/`: core ROS 2 `ament_cmake` + `ament_cmake_python` package containing custom messages (`msg/`), state source management, state adaptation, supervision, MAVROS2 PX4 backend, mission executor, shared `uav_core`, configs (`config/{state_sources,system,mission}`), Python launches (`launch/`), tests (`test/`), scripts (`scripts/`), and docs (`docs/`).
- `perception/open_vins/`: Git submodule pointing to `https://github.com/liuhestu/openvins_uav` (includes verified UAV patches and RealSense D435i configs).
- `perception/nokov/`: independent ROS 2 `ament_python` package (`nokov_odometry`, avoiding collision with vendor Python package `nokov`).
- `third_party/`: machine-local third-party sources and vendor SDKs (`px4_autopilot/`, `XING_Python_SDK/`, etc.), excluded from Git via `.gitignore` and skipped by colcon via `COLCON_IGNORE`.

Keep generated `build/`, `install/`, `log/`, and `flight_logs/` out of commits. The verified ROS 1 Noetic baseline is archived at tag `ros1-noetic-verified`.

## Build, Test, and Development Commands

Run from `/home/jetson/uav_odom_px4` in a clean ROS 2 Humble environment (never mix ROS 1 Noetic into this workspace):

```bash
./scripts/build.sh                                    # colcon build --base-paths uav_system perception
source /opt/ros/humble/setup.bash
source install/setup.bash
export LD_LIBRARY_PATH="/home/jetson/px4_openvins_exp/rsusb_install/lib:${LD_LIBRARY_PATH:-}"
bash uav_system/scripts/run_checks.sh                 # Unit + structure + whitespace checks
ros2 launch uav_system uav_system.launch.py state_source:=mock
```

## Coding Style & Naming Conventions

Use four-space indentation for new Python code, `snake_case` functions/files, and `PascalCase` classes/message types. Follow surrounding style and keep changes focused. Bash scripts should quote paths and use `set -euo pipefail`.

## Testing Guidelines

Tests use Python `unittest`: name files `test_*.py` and methods `test_*`. Preserve mathematical, readiness, watchdog, mission, protocol, Nokov transform, and layout coverage; add relevant regression cases. Software checks do not establish ROS integration or hardware flight success; record hardware validations in `uav_system/docs/LOCAL_VALIDATION.md`.

## Hardware & Configuration Boundaries

Read `uav_system/docs/LOCAL_VALIDATION.md` before hardware work. Prevent duplicate camera/MAVROS2 processes. Keep `calibrated`/`verified` flags `false` until physically verified (including `nokov.yaml`). Starting Mission Executor can automatically request `OFFBOARD` and `ARM`: require explicit task authorization for flight actions, parameter writes, or firmware flashing.
