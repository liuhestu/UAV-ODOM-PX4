# Repository Guidelines

## Project Structure & Module Organization

This repository is a ROS 2 Humble `colcon` workspace:
- `uav_system/`: pure-Python (`ament_python`) package with zero custom messages, containing `odom_bridge` (extrinsic/coordinate bridge to `/mavros/odometry/out`), `mission_executor` (lightweight PX4 Offboard position-loop runner directly using MAVROS2), `config/state_sources/`, `config/mission/`, `launch/`, `test/`, and `docs/`.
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
PYTHONPATH=.:perception/nokov python3 -m unittest discover -s uav_system/test -p 'test_*.py' -v

# Terminal 1: base data chain
ros2 launch uav_system uav_system.launch.py state_source:=openvins

# Terminal 2: mission
ros2 launch uav_system mission_executor.launch.py mission_source:=propellerless_motor_check
```

## Coding Style & Hardware Boundaries

Use 4-space indentation for Python, `snake_case` functions/files, and `PascalCase` classes. Keep `nokov.yaml` `extrinsic.calibrated` and `world_alignment.verified` false until physically verified. Starting `mission_executor` automatically requests `OFFBOARD` and `ARM` once PX4 EKF2 local position is valid: require explicit task authorization for flight actions, parameter writes, or firmware flashing.
