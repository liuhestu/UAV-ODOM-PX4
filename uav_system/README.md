# uav_system (ROS 2 Humble 极简架构)

纯 `ament_python` 包（无自定义 `.msg`），包含 2 个运行时节点与 3 个启动入口：

- **终端 1**：`ros2 launch uav_system uav_system.launch.py state_source:=openvins`
  - 原生拉起定位源（`openvins` / `nokov`）、精简 MAVROS2（内联 8 插件白名单 + 自动探测 USB/TELEM2 串口）和 `odom_bridge`。
  - `odom_bridge` 根据 `config/state_sources/<state_source>.yaml` 先节流再做外参 `T_SB`、世界对齐 `T_AW`、杆臂速度、时间戳单调性与防锁死跳变过滤，输出 `/uav/odom` 与 `/mavros/odometry/out`（未标定或 `simulated` 源不会注入 MAVROS）。
- **终端 2**：`ros2 launch uav_system mission_executor.launch.py mission_source:=takeoff_hover_land`
  - 读取 `config/mission/<mission_source>.yaml`（默认 `auto_arm: false`），直连 MAVROS2 执行 `WAIT_FCU (EKF2 valid) → PRESTREAM → OFFBOARD → ARM → 任务 → AUTO.LAND → DONE`，支持模式切换周期重试、起飞水平电子围栏与人工接管锁存 `ABORTED`。
- **终端 3（录制）**：`ros2 launch uav_system record_flight.launch.py`
  - 默认 `mode:=auto`：未检测到飞行栈时自动进入纯相机 `dataset` 模式（仅启 D435i、输出 `sensors/`）；检测到终端 1 时进入 `flight` 模式（自动复用已有相机或动捕并补齐缺少的一方，同步拆分输出 `sensors/` 与 `state/`）。

操作手册见 [docs/操作手册.md](docs/操作手册.md)，实机验证记录见 [docs/LOCAL_VALIDATION.md](docs/LOCAL_VALIDATION.md)。
