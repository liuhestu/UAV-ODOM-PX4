# uav_system (ROS 2 Humble 极简架构)

纯 `ament_python` 包（无自定义 `.msg`），包含 2 个运行时节点与 2 个启动入口：

- **终端 1**：`ros2 launch uav_system uav_system.launch.py state_source:=openvins`
  - 原生拉起定位源（`openvins` / `nokov`）、MAVROS2（`px4.launch`）和 `odom_bridge`。
  - `odom_bridge` 根据 `config/state_sources/<state_source>.yaml` 做外参 `T_SB`、世界对齐 `T_AW`、杆臂速度和 NaN/跳变检查，输出 `/uav/odom` 并以设定频率直发 `/mavros/odometry/out`（未标定或 `mock` 源不会注入 MAVROS）。
- **终端 2**：`ros2 launch uav_system mission_executor.launch.py mission_source:=takeoff_hover_land`
  - 读取 `config/mission/<mission_source>.yaml`，直连 MAVROS2 执行 `WAIT_FCU (EKF2 valid) → PRESTREAM → OFFBOARD → ARM → 任务 → AUTO.LAND → DONE`。
  - 人工接管、断连或空中意外上锁立即锁存 `ABORTED`，绝不自动重解锁。

详细实机验证记录见 [docs/LOCAL_VALIDATION.md](docs/LOCAL_VALIDATION.md)。
