# UAV-ODOM-PX4 (ROS 2 Humble)

面向 Jetson / Ubuntu 22.04 的极简 ROS 2 Humble 工作区：底层飞控、健康检查、融合门控与失控保护全部交由 **PX4 原生**负责；机载端只做两件事：
1. **`perception/` + `odom_bridge`**：接入 VIO（OpenVINS）或动捕（NOKOV），做外参/坐标系转换后直接发布 `/mavros/odometry/out`；
2. **`mission_executor`**：直连 MAVROS2 位置环（`/mavros/setpoint_position/local`、`set_mode`、`arming`）执行具体飞行任务。

历史基线留档：
- `ros1-noetic-verified`：已验证的 ROS 1 Noetic 基线
- `ros2-humble-full-verified`：精简前的 ROS 2 完整监督/代理版基线

```text
uav_odom_px4/
├── build.sh                    # colcon 构建脚本（-j2, --parallel-workers 1）
├── perception/
│   ├── open_vins/                      # Git submodule -> https://github.com/liuhestu/openvins_uav
│   └── nokov/                          # 独立 ROS 2 ament_python 包（nokov_odometry）
├── uav_system/                         # 纯 Python (ament_python) 包，0 自定义 .msg，2 个核心节点
│   ├── launch/
│   │   ├── uav_system.launch.py        # 终端 1：传感器 + MAVROS2 + odom_bridge
│   │   └── mission_executor.launch.py  # 终端 2：Offboard 位置环任务
│   ├── config/
│   │   ├── state_sources/              # openvins.yaml / nokov.yaml
│   │   └── mission/                    # propellerless_motor_check.yaml / takeoff_hover_land.yaml
│   ├── mission/                        # propellerless_motor_check.py / takeoff_hover_land.py（由 config/mission/*.yaml 链接）
│   ├── odom_bridge.py / mission_executor.py / geometry.py
│   └── test/                           # 核心单测
└── third_party/                        # 第三方 SDK / 固件（.gitignore 全部排除）
```

## 构建与检查

```bash
git clone --recurse-submodules https://github.com/liuhestu/UAV-ODOM-PX4.git uav_odom_px4
cd uav_odom_px4
source /opt/ros/humble/setup.bash
./build.sh
source install/setup.bash
PYTHONPATH=.:perception/nokov python3 -m unittest discover -s uav_system/test -p 'test_*.py' -v
```

## 双终端启动

```bash
# 终端 1：基础数据链（可选 state_source:=openvins | nokov）
# Jetson JetPack 6 使用 D435i IMU 时需导出 RSUSB LD_LIBRARY_PATH（见 uav_system/docs/LOCAL_VALIDATION.md）
ros2 launch uav_system uav_system.launch.py state_source:=openvins

# 终端 2：具体任务（可选 mission_source:=propellerless_motor_check | takeoff_hover_land）
ros2 launch uav_system mission_executor.launch.py mission_source:=takeoff_hover_land
```

- 默认任务为 `propellerless_motor_check`（仅限卸桨测试）；起飞任务需显式指定 `mission_source:=takeoff_hover_land`。
- 两个终端可同时启动，`mission_executor` 会自动等待 PX4 连接与 EKF2 本地位置有效后再预发目标、切 `OFFBOARD` 与解锁。
