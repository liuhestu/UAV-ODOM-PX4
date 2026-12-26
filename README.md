# UAV-ODOM-PX4 (ROS 2 Humble)

本仓库是面向 Jetson / Ubuntu 22.04 的 ROS 2 Humble `colcon` 工作区，采用 PX4 EKF2 与 PX4 原生位置/姿态控制器，通过 MAVROS2 接入外部里程计（OpenVINS / NOKOV 动捕）。

已验证的 ROS 1 Noetic 基线归档于 Git Tag `ros1-noetic-verified`。

```text
uav_odom_px4/
├── scripts/build.sh              # ROS 2 Humble colcon 构建脚本（-j2, --parallel-workers 1）
├── uav_system/                   # 自有核心 ROS 2 包（消息、适配、监督、PX4 后端、任务执行、配置、launch、测试与文档）
├── perception/
│   ├── open_vins/                # Git submodule -> https://github.com/liuhestu/openvins_uav
│   └── nokov/                    # 独立 ROS 2 ament_python 包（nokov_odometry）
├── third_party/                  # 第三方 SDK / 固件源码（已通过 .gitignore 全部排除，不上传）
├── build/                        # 本地产物，不上传
├── install/                      # 本地产物，不上传
└── log/                          # 本地产物，不上传
```

## 克隆与构建

```bash
git clone --recurse-submodules https://github.com/liuhestu/UAV-ODOM-PX4.git uav_odom_px4
cd uav_odom_px4
source /opt/ros/humble/setup.bash
./scripts/build.sh
source install/setup.bash
python3 -m pip install -r uav_system/requirements.txt
bash uav_system/scripts/run_checks.sh
```

脚本默认设置 `MAKEFLAGS=-j2` 与 `--parallel-workers 1`，仅扫描 `uav_system` 与 `perception`（`third_party/` 含 `COLCON_IGNORE` 不参与构建）。额外参数透传给 `colcon build`，例如 `./scripts/build.sh --packages-select uav_system`。

## 快速启动

```bash
# 纯软件 mock 链路验证（强制禁用 FCU 输出与自动解锁）
ros2 launch uav_system uav_system.launch.py state_source:=mock start_mission_executor:=true

# 实机基础链（D435i + OpenVINS + MAVROS2，不启动 Mission Executor）
# Jetson JetPack 6 若使用 RSUSB 启用 D435i IMU，先导出对应 LD_LIBRARY_PATH（见 LOCAL_VALIDATION.md）
ros2 launch uav_system uav_system.launch.py state_source:=openvins fcu_url:=/dev/ttyACM0:57600

# 仅在明确授权且卸桨/满足安全门控后单独启动 Mission Executor
ros2 launch uav_system mission_executor.launch.py
```

## 项目文档

- [业务包说明](uav_system/README.md)
- [架构与接口](uav_system/docs/ARCHITECTURE.md)
- [本地环境与验证记录](uav_system/docs/LOCAL_VALIDATION.md)

先完成验证再执行飞行任务。启动 Mission Executor 且全部健康门控就绪后会自动请求 OFFBOARD 与 ARM；硬件测试、PX4 参数写入和固件刷写均需明确授权。
