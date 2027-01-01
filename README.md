# UAV-ODOM-PX4 (ROS 2 Humble)

面向 Jetson / Ubuntu 22.04 的极简 ROS 2 Humble 工作区：底层飞控、健康检查、融合门控与失控保护全部交由 **PX4 原生**负责；机载端只做三件事：
1. **`perception/` + `odom_bridge`**：接入 VIO（OpenVINS）或动捕（NOKOV），做外参/坐标系转换、节流与防锁死跳变过滤后发布 `/mavros/odometry/out`；
2. **`mission_executor`**：直连精简 MAVROS2（8 个核心插件）位置环执行 Offboard 任务，手动解锁后单次请求 OFFBOARD，人工接管锁存 `ABORTED`；
3. **`record_flight.launch.py`**：按当前运行栈自动区分纯相机数据集模式（`dataset`）与飞行双包模式（`flight`），拆分为 `sensors/`（大图像 + IMU）与 `state/`（轻量动捕/VIO/PX4 状态）两份同步 bag。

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
│   │   ├── uav_system.launch.py        # 终端 1：感知源 + 精简 MAVROS2 + odom_bridge
│   │   ├── mission_executor.launch.py  # 终端 2：Offboard 位置环任务
│   │   └── record_flight.launch.py     # 终端 3：独立录包（自动识别 dataset / flight 模式）
│   ├── config/
│   │   ├── state_sources/              # openvins.yaml / nokov.yaml
│   │   └── mission/                    # propellerless_motor_check.yaml / takeoff_hover_land.yaml
│   ├── mission/                        # propellerless_motor_check.py / takeoff_hover_land.py
│   ├── docs/                           # 操作手册.md / LOCAL_VALIDATION.md
│   ├── odom_bridge.py / mission_executor.py / geometry.py
│   └── script/                         # 单元测试、链路自检与飞控重启工具
└── third_party/                        # 第三方 SDK / 固件（.gitignore 全部排除）
```

## 构建与检查

```bash
git clone --recurse-submodules https://github.com/liuhestu/UAV-ODOM-PX4.git uav_odom_px4
cd uav_odom_px4
source /opt/ros/humble/setup.bash
./build.sh
source install/setup.bash
PYTHONPATH=.:perception/nokov python3 -m unittest -v uav_system/script/check_system_logic.py uav_system/script/test_nokov_odometry.py
```

## 运行方式

```bash
# 终端 1：基础数据链（state_source:=openvins | nokov；自动识别 USB/TELEM2 与 RSUSB 库）
ros2 launch uav_system uav_system.launch.py state_source:=openvins

# 终端 2：具体任务（mission_source:=propellerless_motor_check | takeoff_hover_land，默认 auto_arm: false）
ros2 launch uav_system mission_executor.launch.py mission_source:=takeoff_hover_land

# 终端 3（可选）：数据录制（不开终端 1 自动纯相机 dataset 模式；开着终端 1 自动 flight 双包模式）
ros2 launch uav_system record_flight.launch.py tag:=indoor_hover
```

完整飞行操作流程、遥控器拨杆分工、PX4 参数与录制说明见 [uav_system/docs/操作手册.md](uav_system/docs/操作手册.md)，实机验证与排障记录见 [uav_system/docs/LOCAL_VALIDATION.md](uav_system/docs/LOCAL_VALIDATION.md)。
