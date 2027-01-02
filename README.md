# UAV-ODOM-PX4 室内实机飞行操作手册  <!-- omit in toc -->

面向 **Jetson（ROS 2 Humble）+ MAVROS2 + Pixhawk 4（PX4 1.17）** 双节点架构（`odom_bridge` + `mission_executor`）。  
**核心操纵逻辑**：完全不手飞，只做板载自主任务，遥控器只承担任务授权与应急兜底功能，摇杆无效。

---


# 1. 系统数据链路

机载端只保留“感知桥接（终端 1）+ 任务调度（终端 2）”两层，通过 MAVROS2 对接 PX4，20 Hz发期望位置与航向$(\mathbf{p}_{\mathrm{des}}, \psi_{\mathrm{des}})$，底层估计融合、控制律与安全保护统一由 PX4 负责。

<p align="left"><img src="uav_system/docs/uav_data_flow.png" alt="系统数据链路" width="75%" /></p>

<details open>
<summary>文本版数据链路</summary>

```text
[终端 1：感知链路]
OpenVINS / NOKOV ──(ROS 2)──▶ odom_bridge (30 Hz EV) ──▶ MAVROS2 ──▶ PX4 EKF2 ◀── 板载 IMU
                                                                        │
                                                                        │ 实时位姿 p_now, ψ_now
[终端 2：任务链路]                                                       ▼
mission_executor ◀──(/mavros/state, estimator_status, local_position/odom)── MAVROS2
       │
       ├──(/mavros/setpoint_position/local, 20 Hz p_des(t) + yaw)──▶ MAVROS2 ──▶ PX4 位置环 ──▶ 电机
       │
       └──(/mavros/set_mode, /mavros/cmd/arming)──────────────────▶ MAVROS2 ──▶ OFFBOARD / ARM / LAND
```

</details>

---

# 2. 飞行验证清单

对于新组装的飞机，建议按照下列步骤验证一遍。

| 步骤                 | 状态 | 目标                     | 操作                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                         |
| -------------------- | ---- | ------------------------ | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| **1. 数据链路闭环**  | 卸桨 | 不解锁自检链路           | `python3 uav_system/script/check_data_chain.py`。 21 项全绿 `✔ 正常` 通过。                                                                                                                                                                                                                                                                                                                                                                                                                          |
| **2. 电机/遥控闭环** | 卸桨 | 终端 2 + 接管干跑        | 固定机体，`SWA` / `SWB` / `SWD` 置于上档，油门最低。<br>终端 1：`ros2 launch uav_system uav_system.launch.py state_source:=openvins/nokov`<br>终端 2：`ros2 launch uav_system mission_executor.launch.py mission_source:=propellerless_motor_check`<br>测试两轮，每轮等终端 2 `WAIT_ARM`（若 `SWA` 已在下档，先拨回上档再下拨）。<br>① **正常闭环**：跑完整流程。<br>② **遥控接管**：任务中推拉油门与打杆均不影响飞机；拨 `SWB` 中/下档立即退出 `OFFBOARD` 进 `AUTO.LAND`（再拨回上档仍保持降落）；任意时刻拨 `SWD` 下档触发急停。 |
| **3. 姿态调节闭环**  | 跳过 | 调试架纯 IMU 自稳        | PX4 原生姿态环控制很稳，本轮跳过。                                                                                                                                                                                                                                                                                                                                                                                                                                                                                           | — |
| **4. 动捕悬停闭环**  | 装桨 | NOKOV 自主起飞/悬停/降落 | 相对起飞点爬升至0.6m，稳定悬停 15s无明显漂移振荡，随后自动落地。 <br>终端 1：`ros2 launch uav_system uav_system.launch.py state_source:=nokov` <br> 终端 2：`ros2 launch uav_system mission_executor.launch.py mission_source:=takeoff_hover_land`                                                                                                                                                                                                                                                                           |
| **5. 视觉悬停闭环**  | 装桨 | OpenVINS 悬停            | 终端 1：`ros2 launch uav_system uav_system.launch.py state_source:=openvins`<br> 终端 2：`ros2 launch uav_system mission_executor.launch.py  mission_source:=takeoff_hover_land`<br>                                                                                                                                                                                                                                                                                                                                         |

---

# 3. 系统控制权限

| 模块       | 职责                          | 电机解锁权限                            |
| ---------- | ----------------------------- | --------------------------------------- |
| **终端 1** | 系统感知链路                  | 无                                      |
| **终端 2** | 飞行任务发布，`OFFBOARD` 模式 | 满足条件后请求`SWA`解锁                 |
| **终端 3** | 数据录制                      | 无                                      |
| **遥控器** | 任务授权、应急降落、紧急停桨  | 不开终端 2，任何拨杆/摇杆都无法解锁电机 |
| **PX4**    | 飞行控制、健康检查及失效保护  | 最终解锁判断                            |

---


# 4. 遥控器功能

| 拨杆           | 上档 | 中档            | 下档            | 作用时刻                                                                                                                                           |
| -------------- | ---- | --------------- | --------------- | -------------------------------------------------------------------------------------------------------------------------------------------------- |
| **SWA**（CH6） | 待机 | —               | 任务授权启动    | 仅一次性允许终端 2 启动。无论空中还是落地后，拨 `SWA` 都既不能上锁、也不能停桨、也不能重启任务                                                     |
| **SWB**（CH5） | 待机 | `Land` 自动降落 | `Land` 自动降落 | 终端 2 执行过程中，拨中/下档立即退出 `OFFBOARD`，原自主任务中止且不会自动恢复，用于可控降落；切入降落后拨回上档仍保持降落；终端 2 未启动时不起作用 |
| **SWD**（CH7） | 正常 | —               | `Kill` 紧急停桨 | 任意时刻，最高优先级，直接停桨（空中会坠落）                                                                                                       |

- **`SWA` 授权机制**：- SWA Arm 功能是 mission_executor.py 直接读取遥控器通道6值，未在QGC设置 Arm 功能。
- **摇杆全程无效**：全程摇杆与油门均无效，仅在 SWA 授权启动时要求油门最低
- **降落定位依赖**：`AUTO.LAND` 自动降落依赖板载 IMU + 外部位姿估计，定位异常时需观察飞机实际运动。
- **停桨自锁**：拨 SWD 紧急停桨在空中会直接坠落，未满 5 s 确认上锁前切勿提前拨回上档，防止电机重启


---

# 5. 标准飞行启动流程

## 5.1. 启动命令

工作空间 `~/.bashrc` 预加载：

```bash
source /opt/ros/humble/setup.bash
source /home/jetson/uav_odom_px4/install/setup.bash
```

**终端1感知链路启动** Realsense、Openvins/Nokov，可以后台常驻：
> ```bash
> ros2 launch uav_system uav_system.launch.py state_source:=nokov/openvins
> ```
> 
> **可选参数**： <br>
> `state_source:=<openvins/nokov>` ，决定哪一路定位数据注入PX4。 <br>
> `record:=<true(默认)/false>` ，启用终端3同步记录飞行数据。 <br>
> `record_mode:=<flight(默认)/dataset/all>` ，录制内容。<br>
> `gcs_url`:=udp://@10.1.1.110:14550  ，远程连接主机QGC。


**终端2任务链路启动**：
>```bash
> ros2 launch uav_system mission_executor.launch.py  mission_source:=propellerless_motor_check/takeoff_hover_land/figure_eight
> ```

一键无解锁全链路自检(自动启终端 1、采样 5 s、自动清理)：
```bash
python3 /home/jetson/uav_odom_px4/uav_system/script/check_data_chain.py
```

PX4 软重启(仅上锁时生效，免拔电池)：
```bash
python3 /home/jetson/uav_odom_px4/uav_system/script/reboot_px4.py
```

## 5.2. 飞行流程

<p align="left"><img src="uav_system/docs/uav_flight_flow.png" alt="标准飞行流程" width="65%" /></p>

<details open>
<summary>文本版飞行流程</summary>


```text
          终端 1 启动 uav_system.launch.py
                         │
                         ▼
        终端 2 启动 mission_executor.launch.py
             ┌───────────┴───────────┐
             ▼                       ▼
┌────────────────────────┐   ┌───────────────────┐
│ SWA/SWB/SWD 置于上档    │   │ 下拨 SWA 授权解锁   │
│        油门最低         │   │                   │
└───────────┬────────────┘   └─────────┬─────────┘
            └────────────┬─────────────┘
                         ▼
              开始飞行任务（OFFBOARD）
        ┌────────────────┼────────────────┐
        ▼                ▼                ▼
  正常结束自动降落  SWB 中/下档主动降落  SWD 下档紧急停桨
        └───────┬────────┘                │
                ▼                         ▼
  落地静止 2 s 后自动上锁停桨   SWD 下档保持 5 s 自动上锁
                └───────────┬─────────────┘
                            ▼
                    确认停桨、拨杆复位
```

</details>


---

# 6. 数据录制

**终端3旁路只读录包**，不启动里程计、不连接 PX4、不干预飞行；自动录制纯文本飞行日志 `flight` 与离线数据集 `dataset/`,每 2 GiB 自动切分。

最简启动：
```bash
ros2 launch uav_system record_flight.launch.py tag:=room camera:=color mode:=dataset
```
> **可选参数**：<br>
> `tag:=<str>`：会话目录前缀 <br>
> `output_dir:=<path>`：默认保存到 `/home/jetson/uav_odom_px4/flight_data/<tag>_<时间戳>/{dataset,flight}` <br>
> `color_fps:=<30/15>`：独立拉起D435i时的RGB帧率（默认 `30`）<br>
> `mode:=flight(默认)/dataset/all`： 录制内容<br>
> &emsp; `flight`: 使用TXT纯文本tum格式，按各话题原始发布频率记录轻量动捕/VIO/PX4 状态 <br>
> &emsp; `dataset`: 录制rosbag2，存储双目图像、相机 IMU、标定信息及动捕真值。 <br>
> `camera:=<all|infra_imu|infra|color_imu|color>` <br> dataset模式下相机录制的内容。
> &emsp; `all`：彩色 + 灰度双目 + IMU（全量数据）<br>
> &emsp; `infra_imu`：灰度双目 + IMU（常用双目VIO）(默认) <br>
> &emsp; `infra`：仅灰度双目 <br>
> &emsp; `color_imu`：彩色单目 + IMU <br>
> &emsp; `color`：仅彩色单目

**自动录包内容**： <br>
由终端 1 启动：默认record_mode:=flight，自动记录飞行文本日志，同时采集 OpenVINS 和 NOKOV 数据。 <br>
终端 3 独立启动：通过 mode 指定录制内容，自动复用已运行的传感器及定位节点，按需启动辅助节点。  <br>

**RealSense D435i 默认参数**：<br>
双目红外 848×480 @ 30 Hz（Y8，关散斑、关深度、自动曝光上限 8 ms）、彩色 RGB 848×480 @ 30/15 Hz（RGB8，OpenVINS 默认关闭）、IMU 200 Hz（加速度计与陀螺仪线性插值对齐 unite_imu_method=2）；全流开启 global_time_enabled 时间同步，新启驱动默认硬件复位防丢 IMU。


**录制文件结构**：
```bash
flight_data/
└── room_20270102_041200/
    ├── flight/
    │   ├── 00_飞行成功.txt     # 飞行结果摘要
    │   ├── nokov.txt          # 动捕真值
    │   ├── openvins.txt       # 原始 VIO
    │   ├── uav_odom.txt       # 外参转换后的位姿
    │   ├── px4_odom.txt       # EKF2 融合位姿
    │   ├── setpoint.txt       # 期望轨迹
    │   ├── px4_imu.txt        # 飞控 IMU
    │   ├── state.txt          # 模式、解锁、EKF、RC
    │   ├── mission.txt        # 任务状态变化
    │   └── config.yaml        # 本次实验参数快照
    └── dataset/
        ├── metadata.yaml
        └── dataset_0.db3
        └── dataset_1.db3      
```

---
# 7. 评估程序


```bash
python3 uav_system/eval/evaluate_hover.py flight_data/<记录目录>/flight
```
自动生成以下结构：
```bash
记录目录/
├── flight/
└── eval/
    ├── report.html       # 交互式网页
    ├── flight.pdf        # 完整报告
    ├── trajectory.*      # 飞行轨迹
    ├── errors.*          # 定位误差
    ├── statistics.*      # 精度统计
    ├── metrics.csv
    ├── aligned.csv
    └── summary.txt
```

---

# 8. 异常场景机制速查

> **两条底线**：`ABORTED` 只代表终端 2 交权退出，**不代表电机已停转**；发出 `AUTO.LAND` 请求**不代表飞控已进入降落**，均须以飞控实际状态和目视观察为准。

| 异常情况 | 触发条件与自动行为 | 飞手动作 |
|---|---|---|
| **地面准备异常** | 起飞前位姿过期、EKF 无效或漂移超 `0.25 m / 15°`：发令前退回 `WAIT_FCU` 并清授权；发令后失效直接中止 | 检查定位源与静止状态后重新发令 |
| **主动接管 / 轨迹异常** | 拨 `SWB` 中/下档 → 停止推进进 `WAIT_TAKEOVER`（≤ `3 s`）→ 飞控切 `AUTO.LAND` → 终端 2 打 `WARN` 退出且绝不抢回（回拨上档仍保持降落） | 核实进入 `AUTO.LAND`，触地静止 `2 s` 自动上锁 |
| **超水平围栏 / 起飞超时** | 偏离起飞点 `> 1.5 m` 或起飞 `> 30 s` → 请求 `AUTO.LAND` 并监控落地，最终记 `ABORTED` | 盯紧降落轨迹，必要时 `SWD` 急停 |
| **定位断流 / 跳变 / EKF 失效** | 断流 `> 0.5 s`、跳变 `> 0.5 m / 0.6 rad`、速度 `> 8 m/s` 或 EKF 失效/过期 `> 2.0 s` → 立刻停发目标、请求一次 `AUTO.LAND` 并打 1 Hz 告警日志 | 定位异常时 `Land` 不保证原地垂直，随时准备 `SWD` 停桨 |
| **VIO 缓慢漂移** | 单帧门控与 EKF2 可能无法完全识别慢漂，偏离超 `1.5 m` 才触发围栏 | 目视发现持续偏移立即拨 `SWB` 降落或 `SWD` 急停 |
| **`AUTO.LAND` 确认超时** | 请求降落 `> 3 s` 仍在 `OFFBOARD` → 停发目标并 `ABORTED` 退出，由 PX4 `COM_OF_LOSS_T=1.0 s` 接管 | 拨 `SWB` 降落或 `SWD` 急停 |
| **Jetson 死机 / 串口断连** | 目标流中断 `1.0 s` 后，PX4 按 `COM_OBL_RC_ACT=4` 执行降落 | 目视确认降落，必要时 `SWD` 停桨 |
| **遥控器失联** | 失联 `0.5 s` → PX4 自动触发 `NAV_RCL_ACT=3`（`Land`，严禁室内返航） | 确认净空等待落地 |
| **空中误拨 `SWA`** | 原生解锁映射已关闭，执行中完全忽略 `SWA` | 无需操作，接管只用 `SWB` / `SWD` |
| **空中倾覆** | 横滚/俯仰 `> 80°` 持续 `1.0 s` → PX4 固件级停桨（Flight Termination） | 确认停桨后拨 `SWD` 并断电再扶正 |
| **触发 `SWD` Kill** | 最高优先级立刻切断电机输出并中止任务（空中会直接坠落） | **保持 `SWD` 下档 ≥ 5 s 至确认上锁**，切勿提前拨回防电机重启 |

---

# 9. 关键参数与串口连接

以下 PX4 1.17 参数均已写入飞控并经重启回读确认；重置机架或刷写固件后需重新核对。

## 9.1. 外部视觉、传感器与电池

| 参数 | 值 | 说明 |
|---|---:|---|
| **`EKF2_EV_CTRL`** | **`11`** | 融合外部视觉水平位置(`1`) + 高度(`2`) + 偏航(`8`) |
| **`EKF2_HGT_REF`** | **`3`** | 主高度源选 EV，避免室内气压计受气流漂移 |
| **`EKF2_MULTI_IMU`** / **`SENS_IMU_MODE`** | **`0`** / **`1`** | 单 EKF 实例 + 自动选主 IMU |
| **`SYS_HAS_MAG`** / **`EKF2_MAG_TYPE`** | **`0`** / **`5`** | 关闭磁力计预检与融合，规避室内/动捕场铁架磁干扰 |
| **`BAT1_N_CELLS`** / **`BAT1_V_DIV`** | **`6`** / **`9.8776`** | 6S 电池分压校准（匹配实测电压） |

## 9.2. 遥控映射与安全保护

| 参数 | 值 | 说明 |
|---|---:|---|
| **`RC_MAP_ARM_SW`** / **`MAN_ARM_GESTURE`** | **`0`** / **`0`** | 彻底禁用原生开关解锁与摇杆手势解锁 |
| **`RC_MAP_FLTMODE`** / **`COM_FLTMODE1..6`** | **`5`** / **`-1,-1,11,11,11,11`** | `SWB` 上档 `Unassigned`，中/下档均为 `Land`（彻底去除自稳） |
| **`RC_MAP_KILL_SW`** / **`COM_KILL_DISARM`** | **`7`** / **`5.0 s`** | `SWD` 紧急停桨，持续 Kill `5 s` 自动上锁 |
| **`COM_RC_OVERRIDE`** / **`MPC_LAND_RC_HELP`** | **`0`** / **`0`** | 关闭自动模式摇杆覆盖与 `Land` 摇杆微调（全程摇杆无效） |
| **`COM_OF_LOSS_T`** / **`COM_OBL_RC_ACT`** | **`1.0 s`** / **`4`** | OFFBOARD 失联 `1 s` 目标动作为 `Land` |
| **`COM_RC_LOSS_T`** / **`NAV_RCL_ACT`** | **`0.5 s`** / **`3`** | 遥控失联 `0.5 s` 自动切 `Land`（严禁室内返航） |
| **`MPC_LAND_SPEED`** / **`COM_DISARM_LAND`** / **`COM_DISARM_PRFLT`** | **`0.45 m/s`** / **`2.0 s`** / **`15.0 s`** | 柔和降落；触地 `2 s` 自动上锁；解锁未起飞 `15 s` 自动上锁 |
| **`CBRK_FLIGHTTERM`** / **`FD_ACT_EN`** / **`FD_FAIL_R/P`** | **`0`** / **`1`** / **`80° (1.0 s)`** | 空中倾覆超 `80°` 持续 `1 s` 自动停桨防扫桨 |

## 9.3. 串口通信与连接方式

PX4 已持久化 `MAV_1_CONFIG=102`（TELEM2）、`MAV_1_MODE=2`（Onboard）、`SER_TEL2_BAUD=921600`。`uav_system.launch.py` 默认 `fcu_url:=auto`（优先 USB，否则回退 TELEM2）与 `quiet_fcu_events:=true`（屏蔽 QGC 转发时的 `mavros.sys` 事件刷屏）。

| 对比项 | USB 直连（桌面调试） | TELEM2 经 USB-TTL（正式装机） |
|---|---|---|
| **物理接口** | Micro-USB 或 JST-GH USB 口 | JST-GH 6-pin **TELEM2**（仅接 **TX / RX / GND**，不接 5V） |
| **设备与 `fcu_url`** | `/dev/ttyACM0:57600` | `/dev/ttyUSB0:921600`（FT232/CP2102/CH340，建议带隔离/TVS 并套热缩管） |
| **飞控供电** | 桌面可 USB 供电；上机走 POWER1 | 必须由电池经 POWER1 独立供电（先开 PX4 再开 Jetson 防倒灌） |
| **系统配置** | 禁 `ModemManager` + udev 防休眠 | 同左（仍经 Jetson USB 口） |

---

# 10. 仓库结构

```text
uav_odom_px4/
├── build.sh                            # 构建 ROS 2 工作区，建立源码软链接
├── perception/
│   ├── open_vins/                      # OpenVINS 视觉惯性定位（Git 子模块）
│   └── nokov/                          # NOKOV 动捕驱动（nokov_odometry）
├── uav_system/
│   ├── launch/
│   │   ├── uav_system.launch.py        # 终端 1，启动定位源、MAVROS、位姿桥接及默认录制
│   │   ├── mission_executor.launch.py  # 终端 2，加载指定任务
│   │   └── record_flight.launch.py     # 录制调度，支持终端 3 独立启动
│   ├── config/
│   │   ├── state_sources/              # openvins.yaml、nokov.yaml，定位源与坐标变换
│   │   └── mission/                    # 卸桨测试、起飞悬停与水平八字任务的 YAML 参数
│   ├── mission/
│   │   ├── __init__.py                   # 相对起飞、定高与水平围栏公共基类（PositionMission）
│   │   ├── propellerless_motor_check.py  # 卸桨电机测试
│   │   ├── takeoff_hover_land.py         # 起飞、悬停、自动降落
│   │   └── figure_eight.py               # 水平慢速八字任务
│   ├── recorder/
│   │   ├── flight_recorder.py            # 按任务保存 TXT 轨迹、状态、结果摘要和配置快照
│   │   └── dataset_recorder.py           # 相机配置、数据流就绪检查与 rosbag2 录制
│   ├── eval/
│   │   ├── evaluate_hover.py             # 悬停与八字离线评估，生成网页、PDF、图表与指标
│   │   ├── hover_charts.js               # 共享 SVG 图表渲染脚本
│   │   └── hover_report.html             # 交互式离线评估报告模板
│   ├── geometry.py                     # 坐标变换、杆臂补偿与协方差转换
│   ├── common.py                       # 超时常量、输入时钟、进程/串口互斥与串口探测
│   ├── odom_bridge.py                  # 校验并转换主定位源，向 PX4 发送外部位姿
│   ├── mission_executor.py             # 遥控授权、任务执行、接管与降落
│   ├── script/
│   │   ├── check_system_logic.py       # 离线逻辑测试
│   │   ├── check_data_chain.py         # 实机数据链路自检
│   │   ├── reboot_px4.py               # 飞控软重启工具
│   │   ├── figure_eight.html           # 水平八字轨迹离线预览
│   │   └── mount-measure.html          # 相机安装测量、外参估算与动捕对齐说明
│   └── docs/                           # 流程图与本地验证记录
├── flight_data/                        # 默认实验输出，目录格式见第 6 节
└── third_party/                        # 本地 SDK 与固件，构建时跳过
```

---

# 11. 构建与检查

## 11.1. 首次部署与构建

在已安装 ROS 2 Humble 和 colcon 的 Jetson 上，首次部署时拉取仓库及 OpenVINS 子模块。已有工作区可直接进入下一步。

```bash
cd /home/jetson
git clone --recurse-submodules https://github.com/liuhestu/UAV-ODOM-PX4.git uav_odom_px4
```

首次部署或修改 OpenVINS C++ 源码后，在工作区根目录执行全量构建。

```bash
cd /home/jetson/uav_odom_px4
source /opt/ros/humble/setup.bash
./build.sh
source install/setup.bash
```

**日常修改**　已有软链接的 Python 模块、启动文件、任务脚本和 YAML 配置，重启对应进程即可加载。只修改任务参数时，重新启动终端 2 即可。

新增模块、启动文件、任务或修改安装入口后，按包构建。新增顶层 Python 模块时，同步更新 `build.sh` 的软链接列表。

```bash
./build.sh --packages-select uav_system
source install/setup.bash
```

修改 NOKOV 包的安装内容时，将包名换为 `nokov_odometry`。

## 11.2. 离线逻辑检查

在工作区根目录执行。测试覆盖坐标变换、串口选择、定位源配置、任务状态机和录制逻辑，末尾显示 `OK` 表示通过。

```bash
cd /home/jetson/uav_odom_px4
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 -B -m unittest -v uav_system/script/check_system_logic.py
```

## 11.3. 实机数据链路自检

按第 2 节第 1 步卸桨，确认飞控已上锁，先退出正在运行的终端 1 和终端 2。下列命令任选一条。

```bash
# 默认依次检查 OpenVINS 和 NOKOV，合并输出一张表
python3 uav_system/script/check_data_chain.py
```

每轮自检自动启动终端 1 并关闭录制，默认最多预热 30 秒、采样 5 秒，结束后自动停止该轮进程。可用 `--warmup` 和 `--window` 调整每轮时长。连接多个串口且自动识别有歧义时，用 `--fcu-url /dev/ttyUSB0:921600` 指定实际设备和波特率。

按「检查轮次」查看各定位源的结果，确认必检项全部正常。默认关闭的彩色流标为「可选」。出现「需检查」或「异常」时，按表格下方对应轮次的日志路径排查。
