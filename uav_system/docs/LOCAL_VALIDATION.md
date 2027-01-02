# 本地环境与当前验证

架构、启动方式、任务/状态源扩展和终端状态见 [ARCHITECTURE.md](ARCHITECTURE.md)。本文件只保留本机环境、验证方法与当前结果，不累积旧版本流水。

## Jetson 环境

SSHFS 工作区直接编辑源码；构建和 ROS 检查在 Jetson 的 `/home/jetson/uav_odom_px4` 执行。使用 ROS1 Noetic，不混入 Humble，也不加载 `.legacy_catkin` 的旧构建环境。

```bash
ssh jetson-uav-odom 'cd /home/jetson/uav_odom_px4 && ./scripts/build.sh'
```

本机运行环境需要外部 RealSense 工作区和 `/usr/local/lib` 中的兼容库；项目 overlay 最后加载：

```bash
source /opt/ros/noetic/setup.bash
source /home/jetson/jin_ws/uav_ws/devel/setup.bash
source /home/jetson/uav_odom_px4/devel/setup.bash --extend
export LD_LIBRARY_PATH=/usr/local/lib:${LD_LIBRARY_PATH:-}
```

Jetson 的 `~/.bashrc` 已默认加载 Noetic、上述 RealSense 工作区和当前项目 overlay，并清理 Humble/yahboom 残留路径。新终端自动生效；现有终端执行 `source ~/.bashrc`。显式 `ros 2` 切换 Humble，`ros 1` 切回 Noetic/UAV。通过新交互 shell 的包查找及 `roslaunch --files` 检查，不启动节点。修改前备份为 `/home/jetson/.bashrc.before_uav_noetic_20261003_234810`。

`--extend` 用于保留外部 RealSense 包路径。这是本机环境记录，不是其他机器的通用路径。依赖见 `requirements.txt`；本机曾使用 `px4_exp/.venv` 中的 pymavlink，若系统 Python 缺少该依赖，需明确所用解释器或 PYTHONPATH。

## 软件验证

在 Jetson 工作区根目录执行：

```bash
bash src/uav_system/scripts/run_checks.sh
./scripts/build.sh
source devel/setup.bash
export LD_LIBRARY_PATH=/usr/local/lib:${LD_LIBRARY_PATH:-}
python3 src/uav_system/test/verify_executor_wait.py
```

检查脚本包含数学、健康策略、协议、任务与执行状态机、服务替身、watchdog 和布局检查。隔离 ROS 脚本使用独立 master 11329，端口必须没有活动 listener；仅启动 mock 数据源与 Executor，不启动 MAVROS，也不连接实际 FCU。预期 ready/arm_ready=false、三任务 WAIT_SYSTEM、重复启动被拒绝；结束后清理本轮子进程。

安装布局验证使用临时 DESTDIR 和隔离 Python 路径，确认模块来自安装目录、任务能加载、旧模块不被复制。源码只有 uav_core 保留 __init__.py；catkin 生成的开发空间入口不属于源码，不能据此判定源码目录整理失败。当前 setuptools 对命名空间包可能打印入口文件不存在的提示，需以实际导入结果判断。

## 硬件验证边界

启动 Executor 会在条件满足后自动请求 OFFBOARD 和 ARM。硬件/飞行动作、PX4 参数写入和固件刷写需要本次任务明确授权；只做软件检查时不要启动实机 Executor。

- 防止重复启动相机、OpenVINS 或 MAVROS。已有外部进程时按架构文档使用 start_source/start_mavros，或调整源 YAML 的相机启动及 owned_nodes。
- 当前 OpenVINS 的 calibrated/verified=true 来自用户对本机外参与世界对齐的确认，软件没有独立完成精确标定。新状态源或新安装必须重新验证；不能直接复制这些确认标志。相机图像尺寸、raw/rectified 与内外参匹配在 OpenVINS 源侧核对。
- 本地 OpenVINS 曾修正静态 ZUPT 完成后的里程计发布时序；静止时有输出不证明运动轴向、漂移或标定准确。
- PX4 Observer 只支持单 EKF，读取验证 EKF2_MULTI_IMU=0、SENS_IMU_MODE=1、SENS_MAG_MODE=1；不把缺失参数当零，也不自动写参数。运行 Observer 时避免同时使用 QGC MAVLink Console。
- 用户约定程序控制任务，遥控器只保留 KILL。是否已经在 QGC 关闭遥控器 ARM，需要实际读取确认；程序不为恢复遥控器 ARM 而请求 POSCTL/MANUAL。
- 任务运行中断连、飞控重启、源 session/估计器 reset 或人工接管后不续飞。故障定位并结束旧任务后，重新建立基础系统与新任务；start_source=true 管理的 OpenVINS 会随基础系统停止/启动，外部源不会。
- 后续 SITL 必须提供随模拟机体运动的实际反馈，并分别验证任务控制、降落判定和失效保护；固定 mock 数据源不作为飞行反馈。

## 当前验证结论（2026-10-06）

| 范围 | 结果与边界 |
|---|---|
| 单元与结构检查 | 110 项通过，含调试架姿态/推力、目标互斥、实际模式/ARM 顺序、准备与飞行故障、断连/重启锁定、接管、正常降落和空中禁上锁 |
| catkin 构建 | uav_system 及依赖共 4 个包增量构建通过 |
| 隔离 ROS | 三任务 WAIT_SYSTEM、配置覆盖/冲突、健康诊断和重复启动拒绝通过；没有 MAVROS/FCU |
| 安装空间 | 领域模块、三个任务与配置在临时安装空间可加载；无旧 hover/stand_attitude 任务 |
| 无桨实机 hover 启动 | 2026-10-06 永久启用静态初始化后通过；真实 EV 接收/融合、OFFBOARD/ARM、保持约 5 秒、AUTO.LAND、DISARM、DONE；用户听到电机启动，结束 armed=false，输出回到 1000 |
| SITL / 实际悬停或轨迹飞行 | 本轮未执行，软件验证不证明实际运动或落地判定成功 |

本轮证据位于 Jetson：`/tmp/uav_rig_mission_checks.log`、`/tmp/uav_rig_mission_build.log`、`/tmp/uav_rig_mission_ros.log`；隔离 ROS 与安装目录见对应日志。这些是临时证据路径，不能保证长期存在。

后续验证更新本节的日期、当前代码验证结果及未覆盖范围，不恢复按版本累积的历史流水。旧 `VALIDATION.md` 已删除。


## 当前无桨电机测试状态（2026-10-06）

用户确认电池已接、桨叶已卸，明确授权启动 hover，并要求正式 OpenVINS 参数永久生效，不再使用临时配置。本次直接修改 `src/open_vins/config/realsense/estimator_config.yaml`：try_zupt=true、init_dyn_use=false，其他估计器、外参和健康阈值不变。配置解析与布尔值检查及该文件 git diff --check 通过；YAML 修改无需重编译。此前 try_zupt=false 的试运行卡在初始化，已停止；其失败不代表当前结果。

停止前一轮基础 launch 和独立相机 launch，确认退出后用 `uav_system.launch start_mavros:=false` 重建基础链，相机由正式源配置统一管理，已有 MAVROS 复用。没有传入 source_config/config_path/executor_config/mission_config 覆盖，不再使用 `/tmp/uav_bench_factory` 或 `/tmp/uav_hover_bench_source.yaml` 参数。日志和采集脚本仍在 /tmp，属于运行证据，不是配置文件。未写 PX4 参数或直接调用 ARM。

静止约 20 秒后 OpenVINS 初始化成功并持续输出真实里程计，Adapter healthy=true；约 21 秒时 Observer received/fused=true，确认单 EKF 实例 0 的位置/高度融合，Supervisor ready/arm_ready=true、reasons=[]，地面 ON_GROUND。随后实际启动 `mission_executor.launch mission_source:=hover`，有效 hover_seconds=5.0、auto_arm=true。该任务固定确认时 PX4 local 位置，无爬升阶段。

采集到的流程（相对任务采集开始）：PRESTREAM 约 3.70 秒；实际 armed=true、HOVER 约 8.16 秒；WAIT_LAND_MODE 约 13.18 秒；实际 AUTO.LAND 约 14.16 秒；WAIT_DISARM 约 14.22 秒；实际 armed=false 约 15.16 秒；DONE 约 15.19 秒。实际 HOVER 持续约 5.02 秒。前四路 RCOut 由 1000 升至约 1100–1102，约 14.29 秒回到 1000；用户随后确认听到电机启动声音，实际电机转动得到用户观察支持。

25 秒采集结束时任务 DONE，FCU connected=true、armed=false、OFFBOARD、ON_GROUND，前四路输出 1000；ready/arm_ready=true、EV received/fused=true。结束后停止本轮 Executor，基础系统/相机/MAVROS保持运行。结束模式为 PX4 遥测确认的 OFFBOARD，不宣称 Executor 主动恢复了模式；本轮确实观察到正常降落 AUTO.LAND。新任务必须重新启动，不能恢复或自动重复本轮任务。

正式配置从仓库加载、静止初始化、真实 EV 反馈/融合、目标预发送与实际 mode/ARM、短时保持、正常落地确认/上锁和电机输出响应已在此次无桨台架场景观察。未执行带桨、实际悬停/轨迹飞行或 SITL，不能据此宣称位置控制精度、运动中定位或飞行安全已验证。Jetson 系统日期显示 2026-10-03，与用户环境日期不同；未调整时钟。

证据：Jetson `/tmp/uav_hover_static_system.log`、`/tmp/uav_hover_static_executor.log`、`/tmp/uav_hover_static_precheck.log`/`.json`、`/tmp/uav_hover_static_test.log`、`/tmp/uav_hover_static_result.json`。采集包含 raw/canonical/EV/local、实际状态、任务阶段、目标、MAVROS设定点和电机输出。外部 launch 日志使用轮转；运行 PID 后续需重新核对，不凭历史记录假设仍存活。未提交或推送。


## 调试架任务与入口调整

本轮仅实施代码、配置、文档及隔离软件验证，没有启动实机 Executor、写 PX4 参数或执行带桨动作。新增 `rig_attitude_hold`：固定平移调试架上的水平姿态/初始偏航保持，归一化推力默认 0.10，升/保持/降各 3/5/3 秒；默认值没有经过带桨回正能力验证。预发送为零推力姿态目标，实际 OFFBOARD/ARM 确认后才开始包络；结束/健康故障先零推力，鲜活地面确认后上锁，不进入 AUTO.LAND。人工接管、断连/重启仍锁定终止，禁止空中强制上锁。

`hover` 重命名为 `propellerless_motor_check`，任务配置使用 duration_seconds；上节实机证据仍保留当时的 hover 名称，不能视为新姿态任务的硬件验证。模拟数据源与无桨任务通过 state_source/mission_source 区分，源配置统一移至 `config/state_sources/mock.yaml`。删除 mock_system.launch，模拟节点通过 source.nodes 直接交给 State Source Manager 管理。统一入口显式组合 mock 数据源和任务时，强制关闭 MAVROS、Observer、Backend 输出和自动 ARM。

新增测试使用内存 ROS/服务替身，验证姿态类型、数值和推力限制、MAVROS scaling、零推力准备/故障处理、目标互斥和地面确认。隔离 master 11329 上验证三个任务等待、配置归一化和故意传 true 后 mock 数据源仍禁止硬件路径。实机 MAVROS raw attitude 转换、电机推力响应、带桨自稳及 SITL 尚未验证。

当前隔离 ROS 证据目录：Jetson `/tmp/uav_executor_ros_9pchdy34`；安装空间验证：`/tmp/uav_rig_install_yjkYnp`（安装日志 `/tmp/uav_rig_mission_install.log`）。106 项检查、4 包增量构建、移动 mock 数据源配置后的隔离 ROS 检查及安装加载均通过。

命名职责修正：propellerless_motor_check 仅为 Mission，由 mission_executor.launch 加载 src/mission/propellerless_motor_check.py 与 config/mission/propellerless_motor_check.yaml，使用已有真实 OpenVINS/NOKOV/PX4 状态。模拟里程计源独立恢复为 mock（state_sources/mock.yaml 的 source.nodes、mock_state_source.py），仅用于软件测试。任务不启动或模拟数据源。

职责分离后的验证日志：`/tmp/uav_mock_source_separation_checks.log`、`/tmp/uav_mock_source_separation_build.log`、`/tmp/uav_mock_source_separation_ros.log`。

删除 mock_source.launch：模拟节点启动信息直接写入 state_sources/mock.yaml 的 source.nodes，由 State Source Manager 通过 roslaunch API 管理；复杂源仍引用原有 launch，进程退出监测、重复节点检查及 start_source=false 不变。新增直接节点配置的正反例检查，未启动实机节点。

直接源节点验证日志：`/tmp/uav_source_nodes_checks.log`（109 项通过）、`/tmp/uav_source_nodes_build.log`（4 包增量构建通过）、`/tmp/uav_source_nodes_ros.log`。

无桨任务最终命名为 propellerless_motor_check，任务类 PropellerlessMotorCheck；同名 Python/YAML、加载测试、隔离 ROS 检查脚本及使用示例已同步。109 项检查、4 包增量构建、只读 roslaunch --dump-params 和新任务加载/5 秒计时检查通过。证据为 `/tmp/uav_motor_check_rename_checks.log`、`/tmp/uav_motor_check_rename_build.log`、`/tmp/uav_motor_check_rename_params.yaml`、`/tmp/uav_motor_check_rename_install.log`。本轮仅重命名与软件验证，未启动实际 Executor、ARM 或写 PX4 参数；未提交/推送。

默认任务统一改为 propellerless_motor_check：mission_executor.launch、uav_system.launch、节点缺省参数和 Python 加载器均一致，起飞任务必须显式指定。保留当前任务 YAML 的 duration_seconds=10.0；测试读取配置并验证完成边界，避免把任务持续时间写死为 5 秒。110 项检查及 4 包增量构建通过。软件验证日志为 `/tmp/uav_default_motor_check_checks.log`、`/tmp/uav_default_motor_check_build.log`、`/tmp/uav_default_motor_check_ros.log`。本轮未重启实际基础系统、启动实机 Mission 或写 PX4 参数。默认仍可请求 ARM，仅限卸桨。


## 本次 ARM 拒绝诊断

用户明确授权按既有卸桨场景运行一次并检查原因。新增日志区分 Executor 本地门控、Backend 本地门控、MAVROS 服务异常和 FCU ACK 返回值；原有门控及单次请求策略保持。110 项软件检查及 4 包增量构建通过，日志 `/tmp/uav_arm_diagnostic_checks.log`、`/tmp/uav_arm_diagnostic_build.log`。

启动前确认没有相机/MAVROS/任务进程，发现旧崩溃 OpenVINS 留下不可达的 /ov_msckf 注册，仅清理该失效注册；这一步没有启动 Mission 或 ARM。随后从正式配置启动 OpenVINS 基础链，约 52 秒时真实 EV 融合、估计器、通信和地面门通过。启动一次 propellerless_motor_check，预发送后主动请求 OFFBOARD，收到 command=176/result=0 并确认实际 OFFBOARD，再发送一次 ARM。

Backend 明确转发了 ARM，FCU 1/1 返回 COMMAND_ACK(command=400,result=1)，即 MAV_RESULT_TEMPORARILY_REJECTED；MAVROS/Backend 均记录 success=false,result=1。请求已接收，没有 ACK 超时或重试；任务 BLOCKED，未进入电机运行阶段。

捕获 MAVLink EVENT，并用包内 PX4 官方事件提取脚本生成定义、匹配事件 ID，确认 check_estimator_high_accel_bias 和 commander_arm_denied_resolve_failures。轴索引 0 的偏置约 -0.379516 m/s²，大于当时测试阈值 0.300000 + 不确定度余量 0.067116 ≈ 0.367116 m/s²。相关参数为 EKF2_ABL_LIM，事件里的 0.300000 是 PX4 的测试基准，不直接等同于参数值。其他事件包括无全局位置、无任务、无地面站连接等，不把其他模式的检查或提示全部当成 OFFBOARD 解锁的阻塞。项目 ready/arm_ready=true 不代表 PX4 原生解锁检查通过。

结束确认 connected=true、armed=false、OFFBOARD、ON_GROUND，Executor 已停止；基础系统保留运行，PID 221886 为本次记录，后续应重新核对。没有写 PX4 参数、绕过检查、重试 ARM、带桨或飞行操作。本次不证明电机响应成功。

证据在 Jetson：`/tmp/uav_arm_diagnostic_system.log`、`/tmp/uav_arm_diagnostic_executor.log`、`/tmp/uav_arm_diagnostic_trace.jsonl`、`/tmp/uav_arm_diagnostic_result.json`、`/tmp/uav_arm_diagnostic_events.jsonl`、`/tmp/uav_arm_diagnostic_decoded_events.json`。事件定义 `/tmp/uav_arm_diagnostic_px4_events.json` 由仓库源码只读提取，未写入飞控。采集程序在 /tmp，不覆盖正式配置。

## 校准后基础系统未就绪排查

用户报告重新校准 PX4 IMU 后 uav_system.launch 启动失败。读取最新日志发现基础节点已启动，旧任务始终 WAIT_SYSTEM，随后用户 SIGINT 退出。仅重启基础系统（start_mission_executor:=false）复现；未启动 Mission、发送模式/ARM 请求或写 PX4 参数。

RealSense D435i 当前枚举为 USB 2.1，驱动拒绝两路 Infrared 848×480@30 Y8 配置。8 秒订阅观察收到 1565 条 camera/imu，双目图像和 OpenVINS odom 均未收到；source healthy=false，ready/arm_ready=false，PX4 connected=true、armed=false，实际模式 AUTO.LOITER（观测值，程序未请求该模式）。因此当前未就绪的直接原因是双目图像流未启动，不能归因于 PX4 加速度计校准。保持图像配置和标定参数，需恢复相机 USB 3 连接后再验证。

本轮自建诊断基础系统已发送 SIGINT 停止，避免用户重新插接后重复启动。证据：Jetson /tmp/uav_base_restart_diagnostic.log。未执行电机任务或飞行。

## 初始化重置基准与融合诊断修正

用户询问如何解决再次启动 Mission 持续 WAIT_SYSTEM。读取实际状态确认此前 EV received/fused 已恢复，唯一阻塞为 Supervisor 锁定的 PX4 estimator reset；用户随后已退出基础系统和任务。没有发送 ARM、模式请求或写 PX4 参数。

只启动基础链（start_mission_executor:=false）复现另一项启动误判：OpenVINS 尚未初始化时 PX4 保留旧 EV/aid 时间戳，Observer 的 received/fused=false 但 reset_valid=true；Supervisor 把该观察的重置计数当基准。约 20 秒恢复融合后计数变化，被锁定为 reset fault，导致显式重启基础链仍无法就绪。改为新 Supervisor 首次 received=true 且 fused=true 时才建立计数基准；建立后即使融合丢失，任何后续计数变化仍锁定，保留会话/重启终止策略，不自动恢复任务。

增加各融合检查字段的失败原因、失败快照与计数变化日志，修正 Observer 失败时仍显示“fusion observed”的描述。SystemStatus reasons 提供明确 reset 故障和 EV detail，Mission WAIT_SYSTEM 日志显示健康阻塞项。未改变健康/融合阈值、ZUPT、相机外参或 PX4 配置。

115 项检查通过，4 包增量构建通过。相机已枚举为 USB 3 5000 Mbps。修正后重启基础链，45 秒静态观察中约 25 秒起 ready=true，之后约 20 秒连续保持；EV received/fused=true、重置计数稳定，实际 armed=false。未启动实机 Mission 或重复电机试验；上次 ARM 后短暂融合失效的物理或估计原因尚未确定，不能由本次启动修正宣称解决。

保留本轮基础系统运行（本轮 PID 449824，仅用于记录，操作前重新核对），没有 Mission。证据：Jetson /tmp/uav_ev_diagnostics_checks.log、/tmp/uav_ev_diagnostics_build.log、/tmp/uav_ev_diagnostics_system.log、/tmp/uav_ev_diagnostics_static.json、/tmp/uav_ev_baseline_fixed_system.log、/tmp/uav_ev_baseline_fixed_static.json。未提交或推送。

## 解锁后健康失效：异步观察时间比较

用户再次运行任务后要求定位失效项，本轮仅读取日志、修改软件并离线验证，没有重启实机节点、ARM、切模式或写参数。最近一轮 LINK_TEST 于 01:16:51.689 开始，01:16:59.453 因 readiness lost 故障终止，保持约 7.764 秒。

01:16:59.412 的观察快照中，EV position/height fused=true、innovation_rejected=false，local 四项有效性均 true，cs_ev_pos/cs_ev_hgt=true，无惯性航位推算。唯一 EV 失败字段为 estimator_status_flags.timestamp：1517581895，比先前读取的 local.timestamp=1517581657 晚 238 微秒。观察器顺序读取五个异步发布的 topic，却使用 local 时间作为所有字段上限，因此误判正常较晚的状态发布为未来数据。该误判还使依赖地面 EV 证据的旧 estimator constant-position 位处理失效，造成第二个健康 FAIL。

修正为使用同一观察中最新 publication timestamp 作为比较基准，同时显式检查 local timestamp 的年龄，保留 2 秒过期限制、融合/创新/模式和所有重置门控。新增异步 238 微秒及过期 local/aiding 回归；117 项检查与 4 包增量构建通过。将实际退出快照离线重放，结果 received=true、fused=true、failures=[]。证据：Jetson /tmp/uav_ev_async_clock_checks.log、/tmp/uav_ev_async_clock_build.log、/tmp/uav_ev_async_abort_snapshot.json。

更早 01:14:05 的另一轮退出日志仅 estimator validity FAIL，EV 证据为 PASS、地面判定为非 ON_GROUND，不能把所有历史终止都归因于本次时间误判；当前回放也不证明带电机运行能完成 10 秒。现有后台观察器仍加载旧代码，需要用户结束任务并重启基础系统后，新代码才生效。本轮没有自动重复实机测试。

## Mission 结果 INFO

按用户要求，Executor 首次进入 DONE 时记录 INFO `MISSION SUCCESSFUL`，首次进入 BLOCKED/ABORTED/TAKEN_OVER 时记录 INFO `MISSION FAILED`。独立标记保证终止后的循环不会重复输出，保留现有状态/原因日志与进程生命周期。121 项检查及 4 包增量构建通过，含四种终止结果和重复循环回归；未启动实机 Mission、ARM 或切换模式。证据：Jetson /tmp/uav_mission_result_checks.log、/tmp/uav_mission_result_build.log。下一次启动 mission_executor.launch 生效，无需重启基础系统。

## 调试架静止估计与地面判定耦合修正

用户报告 rig_attitude_hold 在 RIG_RAMP_UP 阶段失败。本次读取 01:28:05 退出窗口日志：EV 融合 PASS、local 数据 PASS、估计器有效性 FAIL，同时 ON_GROUND 为 false；约 0.2 秒估计恢复，约 0.8 秒地面确认恢复。退出前曾出现 invalid covariance 警告，但退出当轮 Adapter 已健康，不能直接认定该警告触发任务故障。旧日志未保存各 MAVROS estimator flag，故不能确认该轮唯一具体 flag。

源码核对发现另一项门控耦合：PX4 ekf_helper.cpp 设置 ESTIMATOR_CONST_POS_MODE 为 fake_pos 或 valid_fake_pos 或 vehicle_at_rest；本项目先前只在 grounded_ev=true 时允许该位。静止机体的实际 EV 融合已由 Observer 确认且 fake/dead-reckoning 全部排除时，不应再用落地状态解释这个旧位。改用有效当前会话 EV 证据消除歧义，保留全部姿态/位置/速度有效性和 accel_error 门；真实融合失效仍阻塞。起飞前 ON_GROUND、调试架完成/故障后的地面确认与禁止空中 DISARM 都保留。

补充 estimator_failures 字段诊断到 SystemStatus reasons 和健康日志，后续可准确区分姿态、位置、速度、加速度或 constant-position 位失败。121 项检查和 4 包增量构建通过，含有效 EV/缺失 EV、全部关键 flags 翻转以及既有地面/故障处理回归。本轮没有启动实机节点、ARM、模式切换或参数写入；需要重启基础系统加载新健康逻辑，尚未重复无桨/带桨调试架任务。不宣称此次修正已解决所有估计器异常。日志：Jetson /tmp/uav_stationary_estimator_checks.log、/tmp/uav_stationary_estimator_build.log。

## 调试架正常停止的平滑推力与零推力保持

用户提供自紧桨在急停时飞脱的既往现象，明确要求修正程序中可避免的骤降。本轮仅修改软件与配置，没有带桨、电机运行、PX4/ESC 参数写入。rig_attitude_hold 正常降推力从线性改为 smoothstep（起止斜率为零），默认时长由 3 秒延长到 5 秒；新增 zero_thrust_seconds=2.0（旧自定义配置缺省同为 2 秒），以 RIG_ZERO_THRUST 保持零推力，再交公共地面确认/DISARM 流程。默认任务包络总时长为 3+5+5+2=15 秒，不含初始化/ARM/地面确认与服务确认。

失联、模式接管、KILL/主动上锁和健康故障的停止策略不增加延迟或正推力；故障仍先零推力，鲜活 ON_GROUND 后才可上锁，禁止自动恢复。位置任务维持 PX4 AUTO.LAND，不注入手动推力或改写飞控参数。

122 项检查和 4 包增量构建通过。回归验证正常推力单调下降、曲线端点斜率、零推力保持时段、正常地面上锁、未知/空中地面状态不强制上锁及既有故障立即零推力。日志：Jetson /tmp/uav_rig_soft_stop_checks.log、/tmp/uav_rig_soft_stop_build.log。未实测 RPM/ESC 制动；本修改只平滑指令，不能证明实际减速率或自紧桨固定可靠性，也不能保证紧急停机不松脱。启动新 Mission 时生效，无需重启基础系统。未提交/推送。

## 正常停桨移至共享执行器

按用户要求替代上一节 Mission 内的 5 秒/2 秒停止实现：新增 mission_executor/shutdown.py 的 ThrustStop，由公共 ExecutionController 统一处理姿态任务正常结束。Mission 仅报告工作结束，不再配置或生成降推力/零推力保持。公共 attitude_ramp_down_seconds=2.0、attitude_zero_thrust_seconds=0.5；RAMP_DOWN 从最后实际发出的目标推力开始，采用平滑曲线，再 ZERO_THRUST，结束后进入既有地面确认/DISARM。任务即使完成时直接返回零推力也不能跳过共享下降流程。rig 默认工作 3+5 秒，共享停止 2+0.5 秒，合计约 10.5 秒，不含准备/服务/落地确认。

位置任务仍由共享执行器请求 PX4 AUTO.LAND，不把姿态推力包络混入位置控制。故障、接管、断连仍立即停止，不执行延迟下降；终止不恢复。新增停止中健康失效立即零推力、接管/断连不续发、任务零推力完成不跳过下降回归；125 项检查及 4 包增量构建通过。日志 Jetson /tmp/uav_shared_shutdown_checks.log、/tmp/uav_shared_shutdown_build.log。本轮未启动实际节点、电机或写参数；新 Mission 启动生效，无需重启基础系统。软件仍不保证 ESC 制动与自紧桨机械兼容性。

## Jetson PX4 USB/MAVROS 连接修复（2026-10-07）

PX4 通过 USB 插入 Jetson 后，设备正常枚举为 `/dev/ttyACM0`，稳定路径为：

```text
/dev/serial/by-id/usb-3D_Robotics_PX4_FMU_v5.x_0-if00
```

`jetson` 用户已属于 `dialout`，串口访问测试通过。MAVROS 首次启动立即退出时，日志中的直接原因是：

```text
liblog4cxx.so.10: cannot open shared object file: No such file or directory
```

Jetson 系统安装的是 `liblog4cxx.so.12`，兼容的 `liblog4cxx.so.10` 位于 `/usr/local/lib`；非交互式 `ssh/nohup` 启动不会自动继承交互式 shell 的库路径。因此启动 MAVROS 前必须显式加入：

```bash
source /opt/ros/noetic/setup.bash
source ~/uav_odom_px4/devel/setup.bash
export LD_LIBRARY_PATH=/usr/local/lib:${LD_LIBRARY_PATH:-}
roslaunch mavros px4.launch fcu_url:=/dev/ttyACM0:57600
```

本次使用上述环境启动后，`rostopic echo -n1 /mavros/state` 验证为：

```text
connected: True
armed: False
mode: "AUTO.LOITER"
```

该验证只确认 Jetson 到 PX4 的 MAVLink/FCU 连接，不启动 Mission Executor，也不请求 ARM。


## OpenVINS 初始化与 PX4 EV 就绪排查（2026-10-07）

### 问题原因

本轮将 OpenVINS 内部初始化、Adapter 输出健康、PX4 实际融合和 Observer 证据获取分别检查。仅启动 RealSense 与 OpenVINS、未启动 Adapter/MAVROS/任务时，仍复现 `init-s: unable to select window of IMU readings, not enough readings`。该报错要求初始化 IMU 首尾跨度至少为配置的 2 秒，且两个 1 秒窗口各有至少两条样本；低 disparity 已满足静止条件，不能用 Adapter 拒收解释这条内部报错。

原始 `/camera/imu` 在启动时先向前跳 10.368150 秒，再回退 10.449598 秒。未来样本留在初始化缓存头部，265 条样本的首尾跨度反而是 -8.992743 秒，必须等待后续时间追上才能通过。后续三轮又分别出现约 54.158、9.639、9.108 秒的启动跳变。跳变时 Jetson ROS 时间与单调接收时钟正常前进：例如 IMU 跳 54.157875 秒时，两者只前进 0.103607/0.103597 秒。因此本轮捕获事件不是 Jetson 系统时钟同步跳变造成的；异常位于 RealSense 输出时间戳链路，尚未定位 SDK/驱动中的具体机制。Jetson 日历日期整体偏慢本身不会改变 IMU 样本之间的跨度。

`PR: Unknown parameter to get: SENS_IMU_MODE` 是另一项问题：MAVROS `/param/get` 查询缓存，初始下载尚未完成时可能查不到飞控实际存在的参数。当前飞控实读 `EKF2_MULTI_IMU=0`、`SENS_IMU_MODE=1`、`SENS_MAG_MODE=1`，参数拉取收到 1120 项；同时实读 `EKF2_EV_CTRL=3`、`EKF2_HGT_REF=1`，未修改任何参数。Observer 在参数校验失败后无法查询融合证据，会让 EV received/fused 检查失败；不能仅凭这种失败就断言 PX4 没有融合。

### 解决方法

OpenVINS 增加一次性启动 IMU 缓冲：非有限/负时间戳、重复/回退时间戳或相邻时间戳间隔超过 100 ms 时丢弃候选窗口重新收集；连续覆盖 `init_window_time + 0.10 s`（当前 2.1 秒）后才送入估计器。保留原始时间戳与测量值，原有 2 秒及半窗口初始化检查不变。接收缓存加锁，异步初始化使用私有快照，避免与 IMU 接收线程同时修改同一 vector。没有修改 RealSense 驱动、离线标定、Adapter 时间映射或 PX4 时间同步。

Observer 在首次参数检查前调用只读 `ParamPull(force_pull=false)` 等待初始下载完成，随后继续严格校验三个单 EKF 参数。FCU 断连/遥测过期或参数缺失时重新等待；保留原有融合、创新拒绝、有效性、时效和重置门控，未增加参数 set/push、模式切换或解锁操作。

整理后删除临时 `[init-imu]`/`[init-trim]` 周期统计及计数变量，保留限频的简短窗口不足日志和启动时间异常/成功事件。PX4 完整融合与重置快照降为 DEBUG，正常融合状态仅输出简短 INFO；融合失败与重置仍为 WARN 并保留关键字段。健康报告在 `ready && arm_ready` 时使用 INFO，否则使用 WARN，实际检查结果不变。`PX4 system_status=0` 的 standby/active 检查仍为 diagnostic only，其 FAIL 不独立阻止就绪。

### 验证结果

以下为本轮精简日志前完成的实测与回放结果，日志整理后没有重新启动硬件：

| 验证 | 结果 |
| --- | --- |
| 异常 IMU 序列回放 | 识别向前跳变及回退，随后接纳 407 条样本、跨度 2.10147 秒；采集相对时间 8.66801 秒即可接纳，旧初始化直到 19.08873 秒才有 odom |
| 已有启动缓冲回归 | 正常序列、固定 ±0.7 秒偏移、样本数值/时间戳保持、跳变/回退、断流、非法与重复时间戳、接纳后旁路均通过 |
| 独立源实机启动第 1 轮 | 首次 IMU 到首次 odom 2.377 秒，随后约 200.35 Hz，输出时间戳回退 0 次 |
| 独立源实机启动第 2 轮 | 首次 IMU 到首次 odom 2.387 秒，随后约 200.36 Hz，输出时间戳回退 0 次 |
| 独立源实机启动第 3 轮 | 首次 IMU 到首次 odom 2.409 秒，随后约 200.38 Hz，输出时间戳回退 0 次 |
| 包含 MAVROS 的基础系统全新启动 | 参数下载 1120 项；约 12.34 秒 EV received/fused/reset_valid=true，12.35 秒 ready/arm_ready=true、reasons=[]；45 秒采集剩余期间保持通过，armed 始终 false；没有 Unknown parameter 错误 |

三轮源检查各采集约 23 秒初始化后的 odom，接收年龄中位数约 4.3 ms。第二轮启动附近短暂出现 odom 比 ROS 时间领先约 56 ms，故独立源检查只证明初始化恢复和持续输出；Adapter/PX4 融合以随后完整基础系统的观察为依据。基础系统使用隔离 master 11339、正式 OpenVINS 源配置，没有 Mission Executor。65 秒有界启动结束时的 listener timeout 位于关闭尾部，不作为 45 秒采集期内的融合故障。所有本轮验证启动的节点均已停止。

### 验证边界与构建注意事项

启动缓冲只在首次接纳前生效，不处理接纳后或飞行中的时间跳变；不得用自动时间对齐掩盖后续故障。本轮没有实施 `odomimu -> Jetson` 的动态输出时间校准，没有写 PX4 参数、ARM、电机任务或飞行。系统就绪与 EV 位置/高度融合通过不证明实际悬停、yaw 控制或失效降落可靠性。

Jetson 构建目录曾包含时间戳晚于当前系统时间的产物，造成 catkin 返回成功但跳过新代码。本轮删除受影响的生成对象、库和可执行文件后重编译，并检查产物内的诊断字符串确认修复实际进入二进制。日志精简后的检查结果记录在下节；实测数据不能作为精简后代码再次运行的证据。

证据均在 Jetson：`/tmp/ov_init_baseline*`、`/tmp/ov_init_diagnostic_compiled*`、`/tmp/ov_init_three_starts/`、`/tmp/ov_init_fix_build.log`、`/tmp/uav_px4_param_fix_startup.log`、`/tmp/uav_px4_param_fix_monitor.log`/`.json`。这些是临时文件，可能随清理失效；记录日期为 2026-10-07，不把 Jetson 当时的日历时间视为实际验证日期。


### 日志整理后的检查

本次仅整理代码与记录，未重新启动相机、MAVROS、基础系统或任务。两个 Python 节点语法检查通过；静态检查确认完整 snapshot 只使用 DEBUG，健康报告根据 ready/arm_ready 选择 INFO/WARN。受影响的 ov_init 两个 C++ 对象与共享库已删除后重新编译，ov_core/ov_init 两包构建成功；产物检查确认简短窗口日志存在，临时 `[init-imu]`、`[init-trim]` 日志已移除。Git 空白检查通过，没有新增或运行单元测试，保留已有启动缓冲与融合证据回归用例。本轮新增的两份独立排查文档已归并到本节并删除。

构建证据：Jetson `/tmp/uav_diagnostic_cleanup_build.log`。基础系统下一次启动会加载精简后的节点和库；上面的三轮源启动及 45 秒基础系统观察均为精简前记录。

## OpenVINS 协方差修复与航向异常记录（2026-10-07）

### 问题原因

修复前的带桨任务实际升高约 0.3 m 后保护降落。Adapter 首先在坐标变换前拒收 OpenVINS 原始协方差：pose/twist 最大非对称约 1.04e-6 / 3.98e-6，超过 1e-6 阈值，随后健康状态丢失。当前变换雅可比的有限差分误差约 2.51e-12 / 7.35e-13，1172 条匹配协方差回放误差为 0，未发现 Adapter 变换公式错误。原始矩阵归一化非对称差最高约 7.34%，不能视为普通 double 舍入尾差。

OpenVINS 相机线程更新共享 EKF 状态，IMU 线程同时复制传播缓存。受控实验直接调用实际库，在 EKF 更新上三角、恢复下三角之间暂时停顿：中间矩阵与缓存复制的非对称差均为 0.0735711，fast propagation 输出差为 0.0281118；完整更新后的差为 0，最小特征值为 0.0009091。这验证了未同步读取能够把部分更新矩阵带到输出。实验使用合成状态并控制读取时机；静止地面诊断没有自然复现超限，历史 bag 也没有内部状态，因此不能逐条确认旧异常的内部读取时刻。

修复前证据：`flight_logs/yaw_run_QCGPYt/round2/` 中的 `analysis.json`、`adapter_math_check.json`、`flight_trace_0.bag`、`px4.ulg`。该轮 PX4 1.17.0 ULog 未记录航向重置，不能把它与后续重置混为同一事件。

### 解决方法

相机更新完整结束后发布不可变状态快照，包含同代时间、IMU 均值、15×15 协方差、时间偏移、IMU 标定和最老 clone 时间。高频传播使用快照，快照交换与传播缓存分别加短锁，缓存按快照身份刷新。普通相机、ZUPT、模拟和 groundtruth 初始化路径均接入；传播公式和启动 IMU 缓冲保持原行为。

相机后台线程按值捕获 IMU 时间，消除对回调局部变量的引用；跨线程就绪和移动状态使用 atomic。Adapter 的非对称阈值、非有限与非半正定检查保留。生产源码中的测试停顿、逐帧矩阵日志和诊断开关已移除；本次整理删除两个临时快照测试文件及其运行说明，已完成的测试结果仍保存在证据目录。

### 验证结果

以下均为修复完成后、此次代码与文档整理前取得的结果。证据根目录为 `flight_logs/covariance_fix_zxBkdL/`。

| 检查 | 结果 | 证据文件 |
| --- | --- | --- |
| 受控并发机制复现 | 完整更新正常；读取中间矩阵使缓存与输出不对称 | `controlled_partial_summary.json` |
| 传播数学一致性 | 默认与非默认标定各 150 组，旧、新均值及协方差最大差均为 0 | `math_comparison.json`、`math_calibrated_comparison.json` |
| 并发快照检查 | 1 写线程、4 读线程；6000 次一致性检查、5999 次成功传播，失败 0；旧快照不变，未发布修改不可见 | `snapshot_regression.log` |
| Adapter 保护 | NaN、无穷、负方差、非半正定、不对称超限均拒收，合法矩阵通过 | `check_adapter_protections.json` |
| 修复后地面回放 | 8694 条 raw 无拒收；8687 条匹配 canonical 的协方差回放误差 0 | `fixed_adapter_replay.json`、`fixed_ground.bag` |
| 完整基础链 | 就绪后观察 65.85 秒，无 ready/arm_ready 丢失；采样的 EV received/fused/reset_valid 均通过，armed 始终 false | `fixed_full_system_summary.json` |

删除受影响对象后 `ov_msckf` 构建成功，并以进程加载路径和库符号确认新代码实际运行；构建记录与摘要为 `snapshot_fix_build.log`、`fixed_build_manifest.sha256`。ROS1 已构建运行，ROS2 的时间捕获修正未在本机编译；并发检查覆盖目标路径，未运行 ThreadSanitizer。

编译结束后的两轮静止地面对比，采用相同基础链配置、稳定采样段各约 41 秒：

| 指标 | 旧库 | 修复库 |
| --- | --- | --- |
| raw 接收频率 | 200.353 Hz | 200.331 Hz |
| raw stamp 年龄中位数 / p99 | 15.338 / 44.982 ms | 15.567 / 44.897 ms |
| canonical 接收频率 | 200.325 Hz | 200.191 Hz |
| canonical stamp 年龄中位数 / p99 | 17.433 / 46.936 ms | 17.600 / 47.076 ms |

未观察到明显性能退化。接收间隔 p99 两轮均约 45 ms，平均 200 Hz 包含突发到达；stamp 年龄包含传感器时间与消息链路，不等同于计算耗时。统计见 `baseline_idle_summary.json`、`fixed_ground_summary.json`。

#### 带桨验收

用户确认就位并授权一次任务后，实际升高约 0.5 m，飞行与降落平稳。TAKEOFF 为 ROS 1790877087.717248，HOVER 为 1790877096.625715；1790877097.491004 开始保护降落，1790877100.839056 确认落地。

TAKEOFF 至 ABORTED 窗口共 2629 条原始 odom，最大非对称为 3.2526065e-19，超限和非有限数均为 0，最小对称部分特征值为 4.5572685e-6；261 条 Adapter health 全部通过。退出原因仅为 PX4 估计器重置：heading reset counter 1→2，delta_heading=0.04087 rad（约 2.34°），其余记录的重置计数不变，退出时 EV 位置/高度融合仍通过。

按用户验收条件“实际带桨 Mission 不因协方差异常退出，允许其他原因失败”，协方差修复验收通过；任务最终仍为 MISSION FAILED，悬停约 0.87 秒。末条遥测为 armed=false、ON_GROUND，验收轮全部节点已停止，无自动重试，未写 PX4 参数或刷固件。

证据位于 `flight_acceptance.kbhjhR/`，包括 `acceptance_analysis.json`、`flight_trace.bag`、`mission.log`、`system.log`、`yaw.jsonl`。任务时间线来自实际 mission.log；bag 未收到 `/uav/mission/status`，不能把缺失话题当作已记录。该轮未下载新的 PX4 ULog，重置结论来自 Observer 实读计数和系统故障日志。

### 排查阶段：PX4 航向重置

用户随后自行运行一轮：ROS 1790878328.433852～1790878328.500528，PX4 local yaw 从 1.979759 跳到 1.200158 rad，约 44.7°。基础系统在 1790878328.925773 报告 heading_reset_counter=3、delta_heading=0.77951 rad；源、Adapter、canonical、EV 发布与融合均 PASS，唯一故障为 PX4 estimator reset。随后任务保护降落。证据为 Jetson `~/.ros/log/8ad0e338-bdc3-11f1-b202-f9058410b324/rosout.log` 和对应节点日志。

该轮退出由航向重置触发，不能据此认为协方差修复失效。日志中的估计航向跳变不等同于实际机体转动；当时重置的触发机制和历史 yaw 突转尚待 PX4 ULog 排查；后续 ULog 及参数验证见下文。对这轮的判断来自健康检查日志，没有完整原始协方差 bag 的逐条统计。

排查阶段曾使用 `yaw_diagnostics.py` 和 `/uav/px4/observer_snapshot` 生成诊断记录；它们已在后续生产代码整理中移除，旧 `yaw_diagnostics_file` launch 参数不再支持。已有 JSONL、旧话题 bag 和验证结果仍保留为历史证据，不能据此认为当前节点仍发布完整快照。当前采集使用 ROS bag 与 PX4 ULog，运行必需的 `/uav/px4/ev_status`、健康状态和简短重置告警保持有效。

此次整理只删除临时测试、精简注释和文档，静态检查删除项引用、诊断标记及补丁空白；未新增或运行测试，未构建、启动硬件或执行任务。`flight_logs/` 的原始记录及归档证据保留，构建摘要对应此前验证的版本。


## PX4 航向重置 ULog 排查（2026-10-07，修复验证进行中）

### 日志匹配与触发证据

指定下载日志 ID 348（726788 字节）和 349（725565 字节），两者均完整、无记录的 dropout，固件 hash 均为 `d6f12ad1c4f70ad3230afd7d86e971421e02fef4`。原生解锁/离地/重置/降落顺序、重置量和时长分别对应此前约 2.34° 与约 44.7° 的两轮任务，不依赖“最新日志”或 Jetson 日历时间判定。ID 347 的大小与已有协方差失败轮 ULog 一致，作为关联对照。

两轮 reset 分别在 PX4 boot time 4134.821584 / 5366.585259 秒，delta_heading 为 0.0408703 / 0.7795172 rad。重置前最近记录的磁融合成功时间分别为 4127.570777 / 5359.364396 秒；差约 7.25 / 7.22 秒，包含 EKF 延迟及日志采样差。磁力计 Y 轴 test_ratio 约 3.19 / 3.16（超过 1），创新被拒绝；EV position/height 仍融合，EV yaw 未融合，GNSS position/velocity 与 auxiliary global position 均未启用。重置附近 mag_aligned_in_flight 变为 true，随后由 mag heading 切换到 mag 3D。

匹配固件源码中 `reset_timeout_max=7000000 us`；磁融合超时且无 North/East 辅助时调用磁状态与航向重置。该固件 `isNorthEastAidingActive()` 仅包含 GNSS position、GNSS velocity、auxiliary global position，不包含 EV position。因此 EV 位置融合正常，并不能阻止此磁融合超时重置分支。两轮 ULog 与该分支条件和时序一致。尚未确定磁创新拒绝来自物理磁干扰、标定、初始航向/磁场估计还是其他输入问题，不能把它直接写成磁力计硬件故障。

本轮没有新增飞行。只读地面基础链 ready 持续约 52.42 秒，canonical yaw 变化范围 0.000480 rad，yaw 方差约 0.000404～0.000431，armed 始终 false。VIO canonical yaw 接近 0，PX4 ROS yaw 约 2.428 rad；VIO 使用启动时局部航向基准，不能把两者的常量偏差直接视为视觉错误，启用 EV yaw 时需在地面完成新航向参考对齐。

### 下一项修改候选与授权边界

实读当前 `EKF2_EV_CTRL=3`、`EKF2_MAG_TYPE=0`、`EKF2_HGT_REF=1`、`EKF2_EV_NOISE_MD=0`。拟单项将 `EKF2_EV_CTRL` 从 3 改为 11，保留位置/高度融合并启用 bit 3 的 EV yaw；其余参数和重置保护不变，回滚值为 3。先取得明确参数授权，再以未解锁地面数据验证 EV yaw 融合、地面对齐、稳定性与保护行为；通过后另行取得当轮带桨授权。该候选已按用户授权实施，地面结果见下节；带桨验证仍待当轮授权。

源码依据为 PX4 官方上述 commit 的 `mag_control.cpp`、`common.h`、`estimator_interface.cpp` 和 `params_external_vision.yaml`；本地 firmware 源码 HEAD 不同，未用其版本替代实际固件。证据目录：`flight_logs/yaw_reset.GGa7lz/`，含两份 `.ulg`、下载记录、`reset_comparison.json`、`ground_and_parameter_baseline.json` 和地面 JSONL。该轮未写 PX4 参数、修改保护或请求 ARM。


### 授权启用 EV yaw 后的地面验证

用户明确授权参数修改与地面验证后，先确认 connected=true、armed=false，将 `EKF2_EV_CTRL` 从 3 改为 11，ParamSet 成功且 ParamGet 读回为 11。`EKF2_MAG_TYPE=0`、`EKF2_HGT_REF=1`、`EKF2_EV_NOISE_MD=0` 保持原值；回滚值为 `EKF2_EV_CTRL=3`。参数仍保留 11，不自动回滚。

先观察视觉航向地面对齐，再启用 Observer：有效观察 61.84 秒，EV yaw/position/height 融合均启用，reject_yaw=false、cs_ev_yaw_fault=false，heading reset counter 保持 5，PX4 与 canonical yaw 最大差 0.002124 rad（约 0.122°），系统 ready/arm_ready 持续通过。随后完全停止该轮节点，用正常 `uav_system.launch state_source:=openvins` 启动方式复查：就绪后观察 60.94 秒，609 条诊断采样均 EV yaw active，重置计数保持 7，无就绪丢失，最大 yaw 差 0.000746 rad（约 0.043°）。地面对齐阶段发生的重置与稳定观察期区分，不将绝对计数增长当成空中故障；正常启动未触发重置故障锁存。

两轮 armed 始终 false，没有启动 Mission。第一轮 bag 中 18330 条 raw 和 8859 条 canonical 的 pose/twist 协方差最大非对称为 1.0842e-18，非有限数为 0。启动初期有 waiting for odometry/stale 报告，不能把它们计为稳定期拒收；未出现协方差超限。停止尾部的 Observer listener timeout 与遥测过期不计入稳定观察窗口。

这只证明本机地面对齐、EV yaw 融合、就绪与稳定性通过，尚未验证带桨起飞时不再出现重置或实际转向；最终完整任务验收仍未完成。现有重置即保护降落逻辑未修改，未新增生产代码或关闭检查；所有本轮节点与记录器已停止。

证据目录：`flight_logs/yaw_reset.GGa7lz/ev_yaw_ground.GrRan9/`，含 `parameter_change.json`、`ground_alignment_summary.json`、`standard_startup_summary.json`、`ground_covariance_summary.json`、两轮 JSONL/启动日志和 `ground_trace.bag`。参数记录保留原值、新值与读回结果。


### EV yaw 带桨任务完成，但发现实际高度验收缺口

用户确认就位并明确授权一次带桨任务后，正式配置仍为 height=0.6 m、hover_seconds=15。TAKEOFF 为 ROS 1790883383.765636，HOVER 为 1790883393.139012，WAIT_LAND_MODE 为 1790883408.171689，DONE 为 1790883412.748101；悬停阶段持续 15.033 秒，日志为 MISSION SUCCESSFUL。落地与解除武装均确认，无自动重试。

本轮 bag 的 29 次 Observer 快照均 EV yaw active，heading reset counter 始终为 9，系统就绪未丢失、Adapter 无 unhealthy；5773 条任务窗口 raw 协方差最大非对称 7.59e-19、无非有限元素。指定下载 ID 350（1196879 字节）并匹配本轮原生任务事件，ULog 时长 30.805 秒，无记录的 dropout，固件 hash 与前两轮相同。原生 heading reset counter 9、z reset counter 1 均未变。该轮没有复现先前磁融合超时导致的 yaw reset；它不证明所有后续飞行都不会重置。

用户飞行中反馈“感觉有 1 m 多”。按起飞时刻基准比较，任务目标增量为 0.6 m，PX4 ROS odom 最大增量 0.6184 m，canonical VIO 最大增量 1.2024 m，raw VIO 为 1.2056 m；因此不能把任务日志 SUCCESSFUL 当作真实 0.6 m 高度验收通过。用户反馈为目测，尚无独立尺量；VIO 的米制尺度也未在本轮独立验证。

原生 ULog 确认 `EKF2_EV_CTRL=11`、`EKF2_HGT_REF=1`、baro 与 EV height 同时融合且未记录高度创新拒绝。EV 高度偏置从 -5.01056 m 变为 -5.75887 m，变化范围 0.74831 m；EV height aid observation 是经过偏置修正的量，不能当作原始视觉高度。匹配固件参数定义中 HGT_REF 的 1 为 GPS、3 为 Vision，且标记 reboot_required=true；非视觉参考路径会初始化并估计 EV 高度偏置。这些证据指向高度融合/偏置估计，不能简单归因于把 height 配成 1 m 或重复增加了固定坐标偏移。

下一项建议单因素将 `EKF2_HGT_REF` 从 1 改为 3，保持 EV_CTRL=11、气压计配置和保护逻辑不变，回滚值为 1。须先取得参数修改及飞控重启授权，重启后只做地面验证：确认 PX4 与 VIO 的相对高度一致、偏置行为、就绪与 yaw 融合；后续带桨高度验收需独立地面高度标尺和新的当轮授权。此建议尚未实施，不能宣称高度问题已修复。

证据目录：`flight_logs/yaw_reset.GGa7lz/ev_yaw_flight.OF8N8N/`，含 `flight_analysis.json`、`ulog_analysis.json`、`px4_log_350.ulg`、ROS bag/JSONL 与实际任务日志。默认 ULog 未记录 vehicle_visual_odometry 或独立 EV yaw aid topic，原始视觉轨迹采用 ROS bag，不伪造缺失记录。本轮全部后台节点与记录器均已停止；实际高度 0.6 m 的最终验收仍未完成。


## EV_CTRL=11、HGT_REF=3 两轮带桨验证（2026-10-07）

用户授权两轮实机 Mission；确认飞控未解锁后将 `EKF2_HGT_REF` 从 1 改为 3，保留 `EKF2_EV_CTRL=11`，两项均读回确认。飞控接受 reboot 请求，重启后参数仍为 11/3，native 时间回到约 96 秒。地面就绪观察约 55.73 秒，PX4 与 canonical 高度最大差 0.00246 m，armed 始终 false。每轮均确认就位和就绪，只启动一次任务；起飞目标仍为相对 0.6 m、悬停 15 秒。

| 项目 | 第一轮 | 第二轮 |
| --- | --- | --- |
| Mission 结果 | SUCCESSFUL、DONE、已落地并解除武装 | SUCCESSFUL、DONE、已落地并解除武装 |
| 悬停时长 | 15.033 s | 15.034 s |
| PX4 最大相对高度 | 0.652 m | 0.624 m |
| canonical VIO 最大相对高度 | 0.686 m | 0.645 m |
| 任务窗口 heading reset counter | 4，未变化 | 10，未变化 |
| 就绪丢失 / Adapter unhealthy | 0 / 0 | 0 / 0 |
| raw 最大协方差非对称 | 2.85e-19 | 3.52e-19 |

上述高度为估计轨迹峰值，非独立尺量；两路峰值不必发生在同一瞬间。用户确认第一轮实际高度很接近 0.6 m、飞行平稳、轻微漂移不持续、降落稍快；第二轮反馈“很正确”。按用户要求保留当前参数，未调整控制增益、降落速度或任何保护逻辑；未启动第三轮。

第一轮 ULog ID 351（1122436 字节）完整下载，固件 hash 仍为 d6f12ad1c4f70ad3230afd7d86e971421e02fef4，原生参数确认 11/3；heading reset counter 4 与 z reset counter 3 均不变，EV yaw/height 标志均启用，无 yaw 创新拒绝。该日志有 1 个 dropout，不能宣称原生采样全程无缺口；日志未包含 estimator_ev_pos_bias，不能据缺失话题伪造“偏置为零”的实测。第二轮 ULog ID 352 应为 1170846 字节，下载到 590490 字节时基础链的 300 秒有界运行结束，下载失败，仅保留 `.partial`；它不用于第二轮完整原生日志结论。第二轮结果来自已完成的任务日志、ROS bag、JSONL 和用户反馈。用户要求收尾后，没有重新启动下载或硬件。

第一轮准备会话曾因前一个 ROS master 退出而中断，尚未启动 Mission；保留 preparation_failed 文件后重新建立基础链，不计作额外飞行。第二轮使用独立 master 11349，两个测试记录分目录保存。两轮均未复现此前协方差拒收、空中航向重置或约一倍高度差异；这两轮实测不代表所有工况与视觉失效行为均已验证。

证据目录：`flight_logs/ev_height_tests.L4TGdP/`，含参数修改记录、ground/summary.json、round1/round2 的完整 ROS bag、JSONL、任务/系统日志和 flight_analysis.json；第一轮另有完整 px4_log_351.ulg/ulog_analysis.json，第二轮保留下载失败记录。所有本轮后台节点与记录器已确认停止，PX4 参数维持 `EKF2_EV_CTRL=11`、`EKF2_HGT_REF=3`。


## 专项诊断清理与软件验证（2026-10-07）

在两轮起降验证后，按用户选择删除专项 yaw JSONL 记录器、Mission 的额外 yaw 对照日志，以及 `/uav/px4/observer_snapshot` 完整诊断话题、逐项查询时间记录和完整状态 DEBUG 打印。同步删除 launch 的 `yaw_diagnostics_file` 参数、节点和 CMake 安装项；现有受保护的 catkin 旧包装清理名单增加该节点，确认 devel 包装入口已移除。该参数和话题是本次明确移除的诊断接口，旧启动命令需去掉该参数。

生产逻辑继续保留 PX4 EV Observer 的五项只读查询、单 EKF 参数下载等待、时间/融合有效性判定、重置计数与简短告警、EvStatus 输出及健康/任务状态日志。初始化和协方差状态快照修复、任务流程、Backend、watchdog、空中禁上锁等运行保护未修改；PX4 参数及全部生产 YAML 未修改。`test/` 通用单元测试、mock 数据源和软件等待验证入口逐文件与基线核对一致；历史 JSONL、ROS bag、ULog 与第三方目录保留。

运行统一 `run_checks.sh`：125 项测试，记录 24 处失败（包含子测试），无导入或执行错误。另将当前提交 648d0ce 导出到临时目录，用隔离的 Python 导入路径运行同一套测试，仍为 125 项、24 处失败；失败用例名称与断言消息均一致。因此本次清理没有新增这些失败，但不能将软件检查报告为全绿。现有失败涉及任务时序和姿态推力等断言，包括测试预期 0.1 而当前任务输出 0.25 的情况；这些既有测试/配置适配问题留作单独维护，未通过更改生产参数或删除用例掩盖。

`catkin build uav_system --no-deps --force-cmake --no-status -j2 -p1` 单包构建成功（约 6.2 秒），其他包未重建。删除源码、生成包装入口、launch 与安装引用检查通过；飞书《五、PX4+OpenVINS》当前相关目录已折叠，全文未发现专项记录器或完整快照引用，因此同步核查无需重新改写。当前推荐记录方式为 ROS bag 加匹配轮次的 PX4 ULog，示例见 ARCHITECTURE.md 的“生产日志与验证记录”。

验证记录：Jetson `/tmp/uav-diagnostic-cleanup-e41nq9t4/` 中的 checks.log、checks_isolated.log、baseline_checks_isolated.log、test_comparison.json、build.log、build_final.log。最终单包重建成功，并确认 devel、生成 installspace 和 atomic_configure 中均无已删除节点入口；仅清理了该节点的构建缓存。临时文件可能随系统清理失效。本次只进行了代码/文档整理、软件测试和单包构建，没有启动相机、MAVROS、Mission、ARM 或新一轮实机测试。


## 通用测试与实机参数解耦（2026-10-08）

专项诊断清理后发现的 24 处测试失败（含子测试）已定位为测试输入与断言不一致：18 处起飞流程记录仍假设 0.5 m、0.15 m/s、较短悬停及 20 秒起飞超时，而 helper 实际读取已调为 0.6 m、0.2 m/s、15 秒和 30 秒的生产 YAML；另 6 处调试架测试使用 0.10 推力、3 秒升推力和较短保持的断言，却加载了 0.25 推力、1.5 秒升推力、100 秒保持的生产配置。它们不是单包构建失败，也不否定已完成的实机任务。

新增 `test/fixtures/` 中三份固定配置：公共 Executor、takeoff_hover_land、rig_attitude_hold。行为测试通过测试 helper 显式传入这些 YAML，仍使用真实生产任务工厂与加载器；移除原 helper 无效的 config 参数。状态机/运行器/调试架测试不再因实机调参改变测试场景。原有测试方法和断言逐方法 AST 核对保持一致，没有删除失败用例或放宽断言。

新增两个回归用例：行为测试不得读取生产配置且公共测试配置每次独立读取；三种实际任务的当前生产配置能通过真实加载器验证并产生 TaskUpdate，不固定其可调数值。测试配置不安装为实机配置，不用于 ROS Mission 运行。生产源码、全部 YAML、launch 和 CMake 与本次修改前的内容哈希核对一致。

运行统一 `run_checks.sh`，共 127 项测试全部通过，无失败或错误，Git 补丁空白检查通过。记录为 Jetson `/tmp/uav-test-fixture-fix-hr0h38a0/checks_final.log`、production_manifest.json、result.json；临时记录可能随清理失效。此次只修改测试配置/辅助函数、测试加载入口与文档，未启动相机、MAVROS、Mission 或修改飞控参数。无需因测试修正改变已验证的实机配置；此前清理阶段“125 项、24 处既有失败”为历史结果，已由本节的软件验证关闭。
---

## ROS 2 Humble 迁移与地面验证（2026-12）

已验证的 ROS 1 Noetic 基线已冻结在 Git Tag `ros1-noetic-verified`。当前 `main` 分支已整体迁移为 ROS 2 Humble（`colcon` + MAVROS2 2.17.0），并将工作区扁平化为 `uav_system/`、`perception/open_vins/`（Git submodule，指向 `https://github.com/liuhestu/openvins_uav` 提交 `f4f1974`）、`perception/nokov/`（独立 `ament_python` 包 `nokov_odometry`），以及 `.gitignore` 完全排除的 `third_party/`。

### Jetson 开发与硬件运行环境

- 主机直连开发：有线网口 `eno1` 固定 `10.1.1.51/24`，主机名 `jetson-uav`（SSH 直接在 `/home/jetson/uav_odom_px4` 开发，不再使用 SSHFS 或 `jetson-uav-odom`）。
- 系统侧 USB/串口稳定性加固：已禁用并停止 `ModemManager`；新增 `/etc/udev/rules.d/99-px4-pixhawk.rules`，为 Pixhawk (`26ac:*`)、VIA USB Hub (`2109:2822`, `2109:0822`) 与 RealSense D435i (`8086:0b3a`) 关闭 USB autosuspend (`power/control="on"`) 并标记 `ID_MM_DEVICE_IGNORE="1"`。
- Pixhawk 4 microSD 卡排障：此前插入 USB 约 3 秒即断连的根因为卡内残留 2022 年 Simulink `/etc/rc.txt`（覆盖 PX4 启动脚本并设置 `set USE_IO no`）。重新格式化为 FAT32 后，`/dev/serial/by-id/usb-3D_Robotics_PX4_FMU_v5.x_0-if00`（`26ac:0032`）持续稳定枚举。
- ROS 2 依赖：已安装 `ros-humble-mavros` (2.17.0)、`ros-humble-mavros-extras`、`ros-humble-mavros-msgs`、`ros-humble-libmavconn`、`python3-colcon-common-extensions`。
- D435i IMU 运行库：JetPack 6 系统源 `ros-humble-librealsense2` 默认 HID 后端无 IMU；启动 `openvins` 前需导出 RSUSB 兼容库：
  ```bash
  source /opt/ros/humble/setup.bash
  source /home/jetson/uav_odom_px4/install/setup.bash
  export LD_LIBRARY_PATH="/home/jetson/px4_openvins_exp/rsusb_install/lib:${LD_LIBRARY_PATH:-}"
  ```
  `uav_system/config/state_sources/openvins.yaml` 已显式传递 `serial_no: ""` 避免默认绑定旧相机序列号。

### ROS 2 构建与软件验证

- `./scripts/build.sh`：7/7 包构建通过（`ov_core`、`ov_data`、`ov_eval`、`ov_init`、`ov_msckf`、`nokov_odometry`、`uav_system`）。
- `bash uav_system/scripts/run_checks.sh`：138/138 单元测试通过（含新增 MAVLink v2 `SERIAL_CONTROL` 编解码与 `nokov_odometry` 坐标变换/超时测试），`git diff --check` 通过。
- 隔离 ROS 2 mock 全链路检查（`ROS_DOMAIN_ID=98`，`state_source:=mock`，`start_mission_executor:=true`）：各节点通信正常，`ready/arm_ready=false`、`backend_output_enabled=false`，Mission 保持 `WAIT_SYSTEM`。

### 授权 PX4 参数更新与实机地面全绿验证

在确认飞控未接电机、`connected=true`、`armed=false` 且获得明确授权后，写入并重启验证持久化的 PX4 参数：
- `EKF2_MULTI_IMU`: `2 -> 0`（单 EKF 实例）
- `SENS_IMU_MODE`: `0 -> 1`
- `SENS_MAG_MODE`: `1`（保持）
- `EKF2_EV_CTRL`: `0 -> 11`（启用 EV position / height / yaw 融合）
- `EKF2_HGT_REF`: `1 -> 3`（EV 高度参考）

针对 MAVROS2 2.17.0 实机联调修复了两处运行时问题：
1. `px4_ev_observer.py`：`mavros_router` 对 MAVLink v1 `SERIAL_CONTROL` 仅转发首包并静默丢弃后续包，已切换为 MAVLink v2 (`MAVLINK_V20`, `target_system=1, target_component=1`, zero-trimmed) 并将 `/uas1/mavlink_source` QoS 深度提升至 200。
2. `px4_ev_observer.py` 与 `flight_supervisor_node.py`：修复 `rclpy` 禁止同一源码行动态切换 logger severity 的限制。

实机地面验证（D435i `335222075432` + OpenVINS + `state_adapter` + `control_backend` + MAVROS2 + Pixhawk 4 FMU v5.x / PX4 1.17.0，`start_mission_executor:=false`，全程未解锁）：
- 首次全绿时间 `27.61 s`，持续稳定保持 `15.00 s`（总计 `42.61 s`），`ready_ticks=294`、`ready_drops=0`。
- 数据链计数：`raw=3185`、`canon=3185`（零丢包/零协方差拒收）、`ev_out=456`、`ev_sent=True`。
- PX4 融合观测：`ev.received=True`、`ev.fused=True`、`ev.reset_valid=True`（`single EKF instance 0: EV position/height fusion observed`）。
- 系统门控：`ready=True`、`arm_ready=True`、`reasons=[]`、`armed=False`、`mode=AUTO.LOITER`、`EXT_LANDED=1`（`ON_GROUND`），退出后无残留进程。

### 授权无桨/无电机全链路闭环验证（`propellerless_motor_check`）

在确认飞控未接电机/无桨并获得当轮明确授权后，按双终端架构先后启动 `uav_system.launch.py state_source:=openvins fcu_url:=/dev/ttyACM0:57600 start_mission_executor:=false` 与 `mission_executor.launch.py mission_source:=propellerless_motor_check`，完整通过 Mission Executor → OFFBOARD → ARM → LINK_TEST → AUTO.LAND → DISARM 闭环：

- `45.98 s`：基础链就绪（`ready=True`、`arm_ready=True`、`reasons=[]`），启动 Mission Executor。
- `48.73 s -> 50.37 s`：`WAIT_SYSTEM` 确认鲜活 `ON_GROUND` 与本地位姿并开始 2.0 s 稳定等待。
- `52.39 s`：进入 `PRESTREAM`（连续 2.5 s 预发送地面保持目标）。
- `54.93 s -> 55.34 s`：进入 `WAIT_OFFBOARD`，Backend 转发 `SetMode(OFFBOARD)`，PX4 实际进入 `OFFBOARD`（`connected=True, armed=False, mode=OFFBOARD`）。
- `55.40 s -> 56.34 s`：进入 `WAIT_ARM`，Backend 转发 `CommandBool(True)`（`MAVROS success=True result=0`），PX4 实际解锁（`armed=True, mode=OFFBOARD, system_status=4`）。
- `56.39 s -> 66.42 s`：执行 `LINK_TEST` 满 `10.0 s`（对应 `duration_seconds: 10.0`），全程无就绪丢失或异常重置。
- `66.42 s -> 67.35 s`：进入 `WAIT_LAND_MODE`，请求 `AUTO.LAND`，PX4 切换至 `AUTO.LAND` 并在地面自动上锁（`armed=False`）。
- `67.36 s`：任务状态进入 `DONE` 并输出 `MISSION SUCCESSFUL`；停止后确认无残留进程。

### 当前未验证边界

- ROS 2 Humble 环境下尚未执行带桨/带电机起飞（如 `takeoff_hover_land`）或调试架姿态保持（`rig_attitude_hold`）；后续仍需按安全流程逐项取得当轮授权后验证。
- `nokov_odometry` 已完成包结构、ARM64 `nokovpy-3.0.1` 导入及单元测试，尚未在动捕局域网（`10.1.1.198`，刚体 `imu1`）上实测在线推流与遮挡恢复；`uav_system/config/state_sources/nokov.yaml` 保持 `extrinsic.calibrated: false` 与 `world_alignment.verified: false`。
---

## ROS 2 Humble 极简架构重构与实机验证（2026-12）

在保留已验证完整版于 Git Tag `ros2-humble-full-verified`（`ba18ff9`）的基础上，将 `uav_system` 精简为纯 Python（`ament_python`）、0 自定义 `.msg`、2 个运行时节点（`odom_bridge` + `mission_executor`）的位置环架构；移除 `flight_supervisor`、`px4_ev_observer`、`control_backend`、`state_source_manager`、`rig_attitude_hold` 及 `prepare_px4.py`，底层健康检查、融合门控与失控保护全部交由 PX4 原生负责。

### 构建、单测与模拟验证

- `./scripts/build.sh --packages-select uav_system`：`ament_python` 构建通过（~2 s）。
- `bash uav_system/scripts/run_checks.sh`：16/16 核心单元测试通过（外参/杆臂/协方差 PSD、`MissionRunner` 状态机与人工接管/断连不重解锁保护、`nokov_odometry`、YAML/launch/布局检查）。
- 隔离 ROS 2 mock 验证（`ROS_DOMAIN_ID=91`，`uav_system.launch.py state_source:=mock`）：`/uav/odom` 正常输出（`frame_id=odom, child_frame_id=base_link`），且 `mock` 源不向 `/mavros/odometry/out` 发布。

### 实机双终端同时启动闭环验证（`propellerless_motor_check`）

在未接电机/无桨的 Pixhawk 4 上同时拉起终端 1（`ros2 launch uav_system uav_system.launch.py state_source:=openvins`）与终端 2（`ros2 launch uav_system mission_executor.launch.py mission_source:=propellerless_motor_check`）：
- `1.13 s`：已连飞控，自动等待 PX4 原生 `EstimatorStatus` 本地位置有效。
- `19.07 s`：OpenVINS 初始化并经 `odom_bridge` 注入 PX4 EKF2 生效，进入地面稳定确认。
- `20.59 s`：进入 `PRESTREAM`（2.0 s 预发位置保持目标）。
- `22.60 s -> 22.64 s`：`SetMode(OFFBOARD)` 成功；PX4 进入 `MAV_STATE_STANDBY (3)` 后发送 `ARM`（`success=True result=0`）。
- `23.10 s -> 33.13 s`：`armed=True, mode=OFFBOARD`，执行 `LINK_TEST` 满 `10.0 s`。
- `33.13 s -> 34.10 s`：发送 `SetMode(AUTO.LAND)`，PX4 自动上锁（`armed=False`），任务进入 `DONE` 并输出 `MISSION SUCCESSFUL`；退出后零残留进程。
### 近期系统修改思路与关键排障复盘

1. **为什么整库迁移至 ROS 2 Humble 并扁平化目录**
   - Jetson JetPack 6 官方原生仅支持 ROS 2 Humble，先前 ROS 1 Noetic 为本机源码编译，不利于迁移到其他 Jetson；先在 `9f811f4` 打 Tag `ros1-noetic-verified` 冻结基线，再将主分支整体切换为 ROS 2 Humble + MAVROS2。
   - 取消二级 `src/`，扁平为 `uav_system/`、`perception/{open_vins,nokov}/`、`third_party/`；将大体积第三方 SDK 与 PX4 固件源码彻底移出 Git（`.gitignore` 排除 `third_party/`），并将带实机补丁的 OpenVINS 独立为子模块 `liuhestu/openvins_uav`，降低主仓体积与维护成本。

2. **为什么将 `nokov` 独立为 `perception/nokov` (`nokov_odometry`) 并精简配置**
   - 厂商 wheel `nokovpy-3.0.1` 占用顶层 Python 模块名 `nokov`，因此 ROS 2 包命名为 `nokov_odometry` 避免遮蔽。
   - 动捕节点只负责读取 Seeker 刚体、转换 `mm -> m` 及发布标准 `body` 速度；外参 `T_SB` 与世界对齐 `T_AW` 统一收口到 `odom_bridge`，避免两端重复配置和变换冲突。

3. **为什么把 6 节点重型架构精简为 2 节点纯 Python 位置环架构（核心设计边界）**
   - **职责划分**：底层飞控控制、EKF2 融合检查、解锁预检（`HealthAndArmingChecks`）、失控保护（Failsafe）和落地自动上锁全部交给 **PX4 原生**负责；机载端只做 PX4 管不了的两件事：
     1. `perception/` + `odom_bridge`：负责 VIO/动捕外参 `T_SB`、世界对齐 `T_AW`、杆臂速度与 NaN/跳变过滤，直发 `/mavros/odometry/out`；
     2. `mission_executor`：直连 MAVROS2 位置环与模式/解锁服务执行具体任务。
   - **砍掉的冗余与取舍**：移除 `flight_supervisor`、`px4_ev_observer`（原 ~587 行 + 3 个自定义 `.msg`）、`control_backend`（原 ~314 行中间代理）、`state_source_manager`（原 ~226 行子进程封装）、`rig_attitude_hold`（固定平移调试架姿态环，与位置环定位测试目标不同）和 `prepare_px4.py`；完整版保留在 Tag `ros2-humble-full-verified` 随时可查。后续若遇 EKF2 拒融，改用 QGC 或 `mavlink_shell.py` 查原生 uORB，不再常驻 NSH 文本轮询。
   - **保留的最小安全底线**：`odom_bridge` 保留 `calibrated`/`verified` 与 `simulated` 门控（未标定或 `mock` 绝不注入 `/mavros/odometry/out`）；`mission_executor` 保留人工接管、断连或运行中意外上锁即锁存 `ABORTED` 且绝不自动重解锁。

4. **双终端与配置驱动扩展思路（`fdbab00`）**
   - 固定双终端入口：`uav_system.launch.py state_source:=<name>` 与 `mission_executor.launch.py mission_source:=<name>`，必要参数集中在 `config/state_sources/` 与 `config/mission/`。
   - `uav_system.launch.py` 采用完全配置驱动（读取 YAML 的 `source.launch` 或 `source.node`），以后在 `perception/` 新增任意 VIO/动捕仓库，只需新增一份 `config/state_sources/<name>.yaml`，无需修改 Python 代码。

5. **OpenVINS ROS 2 完整对齐思路（`cb61276`）**
   - 实查确认 OpenVINS C++ 核心与此前 4 项修复（`StartupImuBuffer`、静止 ZUPT 发布、协方差快照、`realsense` 参数）均已覆盖 ROS 2 路径，但上游 ROS 2 launch 与 `ov_eval` 较简陋。
   - 参考 `ltvio` 移植了 `ov_eval` 的 `pose_to_file` 与 `live_align_trajectory` ROS 2 节点，补齐 `subscribe.launch.py`（`dobag`/`dosave`/`dotime`/`dolivetraj`/RViz remap/`ParameterValue` 类型约束）与 ROS 2 QoS 格式的 `display_ros2.rviz`，并为 `subscribe_realsense.launch.py` 增加 `start_camera`、`config`/`config_path` 及默认空 `serial_no`。

6. **实机联调关键排障记录（避免重复踩坑）**
   - **Pixhawk 4 插 USB 约 3 秒断开**：先排查并加固 Jetson 软件侧（停用 `ModemManager` + `udev` 禁休眠），随后通过拔卡对照定位真正根因是 microSD 卡内残留 2022 年 Simulink `/etc/rc.txt`（覆盖 `rcS` 并设 `USE_IO no`）；格式化为 FAT32 后彻底恢复。后续硬件分工定为：桌面调试用 USB，正式上机用 TELEM2（USB-TTL）+ POWER1 独立供电。
   - **ROS 2 `px4.launch` 命名空间污染**：`mavros/launch/px4.launch` 内部执行 `<push-ros-namespace namespace="mavros"/>` 且无外层分组；在 `uav_system.launch.py` 中直接同级 include 会把相机和 OpenVINS 推到 `/mavros/...` 下。必须用 `GroupAction(scoped=True)` 隔离每个 `IncludeLaunchDescription`。
   - **双终端同时启动抢发 `ARM` 被拒（`result=1`）**：室内无 GPS 时，PX4 仅在切入 `OFFBOARD` 并完成 1 Hz 预检后才将 `system_status` 置为 `MAV_STATE_STANDBY (3)`；同时 MAVROS 启动下载 867 个参数期间会有约 2 s 遥测突发间隔。因此在 `mission_executor` 中等待 PX4 原生 `EstimatorStatus` 位置有效 + `system_status == 3` 后再发 `ARM`，并将遥测容忍窗口设为 `4.0 s`，双终端同时启动即可 34 s 内稳定闭环。

### 补充：近期实机联调踩坑与优化验收（2026-12）

1. **RealSense D435i 驱动与环境变量坑**
   - 上游 `rs_launch.py` 会静默丢弃 `depth_module.emitter_enabled`、`auto_exposure_limit*`、`global_time_enabled` → 已改为直接启动 `realsense2_camera_node`；
   - `source /opt/ros/humble/setup.bash` 会覆盖 `LD_LIBRARY_PATH`，导致加载不到 RSUSB 版 `librealsense2.so.2.58`（无 IMU 流）→ 已在 `subscribe_realsense.launch.py` 与 `record_flight.launch.py` 内通过 `additional_env` 自动前置注入 `RSUSB_LIB_DIR`；
   - 增加 `realsense2_camera_node` 在线检测，后台已运行时 OpenVINS 自动跳过复用。

2. **Linux 15 字符进程名（`comm`）截断坑**
   - `realsense2_camera_node`（→ `realsense2_came`）与 `run_subscribe_msckf`（→ `run_subscribe_m`）会被内核 `comm` 截断导致查重误判；现改为扫描 `/proc/<pid>/cmdline` 进行精确匹配。

3. **性能瘦身与独立分包录制**
   - `uav_system.launch.py` 改为直启精简 `mavros_node`（8 插件白名单：`sys_status` / `sys_time` / `command` / `local_position` / `imu` / `odometry` / `setpoint_position` / `rc_io`），CPU `93.8% → 16.8%`，内存 `196 MB → 74 MB`；
   - `odom_bridge.py` 增加前置限频 `OdomGate` 与防死锁跳变门控（1.0 s 过期重锚），CPU `44.3% → 4.0%`；
   - 新增独立录制入口 `record_flight.launch.py`（`mode:=auto` 自动识别 `dataset`/`flight`，`2 GiB` 切分 `.db3`，`15 s` 刷盘超时保护）。

4. **NOKOV 动捕网络冲突与越界哨兵值**
   - 有线网原 `10.1.1.x` 与动捕 WiFi 冲突 → 有线迁移至 `10.10.50.50/51`（`never-default yes`），WiFi 固定 `10.1.1.51/24`（关省电）直连 Seeker `10.1.1.198`（`100.0 Hz`）；
   - 刚体遮挡/出视野时 SDK 输出 `9999999.0 mm` 哨兵坐标与非法四元数 → 已在 `nokov_odometry_node.py` 增加坐标哨兵拦截、四元数范数 `[0.5, 1.5]` 校验、冻结帧检测与启动重试；刚体名对齐 `uav_jetson`。

5. **TELEM2 双电池上电倒灌**
   - TELEM2（USB-TTL 仅接 TX/RX/GND）在**先开 Jetson 再开 PX4** 时可能微弱倒灌飞控，导致偶发未正常冷启动；确立“先 PX4 后 Jetson”上电顺序，并新增仅上锁生效的软重启脚本 `uav_system/script/reboot_px4.py --wait`（实机已验证）。

6. **PX4 1.17 安全参数持久化与 TELEM2 一键链路验收**
   - 飞控已写入并经重启复读确认：`CBRK_FLIGHTTERM=0`、`FD_ACT_EN=1`、`FD_FAIL_R=80`、`FD_FAIL_P=80`、`FD_FAIL_R_TTRI=1.0`、`FD_FAIL_P_TTRI=1.0`、`COM_RC_OVERRIDE=0`、`COM_OBL_RC_ACT=4`、`NAV_RCL_ACT=3`、`COM_DISARM_LAND=2.0`、`MPC_LAND_SPEED=0.45`；
   - `uav_system/script/check_data_chain.py`（默认 `--source openvins`，可选 `--source nokov`）实机通过（TELEM2 + D435i）：`12 正常 | 1 需检查 (rc/in 0.0 Hz) | 0 异常`，OpenVINS 初始化耗时 `12.27 s`，`att/vh/ph/vv=1/1/1/1`，退出零残留。

7. **ROS 2 扁平包构建坑**
   - `uav_system` 采用扁平 `package_dir={"uav_system": "."}` 结构，不支持 `colcon build --symlink-install`，构建必须使用普通 `./build.sh`。

---

## Jetson、D435i 与 PX4 1.17 地面联调复查（2026-12-31 至 2027-01-01）

时间按 Jetson 本机日志记录。开发机通过 SSH 访问 `jetson-uav`，Jetson 通过 CP2102（`/dev/ttyUSB0:921600`）连接 PX4 的 TELEM2。以下记录涵盖前期交接、修复前复现和修复后验收。飞控与电调断电后，后续测试使用独立供电的 Jetson、D435i 和隔离的 ROS 2 域。

**当前验证范围**　主仓库与 OpenVINS 子模块已构建，26 项离线测试通过。真实相机重复启动、录包及两种时钟回放均通过。卸桨手动解锁闭环有前期成功日志；新增接管保护只完成离线和模拟验证。动力系统的 6S 兼容性和持续提示音来源仍待核实。

### 1. 前期故障与恢复记录

| 现象 | 定位依据 | 处理与结果 |
|---|---|---|
| OpenVINS 首次出流需 17–28 s，偶发超过 30 s | 前期抓到 RSUSB 开启 `global_time_enabled` 后，双目首帧超前 9–18 s，次帧恢复到约 +0.011 s。首帧写入 `camera_last_timestamp[0]` 后，频率限制连续丢弃正常帧。并开 848×480@30 Hz RGB 时还观察到左目掉帧。 | 增加未来帧过滤，VIO 默认 `enable_color=false`，自检仅在有彩色流时统计 RGB。交接记录中两轮 `check_data_chain.py` 为 9.65 s、9.42 s，均 12/12 通过。此时尚未默认重置相机。 |
| `WAIT_ARM` 拨 SWA 被拒 | 交接解码的 `EVENT 12420351` 对应 `Commander.cpp` 的 “switch to manual mode first”。原流程先切 OFFBOARD，PX4 1.17 拒绝此时通过 RC 开关解锁。 | 手动路径在 STABILIZED 等待解锁，确认 `armed=True` 后申请 OFFBOARD。显式自动解锁路径仍先确认 OFFBOARD。 |
| 6S 电池实测约 23.5 V，飞控显示约 43.0 V | 交接记录显示 QGC 重置后 `BAT1_V_DIV` 回到 18.1。MAVROS 日志中 `EVENT 15602498` 的故障原因字段对应电池过压。 | 前期将分压系数校准到 9.8776，重启后读到 23.53 V、`faults=0`、`system_status=3`。本轮经 TELEM2 只读复核。 |
| ROS 环境切换后找不到工作区 | `ros 2` 调用 `_uav_select_ros 2` 清理环境，原先只恢复了 `yahboom_ws`。 | 已核对 `~/.bashrc` 在该分支按顺序加载 Humble、`yahboom_ws` 和 `uav_odom_px4/install/setup.bash`。 |
| TELEM2 无有效心跳 | 前期发现一块 USB-TTL 的 3.3 V 与 GND 短路发热，换件后还遇到三孔插头反插。复查时另一轮采样在 57600 至 921600 五档速率均只见 `07 1c fe` 重复字节，MAVLink 校验失败。 | 前期更换故障转接器、纠正接线并重插 USB。后续在 921600 收到 PX4 系统 1、组件 1 的有效心跳并完成参数回读。 |
| ROS 节点启动卡住、重复占用设备 | 交接记录发现多套残留进程及 Fast DDS 共享内存锁。 | 前期清理残留进程和失效锁后恢复。本轮按测试进程组检查退出情况。 |
| QGC 重置后 TELEM2、模式槽等配置丢失 | 前期曾读到 `MAV_1_CONFIG=0`，室内磁干扰也曾影响预检。 | 前期恢复串口、模式槽及室内磁力计配置。当前值见第 5 节。 |

### 2. 手动解锁、飞手接管与中止

前期卸桨任务日志 `~/.ros/log/python3_108158_1798736303815.log` 记录了 `auto_arm=False` 的完整成功流程。进入 `WAIT_ARM` 后约 17.45 s 检测到解锁，约 1.02 s 后进入 `LINK_TEST`，保持 10.0 s 后请求 `AUTO.LAND`，收到 `DISARM success=True result=0`，最终输出 `DONE / MISSION SUCCESSFUL`。

复查时将异常输入直接送入 `uav_system/mission_executor.py` 的 `MissionRunner`，发现正常流程未覆盖以下情况。

| 修复前复现 | 当前行为 |
|---|---|
| 在 `WAIT_ARM` 等待期间，位姿丢失、EKF 无效、报告 IN_AIR 或位置从原点移至 (2, 1, 0) m，仍可能用旧目标请求 OFFBOARD。 | 预发和切换前持续检查 EKF、位姿与 ON_GROUND。使用最新有效位姿发布保持点，累计偏移以预发起点为基准。超过 0.25 m 或偏航变化超过 15° 时，手动路径上锁期间退回 `WAIT_FCU` 重新确认并预发；已解锁且仍在手动模式时中止；已解锁且进入 OFFBOARD 时请求降落。 |
| 4.0 s 首次请求 OFFBOARD，5.1 s 模拟切至 AUTO.LAND、6.2 s 切至 POSCTL，程序两次重发 OFFBOARD。 | 手动路径必须从 STABILIZED 进入，且只请求一次 OFFBOARD。收到接管信号或意外模式后锁存 `ABORTED`，停止发布目标和请求模式。 |
| 模式确认超时后任务已退出，飞控仍可能处于解锁状态。 | 等待 OFFBOARD 确认上限 8 s。中止后持续报告 `FCU=ARMED/DISARMED/UNKNOWN` 及最近模式。任务中止与实际上锁分别确认。 |
| 配置省略 `auto_arm` 时原默认值为 true；异常降落后可能误报成功。 | 配置缺省和状态机构造默认均为 false。任务中位姿或估计器失效会请求降落，带故障原因的降落完成后保留中止结果。 |

按本机遥控器映射，手动路径在预发后检测到 SWB（CH5 ≥ 1250 µs）切档即中止。两种解锁路径均监测 SWD（CH7 ≥ 1500 µs）。隔离 ROS 2 测试向已安装节点注入短脉冲，在下一次 20 Hz 控制循环前恢复开关，仍能锁存中止。模拟服务记录中只有首次 OFFBOARD 请求，中止后无新增目标或解锁指令。

**操作手册更正**　实机 `COM_DISARM_MAN=1`，Stabilized 等手动推力模式下空中拨回 SWA 可能立即停桨。`COM_KILL_DISARM=5 s`，SWD Kill 立即停止电机输出，在飞控上锁前解除 Kill 可能重新启动电机。软件观察到的 RC 状态受遥测延迟影响。[PX4 1.17 安全机制](https://docs.px4.io/v1.17/en/config/safety) · [Commander 解锁与上锁检查](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/commander/Commander.cpp)

### 3. D435i 重复启动与 OpenVINS 时间戳

**复现**　相机驱动已加载 `/home/jetson/px4_openvins_exp/rsusb_install/lib/librealsense2.so.2.58.4`。日志报告双目、Accel、Gyro 已启用并打印 `RealSense Node Is Up!`，部分启动仍只有双目图像。两轮分别观察 23 s、31 s，均未收到 VIO。另一次 17 s 采样左右目各 295 帧，原始加速度、陀螺仪和合并 IMU 均为 0 条。

**对照**　单独重置 D435i USB 后，约 9.38 s 收到 IMU，11.63 s 收到第一条 VIO。驱动正常退出再启动，IMU 断流复现。重置后 USB 电源状态为 `on / active`，退出后观察到 `auto / suspended`。电源状态与断流的因果关系仍待验证。

**修复与结果**

- `ov_msckf/launch/subscribe_realsense.launch.py` 和 `uav_system/launch/record_flight.launch.py` 在新启相机时默认 `initial_reset:=true`，复用现有驱动时跳过重置。启用重置后两次从启动到首次收到 `/ov_msckf/odomimu` 分别为 **18.26 s、18.27 s**，IMU 均在约 15.96 s 出流。这里计时包含相机重置，前期 9.65 s、9.42 s 来自另一配置下的全链路自检。
- `ov_msckf/src/ros/ROS2Visualizer.cpp` 对实时相机和 IMU 拒收超前节点时钟超过 1 s 的样本。启动阶段若相机时间回退超过 1 s，仅在 IMU 连续窗口尚未接纳且新帧晚于已处理图像时，清除该相机队列内的未来帧。窗口接纳后拒绝非递增 IMU 和大幅回退的图像，避免倒序更新。
- 旧门控函数单测复现了仿真时钟落后时误丢帧、旧包首帧异常绕过墙钟检查、初始化后回退仍放行等边界。`subscribe.launch.py dobag:=true` 现自动关闭墙钟比较，`use_sim_time:=true` 同步发布 `/clock`。外部播放器可显式设 `live_clock_guard:=false`。同一实录包分别以两种时钟回放，均有初始化成功日志和里程计输出。跨时间段回退或循环回放需重启估计器。
- 构建 `ov_msckf` 成功，链接器提示系统 `cv_bridge` 依赖的 OpenCV 4.5 与本机 4.10 存在潜在冲突。部分 Ctrl+C 退出日志显示 OpenVINS 返回 `-2`（SIGINT），退出后检查无测试进程残留。

### 4. 录包、自检与重启工具

- **录包就绪检查**　旧版新开相机固定等 9 s，复用时立即开录。一次实测双目到 9.29 s、IMU 到 9.38 s 才出流。另有 SQLite 包只包含双目数据，录制进程仍正常退出。新版 `camera_ready.py` 要求双目和 IMU 时间戳新鲜、递增，连续出流至少 0.5 s。自行启动 D435i 时还检查 RGB。复用默认 OpenVINS 时 RGB 关闭。`record_delay_sec:=auto` 按数据就绪开录，数值指定最短等待，`camera_timeout_sec` 默认 30 s。
- **录包验收**　检查实际 SQLite 消息，独立启动一轮左右目各 120 帧、RGB 119 帧、IMU 796 条。复用相机一轮左右目各 216 帧、IMU 1439 条。上述传感器样本均未见时间戳回退。提前 Ctrl+C 测试覆盖新启相机和等待外部相机两条路径，均无空会话目录和进程残留。缺流超时返回非零，未生成录包。
- **自检假阳性**　原 `script/check_data_chain.py` 在心跳和 EKF2 采样频率均为 0 Hz 时仍可沿用预热缓存，复现了“12 正常”。现进入采样窗口时清空缓存，检查窗口内消息、末次接收时间和启动进程状态。
- **重启误报**　原 `script/reboot_px4.py` 在模拟服务返回 `success=False, result=2` 时仍返回 0。现 MAVROS 路径检查新鲜、已连接且上锁的状态及服务响应，`--wait` 观察断开与恢复。直连路径检查串口占用、PX4 心跳来源与上锁状态，按系统、组件和命令匹配 ACK。5 种 MAVROS 模拟场景验证了已解锁、断连、过期、拒绝、接受分支。修复后未对真实飞控发出重启命令。

### 5. PX4 1.17 参数回读与持续提示音

下表为动力系统断电前经 TELEM2 读取的现场快照。参数恢复、校准和重启复读来自前期交接，本次复查只读取飞控状态与配置。

| 项目 | 实机回读 |
|---|---|
| TELEM2 | `MAV_1_CONFIG=102`、`MAV_1_MODE=2`、`SER_TEL2_BAUD=921600` |
| EKF2 与传感器 | `EKF2_EV_CTRL=11`、`EKF2_HGT_REF=3`、`EKF2_MULTI_IMU=0`、`SENS_IMU_MODE=1`、`SYS_HAS_MAG=0`、`EKF2_MAG_TYPE=5` |
| 电池 | `BAT1_V_DIV≈9.8776`、`BAT1_N_CELLS=6` |
| 失联与降落 | `COM_OF_LOSS_T=1.0`、`COM_OBL_RC_ACT=4`、`COM_RC_LOSS_T=0.5`、`NAV_RCL_ACT=3`、`MPC_LAND_SPEED=0.45`、`COM_DISARM_LAND=2.0`、`COM_DISARM_PRFLT=10.0` |
| 失效检测 | `CBRK_FLIGHTTERM=0`、`FD_ACT_EN=1`、`FD_FAIL_R=80`、`FD_FAIL_P=80`、`FD_FAIL_R_TTRI=1.0`、`FD_FAIL_P_TTRI=1.0` |
| 遥控器 | `RC_MAP_FLTMODE=5`、`RC_MAP_ARM_SW=6`、`RC_MAP_KILL_SW=7`、`COM_RC_OVERRIDE=0`、`COM_DISARM_MAN=1`、`COM_KILL_DISARM=5.0` |
| 模式与输出 | `COM_FLTMODE1..6=8,8,2,2,11,11`（自稳、定点、降落各两槽），`PWM_AUX_FUNC1..4=101,102,103,104`、`PWM_MAIN_FUNC1..4=0,0,0,0`、`PWM_AUX_TIM0=-4` |

现场反馈持续鸣响，机身无明显发热。PX4 报告 `STANDBY`、`ON_GROUND`、`armed=False`，遥控器 8 通道正常，电池约 23.2–23.5 V、余量约 67%，`warning=0`、`faults=0`。两次读取 `tune_control` 均显示最后命令为约 15 分钟前的开机音（`tune_id=1`）。`dshot status` 显示 AUX 1–4 已初始化，输出均为上锁值 0，`esc_status` 从未发布。电调零油门寻机音是候选解释，现场缺少电调型号、鸣响节奏和遥测证据。随后已断开飞控与电调电源。

### 6. 回归测试与待验证事项

在 Jetson 工作区根目录运行以下离线测试。修复前系统逻辑 15 项、NOKOV 4 项通过。补充异常分支后共 **26/26 通过**。

```bash
cd /home/jetson/uav_odom_px4
PYTHONPATH=.:perception/nokov python3 -m unittest -v \
  uav_system/script/check_system_logic.py uav_system/script/test_nokov_odometry.py
```

`uav_system` 普通构建通过，已比对安装目录中的任务执行器、录包入口和相机检查程序与源码一致。README 和 AGENTS 已更新测试路径。主仓库与子模块分别通过 `git diff --cached --check`，子模块已取消暂存并忽略 `__pycache__/*.pyc`。

- **动力供电**　机主确认使用 6S。所给 F230 V6C 手册列出的配套电池为 4S（标称 14.8 V，充电限制 16.8 V）。现场底板与电调的额定输入范围仍需按实物型号核实，确认前保持动力断电。飞控电压读数只能用于核对测量情况。[原厂规格](https://docs.amovlab.com/f230-v6c-wiki/#/src/规格参数/规格参数) · [原厂准备工作](https://docs.amovlab.com/f230-v6c-wiki/#/src/使用说明/准备工作)
- **接线与提示音**　核对实际电调信号线与 FMU/AUX 1–4 的对应关系，结合电调型号和提示音节奏判断鸣响原因。USB 直连开发机与 TELEM2 并行调试尚未验收。
- **实机接管**　待供电规格核实、卸桨且获得当轮授权后，分轮验证 `WAIT_OFFBOARD` 和 `LINK_TEST` 中 SWB 接管、SWD Kill、切换超时及实际上锁反馈。修复后的完整飞控闭环和带桨飞行尚未验证。
- **NOKOV**　刚体名为 `uav_jetson`。`extrinsic.calibrated` 和 `world_alignment.verified` 均为 false，完成物理标定与方向验证前，桥接器会阻止动捕 EV 注入飞控。

## 2027-01-02 硬件故障排查：负极防打火开关地环路与 TELEM2 串口乱码

### 1. 故障现象与实测证据

使用单块 6S 75C 电池同时为电调与 Jetson 降压模块供电，且将一只**低边（负极 N-MOS、正极铜条直通、标称持续 30 A）XT60 防打火电子开关**仅串接在电调负极支路（Jetson 降压模块直接从开关前端电池侧取电）时，出现以下问题：

- **防打火开关失效**：开关断开时，电调电容仍经 `电调地 → PWM/电源模块地 → PX4 地 → TELEM2 GND → CP2102 → Jetson USB 地 → Jetson 电源地 → 电池负极` 形成旁路充电回路，存在烧毁飞控串口地或 Jetson USB 口的风险。
- **串口乱码与起飞触地侧翻**（`flight_data/nokov_20270102_072527_290543/flight`、`~/.ros/log/mavros_node_10275_1798845926654.log`）：
  - `TAKEOFF` 启动后 1.12 s（电机刚拉起推力，电池电压 `24.55 V → 23.60 V`），`TELEM2` 串口（`CP2102 @ 921600`）在 2.17 s 内刷出 **202 条**随机损坏帧（`link[1000] detected remote address ...`），`px4_odom`、`px4_imu`、`state` 全部断流 3.8 s（同期 `07:12` 地面日志 `mavros_node_3724` 亦出现 411 条乱码）；
  - 同期 PX4 ULog 记录到电池电压读数异常跳升至 `26.62 V`、飞控 5V 读数异常升至 `5.54 V` 及飞控异常重启（符合公共参考地被大电流拉偏特征）；
  - 断流 0.53 s 后 `mission_executor` 判定 `local pose or estimator invalid` 停发 setpoint 并请求 `AUTO.LAND`（因串口损坏 3 s 超时 `ABORTED`）；飞机在离地仅约 20 cm（`z = 0.363 m`）处触发失联降落，带水平漂移触地（`z = 0.163 m`）后 0.35 s 内滚转侧翻（`roll: 0° → +140°`）。

### 2. 整改措施与实飞复测结果

- **电路拓扑整改**：将该低边防打火开关移至 **6S 电池最前端总出口**（电调、PX4 电源模块、Jetson 降压模块全部接在开关负载侧并单点共地），消除信号地旁路与电机大电流地环路。
- **复测验收**（`flight_data/nokov_20270102_081720_926548/{flight,flight_002}`、`~/.ros/log/mavros_node_8465_1798849040267.log`）：
  - **链路与供电**：连续完成悬停与 8 字两架次，`mavros_node` **0 条乱码地址**、**0 次 `Time jump`**、**0 次 EKF 失效**；`px4_odom`（30.0 Hz）、`nokov`（99.8 Hz）、`openvins`（200 Hz）、`ev`（25.2 Hz）全程无断流，电压平滑无异常跳高。
  - **悬停（`takeoff_hover_land`，1.0 m / 15 s）**：`DONE`，悬停阶段水平 `xy_rms = 0.054 m`（最大 `0.081 m`），高度 `z_rms = 0.073 m`。
  - **纯位置 8 字（`figure_eight`，1.6 m × 0.8 m / 60 s，1.2 m）**：`DONE`，8 字阶段水平 `xy_rms = 0.124 m`（最大 `0.236 m`），高度 `z_rms = 0.032 m`（最大 `0.060 m`），实测峰值水平速度 `0.20 m/s`；旁路同步录得的 200 Hz OpenVINS（17,367 帧）经 2D 航向对齐后相对 NOKOV 真值水平误差 `xy_rms = 0.065 m`（最大 `0.100 m`）。

### 3. 硬件后续边界与约束

- **禁止**将低边（负极）开关单独串在电调支路同时让同一电池直供 Jetson/飞控；若需独立切断电调供电，须采用物理双极断开或高边（正极）开关。
- 当前 30 A 机械自锁按钮电子开关放总干路上仅作短期室内慢速测试过渡（落地须触摸散热片确认不发烫）；长期建议更换为 **XT90S 防打火插头（正极 5.6 Ω 预充，持续 45 A / 峰值 90 A）** 或足额金属散热防打火开关，并去掉 `CP2102 ↔ TELEM2` 中间的黑色杜邦头转接（仅保留 TX/RX/GND，不接 5V）。
- `SER_TEL2_BAUD` 保持 `921600`（ULog 实测 PX4 下行速率 `21.0–23.9 kB/s`，降至 `460800` 默认带宽 `23,040 B/s` 会触发消息降频）。
