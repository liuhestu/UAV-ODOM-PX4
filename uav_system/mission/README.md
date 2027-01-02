# Mission Tasks

本目录存放由 `mission_executor` 动态加载的任务脚本，对应参数配置位于 `../config/mission/<任务名>.yaml`。

- **`propellerless_motor_check.py`**：仅限卸桨状态下使用的链路与接管测试任务。原地保持初始地面位姿 `duration_seconds`（默认 10 s）后自动请求 `AUTO.LAND`，避免无桨时位置环积分拉高电机转速。
- **`takeoff_hover_land.py`**：室内自主起飞—悬停—降落任务。按 `climb_rate` 相对起飞点爬升至 `height` 并悬停 `hover_seconds` 后自动请求 `AUTO.LAND`，内置起飞超时（`flight_timeout`）与水平安全围栏（`max_xy_deviation`，默认 1.5 m）保护。

## 水平八字任务 `figure_eight`

`config/mission/figure_eight.yaml` 使用确认解锁时的位置作为交叉点，沿起飞航向定义前方，飞行时保持偏航。目标先向左前方移动，绕左瓣、穿过中心、绕右瓣，再回到中心。只飞一圈。

- 默认高度 1.2 m，左右总宽 2.4 m，前后总深 1.2 m。单圈 75 s，首尾各 3 s 平滑变速，峰值目标水平速度约 0.148 m/s。
- 与悬停共用起飞爬升、定高和围栏检查。全程只向 `/mavros/setpoint_position/local` 发送位置与偏航，飞行日志沿用 `setpoint.txt`。
- `HOLD_START` 和 `HOLD_END` 均要求 PX4 估计位置连续 3 s 位于中心水平和垂直容差内。回中确认后请求 `AUTO.LAND`。
- 最远目标点距中心 1.2 m，水平半径围栏为 1.7 m，水平跟踪误差上限为 0.35 m。超差、中心等待超时或移动前后失去空中状态确认时走原任务中止与降落逻辑。SWB 接管和 SWD 紧急停桨仍优先。
- 围栏以 PX4 估计为准，无法测量网罩距离或替代场地避障。有效识别区、机体尺寸、定位偏差和降落漂移需分别核对。

直接用浏览器打开 `uav_system/script/figure_eight.html`。网页默认使用内置参数。修改配置后，点击“载入 YAML”选择 `uav_system/config/mission/figure_eight.yaml`，仅更新本次预览。预览按理想跟踪回放至请求降落，之后用示意动画展示下降、触地、上锁和停桨。它不会连接飞控。实际任务参数为 `mission_source:=figure_eight`，默认关闭自动解锁。
