# Mission Tasks

本目录存放由 `mission_executor` 动态加载的任务脚本，对应参数配置位于 `../config/mission/<任务名>.yaml`。

- **`propellerless_motor_check.py`**：仅限卸桨状态下使用的链路与接管测试任务。原地保持初始地面位姿 `duration_seconds`（默认 10 s）后自动请求 `AUTO.LAND`，避免无桨时位置环积分拉高电机转速。
- **`takeoff_hover_land.py`**：室内自主起飞—悬停—降落任务。按 `climb_rate` 相对起飞点爬升至 `height` 并悬停 `hover_seconds` 后自动请求 `AUTO.LAND`，内置起飞超时（`flight_timeout`）与水平安全围栏（`max_xy_deviation`，默认 1.5 m）保护。
