# 通用机械臂运动服务

通过配置绑定的标准 arm 和 robot_description 原语规划及执行运动，核对实测到位和停止结果。

通过本包 config 绑定 provider；不得调用厂商 SDK 或猜测缺失模型/标定。

## robonix/service/arm_manipulation/inspect

输入输出封装在 request_json / result_json（inspect/stop 无输入）。失败时 ok=false，message 返回具体原因。
## robonix/service/arm_manipulation/plan_motion

输入输出封装在 request_json / result_json（inspect/stop 无输入）。失败时 ok=false，message 返回具体原因。
## robonix/service/arm_manipulation/move_to_pose

输入输出封装在 request_json / result_json（inspect/stop 无输入）。失败时 ok=false，message 返回具体原因。
## robonix/service/arm_manipulation/move_to_joints

输入输出封装在 request_json / result_json（inspect/stop 无输入）。失败时 ok=false，message 返回具体原因。
## robonix/service/arm_manipulation/move_to_named

输入输出封装在 request_json / result_json（inspect/stop 无输入）。失败时 ok=false，message 返回具体原因。
## robonix/service/arm_manipulation/status

输入输出封装在 request_json / result_json（inspect/stop 无输入）。失败时 ok=false，message 返回具体原因。
## robonix/service/arm_manipulation/stop

输入输出封装在 request_json / result_json（inspect/stop 无输入）。失败时 ok=false，message 返回具体原因。
## robonix/service/arm_manipulation/cancel

输入输出封装在 request_json / result_json（inspect/stop 无输入）。失败时 ok=false，message 返回具体原因。

native_pose 依赖控制器原生 IK/运动能力，检查等级仅为 endpoint_only。model_trajectory 依赖完整工具/工位碰撞模型及 execute_trajectory，提供 sampled_collision。MuJoCo 在此只作为通用 FK/IK/碰撞计算库，是运行依赖；本包不包含仿真场景、模拟设备或测试视频。采样碰撞检查不是连续碰撞证明。

完整字段、单位和运行条件见 README.md 与 config.spec。

## 请求格式

除 inspect/stop 为无输入外，其余工具接收 request_json：

| 工具 | 字段 |
|---|---|
| plan_motion | poses；可选与之对应的 segments（每段含 pose、path=free/linear） |
| move_to_pose | pose、path=free/linear、speed_scale |
| move_to_joints | joints_rad、speed_scale |
| move_to_named | pose_name、speed_scale |
| status / cancel | operation_id |

pose 为 `{frame_id,position_m:[x,y,z],quaternion_xyzw:[qx,qy,qz,qw]}`，全部使用部署 frame_id。speed_scale 为 0～1 比例，须落入工位允许范围。

运动启动只返回 operation_id、状态和 check_level，必须轮询 status。只有实测到位、静止和设备就绪全部满足才返回 SUCCEEDED。失败、取消、未知结果都不能当作到位；可返回 error_code 和 diagnostics。stop 必须确认实测静止后才返回 stopped=true。

inspect 返回实测位姿、关节、stationary/enabled/ready/faults、available、motion_backend、check_level。它不会自动使能、切换 TCP 控制模式或清除报警。native 后端需要 native_move_pose/native_move_joints/native_motion_status；模型后端需要完整 robot_description/model 和 execute_trajectory/trajectory_status。

## robonix/service/arm_manipulation/ensure_ready

输入 request_json：`{"auto_enable":true,"timeout_s":10}`。auto_enable 默认 false，timeout_s 为 0.1～60 秒。检查可用后端、静止与无故障；已使能就绪时立即返回 enable_attempted=false，不调用原语。未使能且允许自动使能时，需要 arm_capabilities.ensure_enabled=true 及可选 `robonix/primitive/arm/ensure_enabled`，最多调用一次。使能后轮询实测 enabled/ready/stationary，并返回状态和 enable_attempted=true。

不清除故障、不上电、不切控制模式、不自动失能、不重发失败请求。使能后故障或结果无法确认时不允许后续运动。ENABLE_OUTCOME_UNKNOWN 表示请求/就绪结果未知；ENABLE_TIMEOUT 表示确认超出预算，即使后来已使能，本任务也不继续。底层 RPC 有独立传输超时。该可选原语是本地扩展，未接入此能力的机械臂仍可在已就绪时使用其他运动接口。
