# 系统架构与工程规范

> 本文定义机载软件的实现架构、模块边界、工程目录、并发契约、编码日志规范与验证交付规则。
> 业务需求见 [`SPEC.md`](SPEC.md)，构建与运维见 [`../README.md`](../README.md)，测试标准见
> [`TESTING.md`](TESTING.md)，导引头协议映射见 [`POD_PROTOCOLS.md`](POD_PROTOCOLS.md)。

## 1. 信息与变更原则

信息发生冲突时按以下优先级处理：

1. 用户最新明确要求；
2. 现有代码、配置和测试体现的实际行为；
3. 已确认的产品与架构文档；
4. 开发者或 Agent 的推测。

不得静默处理冲突。涉及产品行为、架构边界或外部接口变化时，应先说明影响并等待确认。

实现遵循以下工程准则：

- 最小必要修改，避免无关重构；
- 职责、所有权和生命周期明确；
- 优先复用已有接口、事件和工具；
- 不为未知需求提前设计复杂框架；
- 不覆盖或回退任务范围外的已有修改；
- 无法确认外部协议、硬件行为或需求时不自行假设。

## 2. 总体架构

系统采用单进程模块化架构：

```text
GCS / Other UAVs ── Zenoh ── Communication
Radar UDP :7790 ── gcs_sim ──┘
        │
 EventBus / C++ API
        │
┌───────┴─────────────────────────────────────┐
│ Core Runtime                               │
│ Task Scheduler → Task Execution Engine     │
│ UAV State / StateMonitor / Target           │
│ Flight Control / Camera / Geographic Tool  │
└───────┬─────────────────────────────────────┘
        │
 PX4 / Pod Transport & Forwarder
```

核心职责关系：

- `Task` 表达“做什么”；
- `Task Execution Engine` 决定执行策略；
- `BehaviorTree` 负责步骤编排和状态判断；
- `Capability Module` 提供明确能力；
- `Adapter` 和 `Plugin` 隔离具体外部技术。

## 3. 模块边界

- `Camera Control` 管理吊舱生命周期与指令调度，按 `pod_model` 选择 `PodDriver` 封装型号协议（两轴型号启动时从 `config/seekers/<pod_model>.ini` 的 `[seeker]` 节读取机械角度与角速度限位），由 `PodTransport` 负责帧收发、`PodFrameForwarder` 将已校验的原始状态帧异步输出到 UDP 或串口；控制业务规则见 [`SPEC.md#61-相机与吊舱控制`](SPEC.md#61-相机与吊舱控制)，型号协议见 [`POD_PROTOCOLS.md#3-型号映射`](POD_PROTOCOLS.md#3-型号映射)。
- `Midcourse Controller`、`OnboardTerminal Controller` 与 `E2e Controller` 分别通过 `../common/common_include` 唯一公共接口直接链接 `libmidcourse_alg.so`、`libterminal_alg.so` 与 `libe2e_alg.so`；`AntiUav` 行为树按 `[anti-uav].guidance_mode` 编排两阶段飞控末制导（`Arm`／`Takeoff`／`WaitTarget`／`Midcourse`／`TerminalGuidance`）、两阶段机载 E2E 末制导（`Arm`／`Takeoff`／`WaitTarget`／`Midcourse`／`E2e`）、两阶段机载 `terminal_alg` 末制导（`Arm`／`Takeoff`／`WaitTarget`／`Midcourse`／`OnboardTerminal`）或全程端到端（`Arm`／`Takeoff`／`WaitTarget`／`E2e`），不实现飞控内部末制导算法；任务状态机见 [`SPEC.md#5-反无人机任务`](SPEC.md#5-反无人机任务)。
- `Plugin Management` 保留在 `src/plugin` 作为通用扩展入口，当前为空实现，仅接入模块生命周期。
- `tools/gcs_sim` 是适配 `7790` 雷达 UDP 与 Zenoh 的独立可执行程序，与主程序复用 `plane_protocol` 静态库的报文编解码、查询及 Zenoh 传输，并直接使用 `common_include/model/message.h` 定义的 `plane::common::GcsTarget`；雷达过滤与转发规则见 [`SPEC.md#7-通信`](SPEC.md#7-通信)。

| 模块 | 主要职责 |
| --- | --- |
| Core Runtime | 配置解析、日志生命周期、事件总线、系统参数、模块装配与致命退出 |
| Plugin Management | 通用扩展模块入口，当前为空实现 |
| Communication | Zenoh 收发、存活与查询、JSON 序列化、确认重传及周期状态上报 |
| UAV State Management | 本机（直读代理）、友机和地面站链路状态访问入口 |
| StateMonitor | 电压、飞控链路等安全状态监测与告警生成 |
| Flight Control | PX4/MAVSDK 连接、遥测真源、四项 PX4 参数诊断缓存、飞行动作、Offboard 下发与末制导适配 |
| Task Scheduler | `Task` 与独立 `Command` 的唯一执行仲裁者 |
| Task Execution Engine | 创建、驱动并清理任务行为树与指令行为树 |
| Target Management | 雷达／地面站目标最新值与每航迹严格递增历史存储 |
| Midcourse Controller | 会话内持有 `MidcourseAlgorithm` 门面，驱动算法更新、飞行及两轴吊舱引导并产出 `MidcourseState` |
| TerminalGuidance 节点 | 依据飞控末制导状态完成启动确认、运行监测、失败映射和退出清理 |
| OnboardTerminal Controller & 节点 | 会话内持有 `TerminalAlgorithm` 门面与独立 `50 Hz` 控制线程，驱动后台 `ready` 评估、零跳变 `Start` 接管、`AccelerationNed` 直发与超时/失锁清理 |
| E2e Controller & E2e 节点 | 会话内持有 `E2eAlgorithm` 门面与独立 `60 Hz` 控制线程，驱动脉冲融合、`BodyRateThrust` 控制、水平距离自动锁定触发、预锁凝视交权、超时保护与 `.e2elog` 落盘 |
| Camera Control | 吊舱链路、协议驱动、控制仲裁与原始状态帧转发 |
| Geographic Tool | 地理距离和方位计算封装 |

安全高度等跨模块参数由 `Core Runtime` 的系统参数能力统一维护，启动加载默认值并接受地面站动态更新，
不单独设立场景管理模块。

模块间协作机制与头文件边界：

| 场景 | 机制 |
| --- | --- |
| GCS / UAV 网络通信 | Zenoh，仅限 `Communication` 模块与复用 `plane_protocol` 的 `gcs_sim` |
| 状态查询、目标查询、明确能力调用 | 同步 C++ API（`*_api.h`） |
| 状态变化、接收消息、执行进度和终态 | `EventBus`（`eventpp`）唯一事件 ID（`*_events.h`） |
| 飞控动作与中制导设定值下发 | 同步调用 `Flight Control` 并显式检查返回结果 |

同级模块不得交叉包含对方实现头文件，业务模块不得以事件“发布成功”替代需确认结果的飞控调用。

### 3.1 控制边界

- **单执行槽、最新优先与急停第一优先级通路**：任意时刻只允许一个 `Task` 或独立 `Command` 执行；新控制请求由 `Task Scheduler` 内部单条异步工作线程 `dispatch_worker_` 先中止当前执行再启动最新内容。`CommunicationModule` 由单 `worker_` 线程负责收发、去重、周期状态上报与即时 `Ack`（普通 `TaskInfo`/非急停 `Command` 校验去重后先 `send_ack` 再发布事件；急停 `StopMotor`/`Disarm` 先发布事件触发无锁打断与置顶入队再 `send_ack`）；`TaskScheduler` 的 `EventBus` 回调微秒级非阻塞入队（受叶子锁 `queue_mutex_` 保护，维护急停队列 `emergency_queue_`、待停止槽 `pending_stop_` 与最新普通控制槽 `pending_normal_`，不阻塞通信线程的状态上报与 `Ack`）。收到 `StopMotor`/`Disarm` 时，`TaskScheduler` 在入队前无锁递增 `emergency_epoch_` 并调用 `TaskExecutionEngineApi::cancel_cleanup()` 即时打断高速缓减速、PX4 末制导 `Stop` 等待及在途飞控异步 RPC，同时在 `queue_mutex_` 内更新急停序号/时间栅栏并原子清空所有早于急停的挂起普通控制（对被抢占 `SelfCheck` 补发拒绝结果），杜绝急停后旧指令复活；`TaskExecutionEngine` 按 `AbortMode`（`Normal` / `HoldNonOffboard` / `RcSmoothTakeover` / `Takeover` / `Emergency`）统一收口清理策略——`Emergency` 零等待跳过缓减速、`Hold`、PX4 `Stop` 4 s 确认（仅尽力非阻塞发 1 次 `TUNNEL Stop`）及 E2E `fsync` 刷盘（延迟至下次正常停止或析构落盘），`HoldNonOffboard` 在 `TaskInfo(Stop)`、新任务替换及地理围栏超限时对空中/起飞态非 `Offboard` 动作调用 `FlightControlApi::hold_on_cleanup()` 主动切 `Hold`，`RcSmoothTakeover` 在此基础上同步启用自检恢复上锁并保留模式开关硬接管优先权（清理期间硬接管由 `end_control` 返回 `false` 让位给 `on_manual_takeover`）；`StopMotorNode` / `DisarmNode` 与 `FlightControlModule::allow_outgoing_message()` 穿透控制门控直达飞控。`SelfCheck` 仅占用空闲调度槽，基础指令与自检优先级规则见 [`SPEC.md#41-控制模型`](SPEC.md#41-控制模型) 与 [`SPEC.md#42-基础指令`](SPEC.md#42-基础指令)。
- **调度与执行分离**：`Task Scheduler` 不创建 BehaviorTree，也不直接调用 PX4；`Task Execution Engine` 在行为树节点内同步调用 `Flight Control`、`State` 和 `Camera Control` 能力。地理围栏纯策略状态机 `Geofence` 封装于 `src/task/geofence.h`（无外部依赖，预留后续扩展其他围栏类型），由 `Task Scheduler` 在中断现行控制前调用 `TaskExecutionEngineApi::allow_task_start` / `allow_command_start` 执行启动门控，并由 `TaskExecutionEngine::tick_loop()` 每拍在 `tree_.tickOnce()` 之前统一评估，超限时直接中止整棵行为树并经 `finish()` / `cleanup_control_for()` 执行受控切 `Hold`（非 Offboard 空中模式显式调用 `hold()`，PX4 末制导 `Stop` 超时仍严格遵守禁止强切 `Hold` 红线）并透传 `TaskEngineResult::geofence_triggered` 上报 `geofence_triggered` 告警。
- **高速受控缓减速收敛边界**：机载受控缓减速仅在退出 `Offboard` 路径生效，统一收敛至 `FlightControlModule::clear_offboard_impl()` 调用 `run_smooth_brake()`（纯算法封装于 `src/flight_control/smooth_brake.h`），在调用线程以 `20 Hz` 独占直发纯 `VelocityNedYaw` 双边钳位斜坡（暂停 `offboard_loop()` 避免旧设定值覆写），经 `control_cv_` 休眠并支持人工接管与 `TaskScheduler` 在锁前通过 `cancel_cleanup()` / `abort_smooth_brake()` 无锁即时打断 `StopMotor`/`Disarm` 急停；`hold()` 与 `hold_on_cleanup()` 直接下发 `Hold` 交由飞控原生平滑处理。
- **MAVSDK 连接身份**：连接 UDP `14580`～`14589` 或兼容仿真端口 `14280`～`14289` 时以 MAVSDK `GroundStation` 身份发送 GCS 心跳；串口及其他 UDP 端口以 `CompanionComputer` 身份接入。
- **MAVLink 消息级速率请求**：飞控连接后（重建或设置失败按周期重试），按 `[flight_control].telemetry_rate_hz`（默认 `30 Hz`）异步请求 `GLOBAL_POSITION_INT`（同时驱动 `position` 与 `velocity_ned`）和 `ATTITUDE`（同时驱动 `attitude_euler` 与 `angular_velocity_body`；当 `[anti-uav].guidance_mode` 为 `e2e`、`midcourse_e2e` 或 `midcourse_onboard_terminal` 时 `ATTITUDE` 请求频率自动提升至 `max(telemetry_rate_hz, high_rate_attitude_hz)`，其中 `[flight_control].high_rate_attitude_hz` 默认 `100 Hz`，以支撑姿态 `Slerp` 消旋与高频 `omega_body_rad_s` 解算）；`EXTENDED_SYS_STATE` 实机请求 `2 Hz`、SITL 请求 `10 Hz`；`VFR_HUD` 固定请求 `2 Hz`；实机启用 `[flight_control].gps_time_sync_enabled` 时保留 `GPS_RAW_INT` 按 `1 Hz` 请求（仅用于 3D Fix 门控）并按 `[flight_control].gps_time_sync_rate_hz`（默认 `5 Hz`）请求 `SYSTEM_TIME`；同时在当前机载链路上显式停发 `HIGHRES_IMU`、`ATTITUDE_QUATERNION`、`LOCAL_POSITION_NED`、`ODOMETRY` 等未使用的默认高频遥测流（未启用实机 GPS 校时时同步停发 `GPS_RAW_INT`；不影响 QGC 链路与飞控日志）。
- **状态通知与拉取分离**：`Flight Control` 仅在电压或飞控连接状态变化时发布 `kOwnStateChanged` 通知 `StateMonitor`；对外 `VehicleState` 由 `Communication` 按 `[system].state_report_period_ms` 独立拉取。

### 3.2 通信与设备传输边界

- **Zenoh 存活、查询与序列化边界**：`ZenohTransport` 管理 `plane/liveliness/<plane_id>` 声明、开启
  `history` 的 `plane/liveliness/*` 与 `station/liveliness/*` 订阅，以及原生 `queryable` 和带超时的
  `get`。`CommunicationApi::queryAgent` 通过 `queryToAgent/{agentId}/AgentInfo` 查询并校验响应 key、
  消息类型、发送方与载荷 Agent ID。网络报文在 `Communication` 内用 `nlohmann-json` 完成编解码，
  JSON 类型不得进入业务模块；跨端在线状态与交互流程见 [`SPEC.md#7-通信`](SPEC.md#7-通信) 和
  [`地面站与机载交互流程`](../../common/docs/groundstation-onboard-flow.md)。
- **发送接口与可靠重传边界**：`Communication` 对外提供 `sendToStation`、`sendToPlane` 和 `sendToAll`，
  并按必填的 `camera.pod_state_report_hz` 拉取 `Camera` 与 `MidcourseStateProvider` 最新快照向 `sendToStation`
  分别上报 `PodState` 与中制导阶段的 `MidcourseState`（未配置吊舱时仍独立上报 `MidcourseState`）。**协议层（`plane_protocol` / `CommunicationModule`）仅对非 `sendToStation`
  主题上的 `Alert`／`Ack` 按 `ack_timeout_ms=500` ms、`ack_max_retries=3` 启用确认重传**；机载发往
  `sendToStation` 的全部消息（含上报的 `Alert` 与回执 `Ack`）一律尽力发送，底层发送失败只记录本地错误日志，不再次生成 `Alert`。
- **吊舱 Asio 传输与本地绑定**：`PodTransport` 与 `PodFrameForwarder` 统一基于封装在 `src/camera`
  内的纯头文件 Standalone Asio（`plane::asio`），识别 `udp://<主机>:<端口>`、`tcp://<主机>:<端口>` 与
  `serial:///绝对设备路径:<波特率>`。TCP 与 UDP 连接远端前均绑定预置 IPv4 `pod_local_ip` 与系统临时端口；
  地址缺失、非法、绑定失败或远端不可达仅使 `Camera Control` 报告吊舱不可用并按周期重试，不影响其他模块启动。
- **型号链路与帧流参数**：
  - 艾晟（`aisheng-d75`、`aisheng-d65`）：TCP 客户端启用 `TCP_NODELAY` 与 `SO_KEEPALIVE`，主动建连流式接收 `104`
    字节遥测，不发送 `0x00` 心跳，断连、建连失败或遥测超时时自动重连并清空流缓存；相邻离散控制帧及
    离散帧后的首帧 `0xB1`（速度控制帧）保持 `≥50 ms` 间隔。
  - 捷联（`jielian_a2416a`）：TCP 客户端启用 `TCP_NODELAY` 与 `SO_KEEPALIVE`，主动建连流式接收 `104`
    字节遥测，不发送 `0x00` 心跳，断连、建连失败或遥测超时时自动重连并清空流缓存；单次动作控制帧每帧
    发送 `1` 次，相邻离散控制帧保持 `≥250 ms` 节拍间隔。
  - 中科（`zhongke_d80`）：UDP 注入周期会话保活，触发式控制帧每帧发送 `1` 次。
  - 串口参数：统一以 `raw 8N1`、无流控打开并按异常自动重开（不要求 `pod_local_ip`），艾晟／捷联为
    `230400 8N1`，中科为 `115200 8N1`；TCP 与串口字节流共用 `FrameStreamParser` 处理粘包、拆包与坏字节重同步。
- **逐帧转发与按需字典解码**：驱动在快速帧校验与标量解码成功后立即将每个有效原始状态帧逐帧提交给
  `PodFrameForwarder`。高频接收路径仅更新控制所需的轻量测量字段并缓存最新有效原始帧；
  `PodState.fields` 中文键值字典推迟到 `CameraControlModule::pod_state()` 读取时在锁外按需解码生成。

### 3.3 外部技术边界

业务模块不得直接依赖以下外部技术细节：

- Zenoh API；
- MAVSDK、PX4 或 MAVLink 协议细节；
- GeographicLib API；
- `nlohmann-json`。

上述技术只能封装在对应的 `Adapter`、`Capability` 或基础设施模块内。模块间禁止形成循环依赖，
外部适配层不得反向依赖业务实现。

## 4. 工程目录

工程根目录指本仓库根目录（plane 工程根）：

| 路径 | 职责 |
| --- | --- |
| `src/main.cpp` | 模块装配、启动和关闭入口 |
| `src/core` | Runtime、配置、日志、事件总线、系统参数和构建信息 |
| `src/plugin` | 通用扩展管理模块，当前为空实现 |
| `src/communication` | `ZenohTransport`、通信业务、可靠重传与 JSON 序列化 |
| `src/state` | 本机／友机状态访问与地面站链路安全监测 |
| `src/flight_control` | MAVSDK 飞控适配与末制导 MAVLink `TUNNEL` 适配 |
| `src/task` | 任务调度器、执行引擎、地理围栏策略（`geofence.h`）、上下文和行为树节点（含 `MidcourseController` 与 `E2eController`） |
| `src/target` | 地面站／雷达目标存储与接收监测 |
| `src/camera` | 吊舱控制、型号驱动、`plane::asio` 传输与原始帧转发器 |
| `src/geo` | GeographicLib 地理计算封装 |
| `config` | 默认运行配置（`plane.ini`、`zenoh.json5`）与机群预置（`profiles/*.ini`） |
| `tests/fleet.ini` | `fleetctl.py` 的测试环境与仿真主机清单 |
| `tests/unit` | 模块、协议、配置及部署工具单元测试 |
| `tests/harness` | 测试与仿真公共辅助脚本 |
| `scripts` | 程序启停与守护服务脚本（打包后置于运行包根目录） |
| `tools` | 运行包构建与部署辅助工具 |
| `tools/gcs_sim` | 地面站联调工具、雷达 UDP 适配及对应测试 |
| `cmake` | CMake 工具链、依赖查找与平台配置 |
| `docs` | 产品规格、系统架构、测试与吊舱协议文档 |

明确允许读取的工程外目录：

| 路径 | 职责 |
| --- | --- |
| `../common/common_include` | 跨工程公共报文、地理类型、导引头类型映射与算法 C++ 接口 |
| `../common/config/seekers` | 跨工程导引头静态硬件参数真源（随包打包至 `config/seekers/*.ini`） |
| `../../../3rdparty/common` | 本地预编译第三方库根目录 |
| `../algorithm/midcourse_alg/build/libmidcourse_alg.so` | 中制导 AArch64 预编译动态库 |
| `../algorithm/midcourse_alg/config/midcourse_algorithm.ini` | 随包打包至 `lib/midcourse_algorithm.ini` 的中制导共享配置 |
| `../algorithm/terminal_alg/build/libterminal_alg.so` | 机载末制导 AArch64 预编译动态库 |
| `../algorithm/terminal_alg/config` | 随包打包至 `lib/terminal_strapdown.ini` 与 `lib/terminal_two_axis_gimbal.ini` 的机载末制导分档共享配置 |
| `../algorithm/e2e_alg/build/libe2e_alg.so` | 端到端反无 AArch64 预编译动态库（打包时按实际 SONAME 自动分发） |
| `../algorithm/e2e_alg/config` | 随包打包至 `config/e2e/config/` 的端到端四维模块化 INI 配置 |
| `../algorithm/e2e_alg/models` | 随包打包至 `config/e2e/models/` 的端到端 `.e2ewgt` 策略权重 |

禁止使用 `find /`、全盘 `rg` 或类似方式扫描工程外目录；确认跨工程定义时直接读取上述精确路径，
若检索意外命中其他外部路径应立即停止并说明。

## 5. 公共接口

跨工程数据结构与算法接口统一位于 `../common/common_include`：

- 公共数据模型与跨端报文使用 `plane::common`，数据模型头文件仅依赖 C++ 标准库；
- 跨工程算法接口使用 `plane::algorithm`（本工程使用 `algorithm/midcourse_alg.h`、`algorithm/terminal_alg.h` 与 `algorithm/e2e_alg.h`）；
- JSON 序列化仅在 `Communication`（`plane_protocol`）内实现；
- 业务模块不得另行定义等价的报文或算法接口结构。

工程内部模块通过 `*_api.h` 暴露同步能力，通过 `*_events.h` 暴露事件契约；新增接口前必须确认职责归属与单向依赖关系。

## 6. 生命周期与并发

启动配置解析与预置校验规则见 [`SPEC.md#21-机群部署与配置校验`](SPEC.md#21-机群部署与配置校验)，目标门控与
超时规则见 [`SPEC.md#51-目标门控与超时`](SPEC.md#51-目标门控与超时)，中末制导交班与退出清理业务状态机见
[`SPEC.md#54-中末制导交班与退出清理`](SPEC.md#54-中末制导交班与退出清理) 及
[`机载与 PX4 末制导交互协议`](../../common/docs/onboard-px4-terminal-guidance.md)。系统采用少量职责明确的长期线程
处理网络、设备 I/O、飞控遥测和行为树，每个模块自行管理内部线程停止与资源释放。

**契约 A：线程、锁、有界队列容量与停机顺序约束**

1. **Core Runtime**：按模块注册正序执行 `init/start`、逆序执行 `stop/release` 与逆序析构（`init`/`start` 半途失败精确回滚已初始化或已启动模块，`~Runtime()` 自动调用幂等 `shutdown()`）；主线程启动即通过 `sigaction`（不设 `SA_RESTART`）注册退出信号并忽略 `SIGPIPE`。通过 Linux `inotify`
   监控 `config/` 目录，仅在 `plane.ini` 完成直接写入或原子替换时原子切换文件与控制台 logger 级别
   （非法值保留原级别，不重建 logger、sink 或刷新线程，其他配置不热加载）。日志重初始化或正常退出前先停止并
   回收周期刷新线程、刷出剩余日志；任一模块请求 fatal 时由主线程有序关闭并返回非零退出码。
2. **Flight Control & State**：`Flight Control` 维护本机状态唯一真源，使用 `std::shared_mutex`
   读共享／写独占，遥测回调原地更新缓存；`StateStore` 通过回调直读最新快照，无双份拷贝或同步线程。
   `FlightControlModule` 将 `mavsdk` 与全部插件句柄封装为不可变 `PluginSet` 受叶子锁 `plugin_set_mutex_` 保护；
   所有外部调用（MAVSDK 同步/异步操作、`EventBus::publish`、`AsyncWaitHub` 等待）必须在释放 `cache_mutex_`
   与 `offboard_mutex_` 后执行（`AsyncWaitHub` 使用堆上共享状态与回调丢弃守卫，停机或断链立即唤醒）。
   启用 `[flight_control].rc_smooth_takeover_enabled` 后，建连按 `20 Hz` 请求 MAVLink `RC_CHANNELS (65)` 并由独立叶锁 `rc_takeover_mutex_` 保护 `RcSmoothTakeoverDetector`（封装于 `src/flight_control/rc_smooth_takeover.h`），通过专用线程 `rc_smooth_takeover_thread_` 异步发布 `kRcSmoothTakeover`，与 MAVSDK 回调线程及 `manual_takeover_thread_` 完全隔离避免互堵；`TaskScheduler::stop()` 获锁前前置调用 `cancel_cleanup()` 确保停机立即唤醒在途平滑清理。
   实机启用 `[flight_control].gps_time_sync_enabled`（`!is_sim`）时，建连在冗余流裁剪完成后通过 MAVSDK 非阻塞异步接口 `set_rate_unix_epoch_time_async`（默认 `5 Hz`）与 `set_rate_raw_gps_async`（`1 Hz`）请求校时流并按 `5 s` 失败重试；由独立叶锁 `time_sync_mutex_` 保护纯内存状态机 `GpsTimeSync`（封装于 `src/flight_control/chrony_time_sync.h`，校验地面上锁空闲门控、3D Fix、UTC 范围与连续帧一致性并产出 `ChronySockSample`），在释放全部业务锁后经独立 `ChronySockSender` 以 `SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC` + `MSG_DONTWAIT | MSG_NOSIGNAL` 向 `chronyd` 投递标准 40 字节样本（`stop()` 回收 MAVSDK 后显式关闭 fd）；`detach_system()` 先退订回调再重置状态与代次；正常更新（首次、收敛、恢复、`60 s` 心跳）与各类暂停/失星/越界/跳变/发送失败均使用独立限频时间戳记录中文日志，绝不阻塞飞控遥测回调线程。
   飞控连接建立后后台读取并缓存 `MPC_XY_VEL_MAX`、`MPC_Z_VEL_MAX_UP`、`MPC_Z_VEL_MAX_DN`、
   `MPC_ACC_HOR_MAX` 四项 PX4 参数（断连立即失效，重连后台重读）。末制导 MAVLink `TUNNEL` 状态缓存
   同时绑定**飞控连接代次 + 本机单调时钟**，重连后旧代次状态立即失效。
3. **Communication**：由单 `worker_` 线程统一处理 Zenoh 收发、信封解码、会话去重、周期状态上报与即时 `Ack`。Zenoh 接收有界队列容量 `communication.rx_queue_max = 1024`（满淘汰最旧）；
   `Alert` 发送有界队列容量 `kAlertQueueLimit = 256`（`init` 阶段即通过 `EventBus::ScopedSubscription` 订阅飞控诊断事件，满淘汰最旧并记
   中文告警；**通信工作线程在队列锁外调用底层发送**，避免递归入队与飞控回调阻塞网络 I/O；`stop` 时先在锁外退订事件并关闭
   入队入口、清空队列）；可靠发送在途等待表 `pending_` 上限 `kPendingLimit = 256`（超出淘汰最旧等待项）。
   同一通信会话指令去重有界队列：飞行控制（`TaskInfo`／`Command`）保留最近 `1024`
   条，离散 `PodCommand` 保留最近 `1024` 条。普通 `TaskInfo`/非急停 `Command` 校验去重后立即 `send_ack` 再发布事件，急停 `StopMotor`/`Disarm` 先发布事件再 `send_ack`。`ZenohTransport` 将 `Session` 封装为不可变共享快照并在所有 Rust FFI
   回调入口设置异常防火墙；停机时在 `worker_` 线程 `join` 后**先释放 `queryable`，再关闭 Zenoh `Session`**。
4. **Camera Control & PodDriver**：每条吊舱传输链路由 `1` 条专用 Standalone Asio（`plane::asio`）I/O
   线程串行处理异步接收、超时发送与重连，收到字节经 `set_rx_notify` 立即唤醒 `CameraControlModule`
   工作线程解码，状态快照由独立 `std::shared_mutex` 保护。`CameraControlModule` 仅对 `SetRate`／`ZeroPitch`／`ZeroYaw`／`SetAngles`
   四类机械指令前置检查 `PodDriver::can_move()`，点选、自动锁定、取消锁定、目标检测、电锁开关与长短焦镜头切换一律下沉至各型号 `PodDriver::apply()` 判定能力。
   单一 `commands_` 队列容量为 `32`：相邻人工连续 `SetRate` 在队尾原地合并；人工离散指令在满 `32` 时淘汰最旧；
   `set_task_gimbal_angles()` 先清除队列内旧 `task_gimbal` 项以保证队列中最多 `1` 条任务角度，且队列满
   `32` 时直接丢弃任务角度而不挤占人工指令；工作线程实际下发前二次校验 `tracking_valid()` 拦截在途角度且
   不误判人工接管；模块正常退出前仅在下发停机安全指令（停止速度或 `UnlockTarget`）时最多等待 `600 ms` 排空待发队列。`AishengGimbalDriver` 另设独立
   容量 `1` 的 `pending_task_angles_` 最新值槽位，避免任务角度打断 `tx_queue_` 中需保持 `≥50 ms` 间隔的
   自动锁定离散帧序列。
5. **PodFrameForwarder**：使用独立工作线程与容量 `128` 的有界队列；链路拥塞或打开／发送失败时丢旧保新、
   每 `1 s` 重连恢复、按 `5 s` 限频记录中文日志（恢复时记录一次），串口单帧写入超时 `500 ms`，全程不阻塞
   `Camera` 工作线程。
6. **Target Management & Task Scheduler / Execution / EventBus**：`TargetStore` 接受有效目标时在锁内原子更新最新值、
   航迹历史（每航迹容量 `[midcourse].target_history_size` 为 `5～30`，跨任务持久保留）、单调接收时间与
   墙钟接收时间，并递增全局 `revision`（重复／乱序不递增，由 `TargetStoreApi::gcs_target_updates_after` 按快照提取本次任务有效帧）；
   独立可唤醒监测线程仅在存在目标需求时运行，不等待 BehaviorTree、MAVSDK 或算法锁。`TaskScheduler` 内部维护唯一异步派发线程 `dispatch_worker_` 与受叶子锁 `queue_mutex_` 保护的语义槽位（`emergency_queue_`、`pending_stop_`、`pending_normal_`），`EventBus` 控制回调微秒级入队并立即返回（`TaskInfo(Start)` 入队瞬间同步快照 `TargetStore` 版本），`dispatch_worker_` 外层包裹异常防火墙并支持 `stop()` 时前置 `engine_->cancel_cleanup()` 毫秒级收敛退出。`Task Execution Engine` 在成功创建 `AntiUav` 树后、
   启动执行线程前通过 `TargetStoreApi::prepare_task_targets` 在单次锁内原子记录起始 `revision` 快照并导入 `TaskInfo(Start)` 随带的有效 `targetHistory`（存在任务入队快照版本时保留其后新到达的更新实时帧并与预置历史按时间戳升序合并，不覆盖最新时间戳），随后通过 `TargetStoreApi::set_required_gcs_target` 声明目标需求（`nullopt` 取消、空串自动、非空指定航迹；
   自动锁定后调用 `lock_required_gcs_target` 收敛航迹且不重开已取消需求），**停止、替换、接管、失败、完成或退出时取消目标需求必须先于执行线程
   `join`**。`EventBus` 发布同步执行轻量回调，模块统一通过 `subscribe_scoped()` 持有 `EventBus::ScopedSubscription` 并在**释放自身业务锁后**执行退订（退订自动等待跨线程在途回调排空，并识别同线程自退订避免自死锁）；**结果与诊断回调不得获取用于派发或等待执行线程 `join` 的锁，
   也不反查飞控或执行阻塞 I/O**；任务开始事件在启动执行前生成，终态按 `execution_id` 唯一认领一次。

**契约 B：`MidcourseController` 唯一 C++ 接口调用顺序契约**

1. **会话首拍（等待 N 帧雷达历史前）**：按 `pod_model` 映射 `plane::common::SeekerType`；两轴型号
   （`aisheng-d75`、`aisheng-d65`、`zhongke_d80` → `TwoAxisGimbal`）调用
   `MidcourseAlgorithm::initSeekerFromIni(ini_path, seeker_type, error)` 加载
   `<seeker_config_dir>/<pod_model>.ini` 的 `[seeker]` 节（算法库内将 deg 与 deg/s 换算为 rad 与 rad/s），
   失败首拍即终止任务；捷联型号（`jielian_a2416a` → `Strapdown`）不调用该接口。
2. **收齐本次任务 N 帧严格递增雷达历史**：调用
   `MidcourseAlgorithm::initFromIni(history, ned_ref, ini_path, update_dt_s, error)` 加载
   `lib/midcourse_algorithm.ini`（`[midcourse_algorithm]` 节），以 `update_dt_s = 1.0 / tree_update_rate_hz`
   覆盖算法 INI 同名周期；**机载全程不调用 `notifyHandoverConfirmed()`**，也不从飞控缓存参数覆盖算法限值。
3. **单 BT tick 调用序**：
   - 先调用 `MidcourseAlgorithm::update`（两轴传入由本机滚转／俯仰／偏航构造的归一化 body→NED 四元数，
     捷联传 `quat_body_to_ned = nullopt`），有效输出首次满足 `midcourse.handover_signal` 时先声明任务自动锁定，
     再下发飞控设定值（`Velocity`／`VelocityAcceleration` 下发纯 NED 速度与航向，`Attitude` 下发姿态四元数与
     归一化推力，飞控层先发设定值再启动 Offboard），下发成功后立即调用 `getTelemetry()` 刷新最新 `MidcourseState` 快照；
   - 紧接检查交班条件：满足完整交班条件且 `midcourse.enter_on_handover = true` 时，在**同一 BT tick 内**
     停止任务云台角度控制（保持任务自动锁定维持期望至任务退出）、清空 `MidcourseState`、停止机载 MAVSDK 设定值重发并发送首个末制导 `Start`（保持 PX4
     Offboard，杜绝机载与飞控并发发布设定值）；
   - 继续留在中制导时，在两轴型号未人工机械接管且导引头未处于
     有效跟踪状态时，将吊舱度制反馈转为 `TwoAxisGimbalState`（rad／rad/s）调用 `updateGimbal()`（`AngleTrack`
     的 `az_rad/el_rad` 按 `180/π` 直接转为右偏航正、上俯仰正 `yaw_deg/pitch_deg` 经
     `PodDriver::apply_task_angles()` 下发，`Hold` 或异常仅清除待发任务角度并限频告警，不中断飞控主链路；有效跟踪期间
     暂停调用并清除待发角度，丢目标后立即恢复）；
   - 最后在有新雷达量测到达本 tick 时按时间顺序调用 `updateTarget`，供下一 tick 生效。

**契约 C：`E2eController` 60 Hz 独立线程与接口调用契约**

1. **会话初始化与中制导后台预热**：
   - 全程 `e2e` 模式在 `E2eNode::dispatch` 中核对本机 `pod_model` 与 `e2e.config_file` 的 `[e2e].seeker` 一致，锁存本机当前有效 WGS84 坐标（以海拔 `altitude` 为高度基准，经 `GeoCalculator::wgs84_to_ned_m` 投影）作为局部 `NED` 参考原点；调用 `E2eAlgorithm::init(config_file, log_dir + "/e2e")` 与 `set_vmax(e2e.v_max_m_s)`，随后读取最新有效飞控运动快照（严格要求真实单调接收时标 `receive_time_s > 0`，禁止以当前时间伪造）推入唯一一次首拍托底 `OwnState`，同步首帧 `GimbalState` 与来自 `TargetStore` 的最新有效首帧 `Cue`（兼容 `TaskInfo.targetHistory` 预置历史），切换 `set_mode(E2eMode::Warmup)`，向 `FlightControlModule` 注册高频遥测监听回调（作为运行期 `push_own_state` 的唯一单源入口）并启动独立 `60 Hz`（`16667 µs`）单调时钟控制线程；
   - `midcourse_e2e` 模式在 `MidcourseController` 首拍锁定目标航迹后通过解耦回调立即启动上述 `E2eController` 后台静默预热（保持 `Warmup` 模式且不输出飞控指令、不占用任务云台通道、不计时末端超时也不监测光学失锁）；满足中制导配置信号、`tracking_valid() == true` 且预热时长达到 `e2e.warmup_duration_ms` 时，中制导释放自身任务云台控制、清空 `MidcourseState` 并移交自动锁定标记（保持同一 `mavsdk::Offboard` 激活会话不断开、不发飞控 `TUNNEL Start`），紧接在同一 BT tick 的 `E2eNode::dispatch` 中调用 `activate_or_begin()` 复位 `optical_loss_since`、切入 `E2eMode::Active` 并通过条件变量立即唤醒 `60 Hz` 线程下发首帧 `BodyRateThrust`。
2. **60 Hz 实时步进与安全边界**：每拍先按当前 `guidance_mode` 单路选取唯一运行超时（全程 `e2e` 使用 `e2e.timeout_ms`，`midcourse_e2e` 使用 `e2e.terminal_timeout_ms`）并校验单调运行时长未超限；同步新帧序号递增的 `PodOpticalState`（未收新帧时不刷新 `optical_stamp_s`）后，若处于 `midcourse_e2e` 正式激活态，则以单调时钟维护 `optical_loss_since`（有效锁定即清零，连续失锁达到 `e2e.optical_loss_timeout_ms` 立即释放任务云台、调用 `clear_offboard()` 切回 `Hold` 并结束会话）；再同步 `timestamp_ms` 严格递增的新 `GcsTarget` 脉冲（不在 `60 Hz` 循环内重复轮询推入缓存 `OwnState`，保持姿态历史环形缓冲与遥测包龄看门狗真实准确）；实时复核有效锁定靶机与本机水平距离，首次 `< e2e.auto_track_distance_m` 时调用 `CameraControlApi::set_task_auto_lock_enabled(true)`；满 `e2e.warmup_duration_ms` 后无扰切换 `set_mode(E2eMode::Active)` 并按四态互斥 `E2eFlightCmdType` 分派 `step()` 输出：`None` 在 `Idle`/`Warmup` 正常推进（`valid = false` 不视作异常）；`BodyRateThrust` 校验 `valid && px4_norm_thrust_valid` 后经 `FlightControlApi::set_body_rate_thrust` 以 `60 Hz` 独占直发（首次切入 Offboard 前连续预发 `3` 帧设定值并采用 `2 s` `OffboardStart` 超时；`FlightControlModule::offboard_loop()` 仅服务两阶段中制导的 `VelocityNed`／`Attitude`，不对 `AttitudeRate` 做后台 `20 Hz` 并发重发）；双轴吊舱正式进入控制后统一保持任务云台通道就绪，在 `tracking_valid() == true` 时调用 `set_task_gimbal_angles(std::nullopt)` 可逆让权给导引头内部跟踪环，失锁确认后自动恢复下发凝视重捕角，仅在人工机械接管、`PassAbortLatched` 或会话结束时永久释放任务云台通道。凡 `step() != Ok`、`cmd_type == Handover`（涵盖 `PassAbortLatched` 改平完成交权与 `EnvelopeHold` 硬包线断路）、推力无效、运行超时、连续失锁超时或飞控异常均在当拍立即释放任务云台并调用 `clear_offboard()`（先核对飞控实际仍处于 `Offboard` 模式再切 `Hold`；武装二次尾追且首拍进入 `PassAbortLatched` 时改走 Offboard 速度保活转二次尾追）。
3. **停机与落盘顺序**：外部中止（含 `E2eNode::onHalted`、`TaskInfo(Stop)`、地理围栏及遥控器平滑接管）时先调用 `stop(/*flush_log=*/false)` 注销飞控高频监听回调、通知并 `join` `60 Hz` 控制线程、释放任务云台通道，以 `< 1 ms` 零断流间隔紧接进入 `clear_offboard()` 完成高速缓减速切 `Hold`，随后再在实时热路径外阻塞调用 `E2eController::flush_deferred_logs()`（`E2eAlgorithm::flush_log()`）确保异步 `.e2elog` 黑匣子完整落盘（急停抢占跳过刷盘，延迟至下次正常停机或析构落盘）。

**契约 D：`OnboardTerminalController` 50 Hz 独立线程与接口调用契约**

1. **后台就绪监测（`Standby`）**：`midcourse_onboard_terminal` 模式在 `MidcourseController` 锁定航迹后通过 `OnboardTerminalHooks::begin_standby` 校验由 `[onboard_terminal].config_dir` 与本机 `pod_model` 解析出的分档 INI（`terminal_strapdown.ini` 或 `terminal_two_axis_gimbal.ini`）中 `seeker_type` 与本机 `SeekerType` 一致（两轴平台通道仅接受 `aisheng-d65` / `aisheng-d75`）并提取平台安装角 `gimbal_mount_pitch_deg` / `gimbal_mount_yaw_deg`，调用 `TerminalAlgorithm::initFromIni(ini_path, 1.0 / control_rate_hz, error)` 并启动独立 `50 Hz` 单调时钟线程（处于 `NotStarted` 态，不输出飞控与云台控制）；每拍以 `own_motion_state()` 构造 `EgoState`（含 `quat_body_to_ned`，仅捷联式强制要求 `omega_body_rad_s` 有效），仅在 `PodOpticalState.frame_sequence` 递增或连接变化时按 `SeekerType` 分别调用 `updateStrapdownSeeker` 或 `updatePlatformSeeker`（艾晟平台通道取基座系框架角与 104 B 协议字节 `22..25` 惯性视线角变化率，无损还原 $\omega_{\text{ned}}$ 后逆旋转至框架系写入 `PlatformSeekerFrame::los_rate_rad_s`，不依赖实机为空的陀螺仪字段），再固定周期调用 `update()` 刷新缓存 `TerminalStatus`。
2. **零跳变交班与独占直发**：满足中制导交班信号、`status.state == NotStarted && status.ready` 与 `midcourse.enter_on_handover == true` 时，中制导释放任务云台引导并保持同一 `mavsdk::Offboard` 会话不断开；`OnboardTerminalNode::dispatch` 调用 `activate()` 唤醒 `50 Hz` 线程原子下发 `setDesiredState(Start)` 与首拍 `update()`，确认进入 `Striking` 后将 `AccelerationCommand` 经 `FlightControlApi::set_acceleration_ned` 独占直发（`FlightControlModule::offboard_loop()` 不对 `AccelerationNed` 做后台并发重发）。任何异常、失败终态或超过 `onboard_terminal.timeout_ms` 均在当拍下发 `Stop`；未武装迎头二次尾追或发生致命故障时调用 `clear_offboard()` 切回 `Hold`。

**契约 E：两阶段迎头失败转二次尾追编排（`AntiUavInterceptNode`）**

1. **行为树结构与信号注入**：含中制导的两阶段分支在根 `Sequence` 下以专用控制节点 `AntiUavInterceptNode` 包裹 `Midcourse` 与对应末制导子节点；`SuicideTaskContext` 维护当前轮次 `attackAttempt`（`1`/`2`）与生效信号 `activeHandoverSignal`，`MidcourseController::begin()` 接收轮次覆盖信号而非静态读取全局配置。
2. **回合间无断流切换与安全红线**：`FlightActionNode` 通过黑板 `failure_retryable` 区分可重攻业务打击失败与不可重攻系统故障。首轮 `handover_ready` 末制导可重攻失败且启用 `midcourse.reattack_following_on_failure` 时，`E2eController` / `OnboardTerminalController` 在退出高频控制线程瞬间先下发当前速度 `set_ned_velocity` 由 MAVSDK `50 ms` 保活线程接管 Offboard（防止 `flush_log()` 刷盘或停线程期间触发 PX4 切 `Hold` 误判人工接管）；`midcourse_px4_terminal` 则必须先经 `Stop` 重发窗口确认飞控复位至 `NotStarted` 后才允许下发保活速度恢复机载 Offboard。随后执行 `UnlockTarget`、恢复目标缺失监测、将轮次信号切为 `following` 并 `resetChildren()` 重入 `Midcourse`（业务判据见 [`SPEC.md#54-中末制导交班与退出清理`](SPEC.md#54-中末制导交班与退出清理)）。

## 7. 编码与依赖

### 7.1 基本规范

- **语言与格式**：C++17，CMake 构建，根命名空间 `plane`；遵循仓库 `.clang-format`（Google Style、
  4 空格缩进、120 列、左侧指针对齐）；头文件顶层禁止 `using namespace`；优先采用直观的普通实现。
- **日志设施与刷新策略**：统一使用 `spdlog`（禁止 `printf` 或 `std::cout`），采用同步写入 + 线程安全
  sink + 单周期刷新线程。`[logging].level` 默认 `info`（支持 `trace`、`debug`、`info`、`warn`、
  `error`、`critical`、`off`）；`[logging].flush_interval_ms` 默认 `1000 ms`（正整数），前台与
  `--no-console` 行为一致；`[warn]`、`[error]` 及 `TaskScheduler::report_finished` 终态摘要后立即执行
  `fflush`（不调用 `fsync`）。
- **统一日志格式**：`plane` 与 `gcs_sim` 共用 pattern `[%Y-%m-%d %H:%M:%S.%e] [%^%l%$] [%t] %s:%# %v`；
  线程 ID 仅输出为 `[%t]`，严禁添加“线程”文字前缀，也不自动打印英文函数名。
- **语言与标识符原名规则**：人工编写的运行日志与业务描述必须使用中文，禁止使用英文句子或自造英文业务键名；
  日志级别保留 `[info]`、`[warn]`、`[error]` 等原始英文标识；API 名、协议名、类型名、枚举值、配置键、
  函数参数名、结构体及其字段名、PX4 参数名（如 `MPC_XY_VEL_MAX`）和第三方库原始 `error` 必须保留原名，禁止翻译。
- **固定显示小数位与负零规则**：日志格式化时经纬度保留 `6` 位小数，高度保留 `1` 位小数，电压、速度、加速度、
  角度、角速度与 `eta_seconds` 保留 `2` 位小数，四元数保留 `4` 位小数，`thrust_normalized` 保留 `3` 位小数；
  显示值舍入为零时统一消除负号（如 `-0.00` 输出为 `0.00`）；对外协议 JSON、遥测、告警详情和业务计算保持原始精度。
- **高频限频与专项日志触发边沿**：
  - 高频接口输入输出日志禁止打印可由日志顺序判断的会话号、调用号或更新号（会话结束日志可保留累计统计）；
  - `initSeekerFromIni`、`initFromIni`（同时触发算法库输出 `[配置]` 参数指纹）与 `updateTarget` 每次调用
    均以 `[info]` 成对记录完整输入、返回值与原始 `error`；等待 N 帧雷达历史期间每 `5000 ms` 记录一次
    `等待中制导雷达历史`；
  - `MidcourseAlgorithm::update` 成对日志仅在**会话首次调用、`1 Hz` 周期、会话首次满足
    `midcourse.handover_signal`、调用失败**四个边沿立即输出（`Velocity` 与带前馈的 `VelocityAcceleration`
    外层均输出 `mode=Velocity` 及 `VelocityCommand{... accel_feedforward_m_s2=[...]|nullopt yaw={mode=None}|{mode=Angle ...}}`，
    `Attitude` 输出 `AttitudeCommand{quat_body_to_ned=[...] thrust_normalized=...}`，失败输出 `<无有效输出>`）；
    每条实际记录且满足配置信号的 `update` 输出后紧随记录 `中制导已具备交接: handover_signal=<handover_ready|following>`；
  - `updateGimbal` 成对日志仅在**会话首次调用、`1 Hz` 周期、云台模式变化（`Hold ↔ AngleTrack`）、丢目标恢复
    有效跟踪暂停后的首拍、调用失败**五个边沿立即输出（含 `pod_angles={yaw_deg=..., pitch_deg=...}` 或 `nullopt`，
    重复失败限频）；
  - BT 持续动作节点每 `5 × tree_update_rate_hz` 次 tick（进入计第 1 次）记录运行进度（运行与结果日志均省略计时和 tick 次数，发生超时仍记录触发阈值）：
    独立指令 `Takeoff`（`AntiUav` 内置 `Takeoff` 不输出该周期进度）、`Land`、`RTL` 输出缓存 `geoPos.height`／`geoPos.altitude`（`1` 位小数，无效记 `位置遥测不可用`）；
    `AdjustHeight` 输出 `geoPos.height` 与目标相对高度；`Mission`（`Waypoint`／`Route`）在未入 `Mission` 及首条进度前输出等待提示，之后输出 `1` 起始航点进度（如 `10/100`）；
    `TerminalGuidance` 输出 `末制导运行中: state=...`；`FlightControlModule` 另在每次 MAVSDK `MissionProgress` 回调时记录 `0` 起始原始字段 `current` 与 `total`；
  - 飞控 `STATUSTEXT` 按 `[info]` 输出 `飞控 STATUSTEXT：type=<类型> text=<飞控原文>`；`GcsTarget` 接受时记录
    `trackId`、`timestamp_ms`、`history_size`、`revision` 与 `geoPos`，忽略时记录原因与原始字段；反无目标 `2 s`
    未更新本地监测以单调时钟判间隔、带时区偏移的墙钟显示上次接收时刻（从未收到记 `从未收到` 与 `timestamp_ms=<无>`）；
    `AgentInfo` 为事件驱动低频消息，成功发布或响应查询时在 `[info]` 记录完整 `payload`；`PodState` 成功发布时仅在 `[debug]` 记录完整 `payload`；末制导除上述 `5 × tree_update_rate_hz` 节点进度外，仅在连接建立、`ready/ready_msg/state` 首次到达或变化、
    交班、首次 `Start`、进入 `Striking/Failed`、超时及 `Stop/NotStarted` 清理时记录（`ready_msg` 低四位诊断翻译中
    位 2 始终附带 `geoPos.height` 或 `不可用`），周期状态与 `50 ms` 重试不逐帧打印。

### 7.2 依赖规范

- 第三方库统一来自 `../../../3rdparty/common`，优先通过 CMake `find_package` 使用本地预编译产物，不得擅自联网下载或更换来源。
- 缺少依赖时必须报告准确库名与查找路径并请求补充，不在工程内自行重实现等价第三方组件。
- CMake 目标依赖传播按头文件暴露边界准确选择 `PRIVATE`、`PUBLIC` 或 `INTERFACE`。
- 中制导、机载末制导与端到端算法分别通过 CMake imported target 直接链接 `libmidcourse_alg.so`、`libterminal_alg.so` 与 `libe2e_alg.so`（打包时按实际 SONAME 自动分发），随包部署并由 `$ORIGIN/lib` 解析加载；工程不引入动态插件框架，也不引入图像或视频库。
- 枚举与字符串转换统一复用项目已有的 `magic_enum`，不重复编写手写映射表。

## 8. 验证与交付

- onboard 的 ARM64 构建中间文件与测试程序位于 `/tmp/onboard_build`；`fleetctl.py` 的测试证据与日志默认位于 `/tmp/onboard_logs/fleet/`（部署暂存目录在 `/tmp` 下创建并在同步后即时回收）；可部署的完整运行包位于仓库 `output/plane/`，部署统一以该目录为来源。
- 部署统一采用全量运行包，可执行程序、`lib/`（核心动态库、`libmidcourse_alg.so`、`libterminal_alg.so`、`libe2e_alg.so*`、`lib/midcourse_algorithm.ini`、`lib/terminal_strapdown.ini` 与 `lib/terminal_two_axis_gimbal.ini`）、启停与服务脚本、`config/plane.ini`、`config/seekers/*.ini`、`config/e2e/`、`config/zenoh.json5` 及全部 `config/profiles/*.ini` 均以本次运行包为唯一来源；不读取、合并或继承板端旧配置，不保留旧版本兼容迁移路径。
- 部署前必须校验完整运行包及配置引用完整性（`deployment.profile` 非空且指向随包预置）；校验失败时不得停止板端现有运行程序。
- 全量同步覆盖全部配置与预置并清理包外遗留文件，仅保护运行目录下的 `logs/`（含 `logs/core/`）；整目录回退备份独立存放，不作为配置来源。
- SITL 部署使用包内预置声明的 UDP 端口与 `tests/fleet.ini` 的 `simulator.host`，必须验证实际端口监听、飞控连接建立及核心遥测更新；串口连接按预置执行。
- 代码或运行配置修改后直接使用 AArch64（ARM64）工具链交叉构建算法库、相关测试程序与完整运行包；除非用户明确要求，无需执行 x86_64 构建或测试，也不得用 x86_64 结果替代交付验证。
- ARM64 测试程序与运行包自动部署到 `tests/fleet.ini` 的 `uav1` 在 `/home/firefly/plane` 验证；动态库解析与 `./plane --deps-check` 必须在板端实际执行。
- 优先运行与改动直接相关的测试（选择规则与命令见 [`TESTING.md`](TESTING.md)）；修改公共接口、配置解析或设备传输链路时，必须运行对应契约或集成测试。
- 硬件、飞控、吊舱或仿真环境不可用时必须明确报告阻塞原因与未执行项，严禁通过删除断言、放宽阈值或静默跳过来宣称通过。
- 交付说明应包含修改内容、实际执行的验证、未验证项与剩余风险；产品行为、架构规则、测试标准或运维方式变化时，分别同步更新 [`SPEC.md`](SPEC.md)、本文、[`TESTING.md`](TESTING.md) 或 [`../README.md`](../README.md)。

## 9. 架构红线

以下变化必须先说明影响、获得明确确认并同步更新架构文档：

1. 从单进程模块化架构改为多进程架构；
2. 替换 Zenoh、`EventBus`（`eventpp`）、PX4/MAVSDK 或 `BehaviorTree.CPP` 主路径；
3. 合并 `Task Scheduler` 与 `Task Execution Engine`；
4. 让 `Task` 包含 `Command` 序列，或让地面站定义机载 BehaviorTree；
5. 让业务模块直接依赖底层算法库内部细节、MAVSDK、Zenoh、GeographicLib 或 `nlohmann-json`；
6. 允许地面站直接下发 NED 速度设定值；
7. 允许机载任务自主触发 `StopMotor`；
8. 允许其他无人机向本机下发 `Task`；
9. 引入模块循环依赖或让适配层反向依赖业务模块；
10. 改变跨工程公共报文或算法 C++ 接口而不评估关联工程兼容性；
11. **严禁任何通信队列、调度仲裁、门控等待、退出清理（含缓减速、末制导 `Stop` 确认、线程落盘或同步 RPC）阻塞或拒绝 `StopMotor` / `Disarm` 紧急指令；`StopMotor` / `Disarm` 在所有场景下必须保持全系统第一优先级。**
12. **禁止在飞控原生自动模式（`Mission` / `Waypoint` / `Route` / `Takeoff` / `RTL` / `Land` / `AdjustHeight` 等非 `Offboard` 模式）下由机载反向强切入 `Offboard` 替飞控兜底平滑减速或姿态控制**；机载受控缓减速仅允许作用于退出 `Offboard` 路径，飞控原生模式的切 `Hold` / 刹停特性问题须交由飞控参数或固件侧解决。
