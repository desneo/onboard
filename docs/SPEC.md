# 产品规格

> 本文定义机载系统必须满足的业务能力、行为规则、降级边界与安全红线。当前随包生效参数以 [`../config/plane.ini`](../config/plane.ini) 为唯一事实来源，构建运维与配置键速查见 [`../README.md`](../README.md)，内部实现与日志规范见 [`ARCHITECTURE.md`](ARCHITECTURE.md)，验收标准见 [`TESTING.md`](TESTING.md)。

## 1. 系统定位与边界

本系统是运行在无人机机载计算平台（Ubuntu 22.04，支持 `x86_64` 与 `ARM64`，首要平台 RK3588）上的自主任务控制中心，核心职责：

- 连接 PX4 飞控并执行解锁、起降、航点航线及 Offboard 飞行控制；
- 维护本机、友机、地面站链路、任务及外部目标航迹状态；
- 接收并执行地面站下发的飞行指令、吊舱控制指令与自主反无人机任务（支持 `midcourse_px4_terminal`、`midcourse_e2e`、`midcourse_onboard_terminal` 两阶段方案与并行 `e2e` 全程端到端方案）；
- 接入导引头控制与遥测，按配置转发导引头原始状态帧；
- 与地面站及友机通信，上报运行遥测、任务状态与诊断安全告警。

职责边界：

- 不实现飞控固件、地面站软件、底层相机驱动及制导核心算法本身；中制导、机载末制导与端到端算法均以可信预编译动态库集成；
- 目标检测与跟踪由导引头硬件独立完成；机载不承担图像采集/预处理、视觉推理、画面叠加或视频推流职责，不依赖视觉模型或媒体运行库。

## 2. 运行环境

- **仿真身份判定**：飞控 UDP 端口位于 `14580`～`14589` 或兼容段 `14280`～`14289` 时判定 `AgentInfo.isSim = true`，自动禁用低电压告警并发送地面站心跳以满足 PX4 GCS 预检；其余连接保持伴随计算机身份。
- **日志轮转与热加载**：主日志写入 `logs/plane.log`（重启追加，单文件满 `50 MB` 按 `plane.1.log`～`plane.5.log` 轮转，保留 `5` 份）；仅 `[logging].level` 支持运行期修改 `config/plane.ini` 自动热加载（非法或不可读保留原级别），其余配置修改须重启生效；常规日志按 `[logging].flush_interval_ms`（必填正整数）周期落盘，`[warn]`/`[error]`、终态摘要及正常退出前立即落盘。
- **行为树调度**：`[behavior_tree].tree_update_rate_hz`（必填正整数，Hz）控制行为树刷新频率。

### 2.1 机群部署与配置校验

- **运行包唯一来源与全量覆盖**：同一机群共用一份完整运行包，`[deployment].profile` 必填且非空；部署前须通过完整性与路径有效性校验，否则禁止停止现网程序。全量覆盖运行文件与配置并清理包外遗留，仅保护 `logs/`（含 `logs/core/`、`logs/e2e/`），不继承板端旧配置（交付细则见 [`ARCHITECTURE.md#8-验证与交付`](ARCHITECTURE.md#8-验证与交付)）。
- **致命退出校验**：按本机已启用非回环网卡 IPv4 与预置 `board_ip` 唯一匹配飞机身份（`pod_local_ip` 不参与匹配）。配置文件/预置不可读、`profile` 缺失为空、飞机 ID 或 `board_ip` 重复、未知配置节/项、必填或数值项非法（所有周期/超时/队列容量/默认安全高度/航线速度/高度容差须为有限正数，`ack_max_retries` 须为非负整数，`alert_voltage_threshold_v` 须为非负有限数）、未匹配或命中多架飞机时，记录原因并在启动飞控与通信前致命退出。
- **通信拓扑**：预置 `[groundstation]` 节仅允许 `ip`（可留空，或逗号分隔多个不重复且异于所有 `board_ip` 的单播 IPv4，拒绝空项与重复项）。机载监听 `board_ip:7447`（TCP），按“地面站按配置顺序优先、其余友机按 IPv4 数值升序（跳过本机）”生成主动连接列表；仅单机且未配地面站 IP 时交由 `config/zenoh.json5` 处理。
- **局部降级边界**：
  - 吊舱控制支持 `tcp://`、`udp://`、`serial://`；TCP/UDP 须配置预先绑在网口上的 `pod_local_ip`（串口不要求）。`pod_local_ip` 缺失、非法或绑定失败仅禁用吊舱控制，置 `PodState.connected = false` 并在 `PodState.fields["控制提示"]` 写原因，不影响飞控与通信；
  - `pod_status_forward_enabled = true` 时 `pod_status_forward_url` 必填合法 `udp://<单播IPv4>:<端口>` 或 `serial:///绝对路径:<波特率>`（配置非法拒绝启动）；运行期目的端不可达仅降级并每 `1 s` 重试，不影响其他模块。

### 2.2 开机自启和故障恢复

支持板端自启服务安装/卸载与前后台切换：安装自动设置 `Asia/Shanghai` 时区（失败警告继续）、开机满 `10 s` 自启、崩溃后 `5 s` 重启（`60 s` 内最多 `5` 次，超限进入失败状态需人工恢复）并配置全局 core 转储至 `logs/core/`；主动停止服务取消待执行重启且保留下次开机自启。运维命令与脚本文档见 [`../README.md#安装开机自启服务`](../README.md#安装开机自启服务)。

## 3. 飞控与状态

### 3.1 飞控连接

- 支持 UDP 与串口连接 PX4（心跳超时由 `[flight_control].heartbeat_timeout_ms` 配置），监测建连、断连与重连，屏蔽底层通信细节。
- 建连后按 `[flight_control].telemetry_rate_hz` 请求核心运动遥测（`position`、`velocity_ned`、`attitude_euler`；高响应机载制导分支下 `attitude_euler` 按 `max(telemetry_rate_hz, high_rate_attitude_hz)` 请求），重连或失败自动重试；着地与空速保持低频请求，并停发未使用的冗余高频流。飞行模式优先采用高响应 `CURRENT_MODE` 通道（`3 s` 有效期内屏蔽低频迟到 `HEARTBEAT`），超时或不支持时无缝回退 `HEARTBEAT`。
- 实机启用 `[flight_control].gps_time_sync_enabled`（默认 `true`，`isSim = true` 仿真模式强制禁用）时，建连在冗余流裁剪后按 `1 Hz` 保留 `GPS_RAW_INT` 校验 `fix_type >= 3`（3D Fix）并按 `[flight_control].gps_time_sync_rate_hz`（`1`～`10 Hz`，默认 `5 Hz`）请求 `SYSTEM_TIME`。**仅在飞控已上报有效解锁/着地遥测且处于地面、已上锁、无活动任务或控制指令的待命态**，经合法 UTC 范围与连续 `3` 帧单调一致性校验（遇时间回退或突跳自动重置基线重预热，不锁死）后，以非阻塞 Unix Datagram 投递至 `[flight_control].gps_time_sync_sock_path`（默认 `/run/chrony/plane-gps.sock`），由板卡 `chronyd`（禁用外部 NTP，`poll 1 filter 10` + `makestep 0.5 3` + `rtcsync`）完成开机对齐与频偏驯服；任务启动、解锁或离地立即停止投递（安全落地重新上锁回到空闲态后自动恢复），正常更新（首次投递、偏差收敛、`60 s` 周期心跳与恢复）及暂停/失星/跳变/投递失败原因均写入运行日志。
- 建连后缓存 `MPC_XY_VEL_MAX`、`MPC_Z_VEL_MAX_UP`、`MPC_Z_VEL_MAX_DN`、`MPC_ACC_HOR_MAX` 四项 PX4 参数并输出诊断日志（断连失效、重连重读，不覆盖中制导算法限值）；持续采集飞控 `STATUSTEXT` 原级原文写入日志。

### 3.2 飞机状态

维护本机与友机最新状态（新样本立即覆盖旧值）：WGS84 经纬高（`altitude` 海拔与 `height` 相对起飞点高度）、姿态欧拉角（Roll/Pitch/Yaw）、NED 速度与空速、电池电压、飞行模式、离地状态（`inair`）及飞控连接状态（`fcLinkState`）。友机在线仅以 Zenoh liveliness（`plane/liveliness/*`）为准，状态报文不续期，仅在上线/下线/恢复时记日志。

### 3.3 状态上报

- 按 `[system].state_report_period_ms` 向地面站与友机周期发送本机 `VehicleState`；
- 向地面站周期上报 `TaskState`（无任务时 `status = "None"`，独立 `Command` 不产生 `TaskState`）；
- 以 `station/liveliness/{stationId}` 作为地面站链路在线唯一依据（任一上线即连通，最后一下线即断开，业务报文不续期）。

## 4. Command 与 Task

### 4.1 控制模型

- **单一活动控制项、最新优先与急停第一优先级**：任意时刻最多执行一个 `Task` 或独立 `Command`，无等待队列；新请求到达立即中止当前执行并切换最新内容。人工接管优先终止当前执行，清理完成后允许新请求启动。**`StopMotor` 与 `Disarm` 在全系统所有场景下具有第一优先级**，不受起飞前自检、地理围栏、航点完成核对窗、人工接管清理时间窗、高速缓减速、PX4 末制导 `Stop` 确认等待、E2E 日志刷盘或通信主工作线程阻塞影响，收到后立即无条件打断现行控制与清理并优先下发飞控。
- **起飞前自检互斥**：`SelfCheck` 仅在空闲时执行；自检期间拒绝新普通指令与任务，仅人工接管、`Disarm`、`StopMotor` 可抢占。
- **会话级去重**：同会话内按 `(senderId, messageId)` 去重（`TaskInfo`/`Command` 与单次 `PodCommand` 各自保留最近 `1024` 条），重传仅补发 `Ack`。

### 4.2 基础指令

支持：`Arm`、`Disarm`、`Takeoff`、`Land`、`RTL`、`Waypoint`、`Route`、`Hover`、`StopMotor`、`SelfCheck`。

- **内部控制与安全边界**：NED 速度、NED 加速度、姿态/推力与机体角速率/推力 Offboard 仅限机载内部使用，禁止地面站直接下发（中制导设定值 `50 ms` 保活重发，E2E `60 Hz` 直发，机载传统末制导按 `[onboard_terminal].control_rate_hz` 直发）。`StopMotor` 仅允许地面站人工触发，机载任务严禁自主触发。
- **Offboard 退出高速受控缓减速**：仅在各制导分支（中制导、PX4 末制导退场、E2E、机载传统末制导）退出 `Offboard` 准备切 `Hold` 时（含正常结束、失败、中止、地理围栏触发及被 `Hover`/`RTL`/`Land`/新任务抢占）生效——若飞机在空中且水平速度、垂向速度或姿态倾角任一项超过 `[flight_control].smooth_hover_enter_*` 阈值，机载先在 `Offboard` 以 `20 Hz` 双边钳位速度斜坡执行受控定高缓减速（按 `smooth_hover_decel_xy_m_s2`、`smooth_hover_decel_descent_m_s2`（下降拉起）与 `smooth_hover_decel_climb_m_s2`（爬升缓刹）平滑收敛至 `0`，保持初始航向），待全部指标低于 `smooth_hover_exit_*` 并连续稳定 `smooth_hover_settle_ms`（或达 `smooth_hover_max_duration_ms` 保护上限）后再切 `Hold`；已低速平稳时 `0 ms` 直通切 `Hold`。`Mission`/`Waypoint`/`Route`/`AdjustHeight`/`Takeoff` 等飞控原生非 `Offboard` 自动模式收到 `Hover` 或中止切 `Hold` 时，直接下发 `Hold` 交由飞控自身平滑处理，机载不反向切入 `Offboard`。缓减速期间遇人工接管立刻退出并保留飞手模式（严禁发 `Hold`），遇 `StopMotor`/`Disarm` 无锁即时打断让路；不借道 `ALTCTL` 定高模式。
- **实际状态判成与超时**：完成均以飞控实际遥测为准。`Arm`/`Disarm`/`Takeoff`/`Land`/`RTL` 断链期间保持运行（不得凭清零状态误判成功），确认断链重连（连接代次变化）或超时判败。`Takeoff` 未指定高度取默认安全高度，须经 `Takeoff` 模式、确认 `in_air` 并切回 `Hold` 才完成。普通动作受 `[behavior_tree].node_timeout_ms` 约束；`Route` 巡航与末制导不受此上限约束，`E2e` 受专属超时约束。
- **`Route` 前置高度调整**：未在空中先自动解锁起飞至默认安全高度；首航点相对高度必须 `> 0`（`<= 0` 直接失败），随后在当前水平位置用临时非穿越航点（速度 `[flight_control].route_speed_m_s`）调至首航点高度。切回 `Hold` 后超过 `2000 ms` 仍未进入 `[behavior_tree].height_adjust_tolerance_m` 容差则判败；因未入或已出 `Mission` 失败时不额外发 `Hold`。
- **航点/航线异常监测**：下发前须确认飞控已连接、已解锁且在空中；启动后须在 `[behavior_tree].mission_start_timeout_ms` 内进入 `Mission`（已直接完成除外）。运行中断链/重连、意外上锁、离地丢失、航点总数异常变化，或未完成即切出 `Mission`（切手飞/非预期 `Hold` 由人工接管优先处理，异常切 `Hold` 留 `1500 ms` 兜底判败，正常完成切 `Hold` 设 `1200 ms` 遥测核对窗）均立即判败，失败详情含实际模式/解锁/离地/进度及最近 `Warning+` `STATUSTEXT` 原文，上报 `command_finished`（`Failed`）与 `command_dispatch_failed`。
- **`SelfCheck` 起飞前自检**：单播触发，要求飞控已连接且有效遥测确认在地面、已上锁、模式为 `Posctl`/`Altctl`/`Stabilized`/`Manual`；依次普通解锁与普通上锁（每步最多等 `3 s` 确认）。异常或停机时仅在同连接确认仍在地面且未接管时尝试恢复上锁，返回 `SelfCheckResult`（无法确认上锁须明确标注）。跨端格式见 [地面站与机载交互流程：起飞前自检](../../common/docs/groundstation-onboard-flow.md#起飞前自检)。

### 4.3 任务

- `Task` 仅表达意图（不含指令序列/行为树），只接受地面站下发（拒友机），返回 `Ack`，支持按匹配 `taskId` 中止。`TaskInfo(Stop)` 中止处于 `Takeoff` 等非 `Offboard` 空中/起飞阶段的任务，或新 `Task` 替换处于 `Mission`/`AdjustHeight`/`Takeoff` 等非 `Offboard` 空中/起飞阶段的旧执行时，机载在未触发人工接管且非急停抢占前提下直接下发 `Hold` 交由飞控平滑悬停。
- 仅支持 `taskCode = "AntiUav"`，不支持类型立即返回不可用并结束。
- 任一步骤失败不得继续后续步骤，立即上报一次 `TaskState(status = "Failed")`（含 `taskId` 与已知行为树/节点），随后恢复周期上报 `"None"`。

### 4.4 人工接管

- **触发判定**：以 PX4 飞行模式为唯一接管真源（每次连接以首个有效模式建基线，飞前处于 `Position` 可正常启动）。自动执行中出现以下任一切换立即中止：
  - 切入任意手飞/半自动模式：`Position`（`Posctl`）、`Stabilized`、`Altitude`（`Altctl`）、`Manual`、`Acro`、`Rattitude`；
  - 非预期切入 `Loiter`（`Hold`）；
  - 非 `Mission` 且非机载主动 `RTL`/`Land` 期间切入 `ReturnToLaunch`/`Land`（主动 `RTL` 落地切 `Land` 豁免，`Mission` 期间切 `RTL`/`Land` 交航点节点判败）；
  - `Offboard` 激活后切出到任意非 `Offboard` 模式，或 `OffboardStart` 成功后 `1500 ms` 内未观测到 `Offboard`。**同一控制节点内**异常脱离 Offboard 禁止自动重发 `OffboardStart` 抢权；跨轮次二次尾追在未接管且飞控仍处 `Offboard` 时允许重建机载 Offboard 会话。
- **正常 `Hold` 豁免**：机载主动 `Hold` 与起飞完成自动切 `Hold` 豁免；航点完成后的 `Hold` 在核对窗内核对完成遥测并暂停后续自动下发（期间切手飞立即中止，超时判接管）。
- **单次中止与上报**：同次执行只中止一次，立即停止飞控指令、唤醒取消在途等待并停止本地 Offboard 重发，**保留飞控实际模式（不主动切 `Hold`）**；后续拨杆或重传旧报文不恢复旧执行。上报 `Alert(manual_takeover)` 与 `TaskState(Aborted)`（跨端交互见 [人工接管](../../common/docs/groundstation-onboard-flow.md#人工接管)）。
- **遥控器通道安全平滑接管（可选，默认关闭）**：由 `[flight_control].rc_smooth_takeover_enabled`（默认 `false`）启用，复用遥控器通道 `rc_smooth_takeover_channel`（默认三段式通道 `7`）从 `1 → 0` 的稳定下降沿（施密特滞回 `rc_smooth_takeover_high_us = 1700` / `rc_smooth_takeover_low_us = 1300` + 去抖 `rc_smooth_takeover_debounce_ms = 60`）触发安全平滑退出，解决高速 `Offboard` 下直接切 `Altctl` 易炸机问题：
  - **防误触与地面调试**：建连/重连或 RC 丢控恢复后的首个稳定值仅建基线不触发；无效通道值（`chancount` 不足、`0`、`65535` 及 `[800, 2200]` 范围外）忽略；启用时建基线与每次开关稳定切换均记录 `[info]` 日志（含三段档位 `Low`/`Mid`/`High`、逻辑态与 `pwm_us`）便于地面调试；开关停在 `0` 位时不拒绝启动新任务，但在启动 `AntiUav` 时记 `[warn]` 提示。
  - **全模式分流与竞态优先级**：空闲态或正在执行 `StopMotor`/`Disarm` 时忽略；机载 `Offboard` 分支中止任务并走现有高速受控缓减速切 `Hold`；`midcourse_px4_terminal` 节点中止任务（禁止二次尾追）并按协议重发 `TUNNEL Stop` 等待飞控内部平滑复位 `NotStarted`（最长 `stop_timeout_ms = 4000 ms`，等待中若转入 `Failed` 立即补发 `Stop` 促其复位；若期间飞手切模式开关硬接管，仍等待 `NotStarted` 或满 `4000 ms` 且严禁发 `Hold`），确认复位后复用 `clear_offboard()` 收尾切 `Hold`；非 `Offboard` 空中自动模式中止并直接切 `Hold`（严守不反向切 `Offboard` 红线）；`SelfCheck` 中止并尝试恢复上锁。模式开关硬接管与 `StopMotor`/`Disarm` 急停始终保有更高优先级；平滑清理完成后拦截排队旧请求并沿用 `manual_takeover` 告警类型与 `Aborted` 终态上报。

## 5. 反无人机任务

`"AntiUav"` 按本机离地状态（未在空中先自动解锁起飞）与 `[anti-uav].guidance_mode`（非热加载，非法值拒绝启动）编排：

| `guidance_mode` | 执行序列 | 末端控制机制 |
| --- | --- | --- |
| `midcourse_px4_terminal` | `[Arm/Takeoff] → WaitTarget → Midcourse → TerminalGuidance` | 中制导 + 两轴云台引导 + 交班 PX4 内部末制导（`TUNNEL` 监控） |
| `midcourse_onboard_terminal` | `[Arm/Takeoff] → WaitTarget → Midcourse → OnboardTerminal` | 中制导 + 后台 `NotStarted` 评估 `ready` + 同 Offboard 零跳变切机载 NED 加速度打击 |
| `midcourse_e2e` | `[Arm/Takeoff] → WaitTarget → Midcourse → E2e` | 中制导 + 后台 `60 Hz` `Warmup` 预热 + 同 Offboard 零跳变切 `Active` 角速率推力打击 |
| `e2e` | `[Arm/Takeoff] → WaitTarget → E2e` | 无需攒历史帧，直接进入 `E2e` `Warmup → Active` `60 Hz` 全程端到端闭环打击 |

### 5.1 目标门控与超时

- **候选锁定**：指定 `targetTrackId` 则锁定该航迹；未指定时仅允许自动锁定唯一候选，多候选立即失败。
- **本次任务帧累计**：`[midcourse].target_history_size`（必填 `5`～`30`）定义单航迹缓存帧数与中制导初始化所需帧数 `N`。有效帧 = `TaskInfo(Start)` 随带有效 `targetHistory`（最多 `20` 帧）+ 启动后新到达的锁定航迹严格递增 `GcsTarget`（未随任务下发的旧缓存不参与；起飞期间新帧正常累计）。
- **首帧门控与初始化超时**：`"WaitTarget"` 至少需要 `1` 帧有效未超时目标帧。两阶段进入 `"Midcourse"` 攒齐 `N` 帧后以 `startPos` 初始化；不足 `N` 帧最长等待 `[midcourse].init_timeout_ms`。全程 `"E2e"` 无需攒 `N` 帧，直接取最新有效目标启动。
- **目标连续无更新超时**：`[midcourse].target_timeout_ms`（必填正整数）约束 `"WaitTarget"` 与 `"Midcourse"` 连续无有效更新上限（起飞阶段豁免）。每接受一帧锁定航迹新数据重置计时；严格超过阈值在下一拍立即判任务失败并清理（重复/乱序/他轨不续期，失败后恢复来数不重启旧任务）。进入 `"E2e"` 或 `"OnboardTerminal"` 后雷达断更不直接判败，改由末端机制管控。

### 5.2 导引头与中制导初始化

- **导引头映射与校验**：`jielian_a2416a` 为固定光轴捷联（不读导引头参数 INI）；`aisheng-d75`、`aisheng-d65`、`zhongke_d80` 为两轴导引头，须配置 `[deployment].seeker_config_dir` 并校验 `<pod_model>.ini` 必填参数完整（参数明细见 [`../README.md#导引头静态硬件参数`](../README.md#导引头静态硬件参数)）。未知、留空或通用 `two_axis` 的 `pod_model` 进入 `"Midcourse"` 首拍立即失败（不等攒齐 `N` 帧）。
- **中制导算法配置**：主配置拒绝 `[midcourse_algorithm]` 节，机载不以飞控参数缓存覆盖算法限值；由 `[midcourse].algorithm_config_file` 指定共享 INI（显式配置时启动期校验），算法内部末端确认固定关闭。
- **前置末制导状态非门槛**：中制导启动不以 PX4 末制导状态为门槛，缺失、过期或非 `NotStarted` 仅告警并继续启动。

### 5.3 中制导控制与两轴云台引导

- **固定周期解算与设定值**：收齐 `N` 帧后按 `1.0 / tree_update_rate_hz` 逐拍解算。`Velocity`/`VelocityAcceleration` 档下发纯 NED 速度与航向（无期望航向保当前航向，不下发加速度前馈）；`Attitude` 档下发姿态四元数与 `[0, 1]` 推力。第 `N+1` 帧前允许悬停；算法预测宽限期后至 `target_timeout_ms` 前执行算法保持指令。
- **故障与降级边界**：导引头型号不支持、初始化/解算/增量更新失败、输出非法或飞控下发错时整个任务失败并清理；两轴云台解算/姿态缺失/输出非法或展示遥测读取失败仅限频告警并暂停本拍云台角度，不中断飞控。
- **两轴云台引导**：中制导期间无人工机械接管且未有效跟踪（无有效遥测或 `跟踪有效 = false`）时，每拍按“右偏航正、上俯仰正”下发任务级 `SetAngles`（不退出自动锁定）；`跟踪有效 = true` 时暂停引导并清除待发角度，丢目标立即恢复；吊舱反馈超 `state_timeout_s` 失效或保持态时清待发角度，不发回零/零速。
- **中制导遥测**：产生有效解算后按 `[camera].pod_state_report_hz` 上报 `MidcourseState`；交班或退出立即清空停发。

### 5.4 中末制导交班与退出清理

- **自动锁定触发与撤销**：`[midcourse].handover_signal`（`handover_ready` 或 `following`，非热加载）首次为 `true` 时声明一次自动锁定（后续持续或再次为 `true` 不重复声明）：立即执行 `AutoLockTarget`，未确认或后续失效时每 `250 ms` 重试（艾晟以 `自动锁定已启用 = true` 确认；捷联以队列排空且 `自主识别已启用 = true` 确认，锁定态或 `< 1000 ms` 短暂失锁抖动期间不重发，持续未跟踪满 `1000 ms` 仅补发单帧 `0x5F` 保活而不重发 `0x3F`，断链重连后若仍保持 `自主识别已启用 = true` 且 `跟踪有效 = true` 则直接复认不打断锁定；中科以 `跟踪有效 = true` 确认；满 `1 s` 未确认按 `1 Hz` 限频告警，不直接判败）。
  - 人工 `SetRate`/单轴归零/地面站 `SetAngles` 记为本会话人工机械接管，停止后续任务云台角度引导（发生在首次信号前不阻止稍后触发一次自动锁定）；
  - 自动锁定触发后的人工点选、人工机械控制、关闭检测、打开电锁、实际触发焦段翻转的长短焦切换或 `UnlockTarget` 撤销本次任务自动锁定期望且不再恢复（中制导未有效跟踪期间的任务 `SetAngles` 不撤销）。
- **同拍三步顺序与 PX4 交班条件**：`midcourse_ready == true` 的控制拍严格按“① 首次请求自动锁定 → ② 下发最后一帧中制导设定值 → ③ 检查末制导就绪条件”执行（留在中制导再注入新雷达量测）。`midcourse_px4_terminal` 交班要求：`midcourse_ready == true` + 当前飞控连接状态距今 `<= [px4_terminal].status_validity_ms` + `ready == true`（唯一依据，`ready_msg` 低 4 位仅诊断记录并附带 `geoPos.height`，保留位非零或不一致仅告警不拒收）+ `state == NotStarted`。
- **交班开关与 PX4 打击监控**：`[midcourse].enter_on_handover = false` 时仅提示并继续中制导；`= true` 时同拍结束云台角度引导（保持自动锁定维持）、停发机载 Offboard 重发（保持 PX4 Offboard 模式）、进入 `"TerminalGuidance"` 并以 `50 ms` 重发 `Start`。超 `[px4_terminal].start_timeout_ms` 未进 `Striking` 判败；进入 `Striking` 后，超 `[px4_terminal].status_timeout_ms` 无状态更新、上报 `Failed`、异常退回 `NotStarted` 或连接代次变化立即判败。PX4 失锁平滑改平期间须保持上报 `Striking` 且不自切模式，仅在平滑结束并彻底停控后才上报 `Failed`（底层协议见 [机载与 PX4 末制导交互协议](../../common/docs/onboard-px4-terminal-guidance.md)）。
- **迎头失败自动二次尾追**：`[midcourse].reattack_following_on_failure`（默认 `false`，非热加载）开启且首轮以 `handover_ready` + `enter_on_handover = true` 交班后，发生可重攻业务失败时自动切回 `"Midcourse"` 以 `following` 重攻一次（最多 `1` 次；首轮即 `following`、中制导失败、飞控断连/代次变化、人工接管或第 2 轮失败均直接结束）：
  - **可重攻判据**：`midcourse_px4_terminal` 为 `Failed`、`start_timeout_ms` 超时、`Striking → NotStarted`（`status_timeout_ms` 断流不可重攻）；`midcourse_e2e` 为激活失锁、`PassAbortLatched`、`optical_loss_timeout_ms`、`terminal_timeout_ms`；`midcourse_onboard_terminal` 为激活失锁/未进 `Striking`（非 `InvalidInput`）、`Failed(TargetLost/SeekerTimeout)`、`onboard_terminal.timeout_ms`。
  - **回合间清理序**：① `midcourse_px4_terminal` 先按 `50 ms` 重发 `3` 次 `Stop` 并等待确认 `NotStarted`（清理前非 `NotStarted` 最长等 `stop_timeout_ms`，已为 `NotStarted` 走 `200 ms` 短窗；超时禁止恢复 Offboard 直接判败），确认后发当前速度保活（允许跨轮次重建机载 Offboard）；机载末端分支先发当前速度保活再停末制导线程（含 E2E 刷盘）并恢复本地目标缺失监测；② 下发 `UnlockTarget` 避免掉头期间误锁杂波；③ 信号切 `following`、轮次置 `2` 重入 `"Midcourse"`。
- **退出清理顺序**：任务停止、替换、异常或进程退出严格按序执行：① `midcourse_px4_terminal` 先按 `50 ms` 重发 `3` 次 `Stop` 等待新 `NotStarted` 确认（清理前非 `NotStarted` 最长等 `[px4_terminal].stop_timeout_ms` 覆盖飞控 `3 s` 平滑；已为 `NotStarted` 走 `200 ms` 短窗，除非中途见到非 `NotStarted`）；② 仅在本次任务曾触发自动锁定时下发 `UnlockTarget` 并清理中制导会话；③ **仅在 `Stop` 已确认复位且飞控实际仍处 `Offboard` 模式时**停止 Offboard 切 `Hold`（`Stop` 确认超时仅清理本地 Offboard 状态并告警，**严禁强切 `Hold`**；人工接管保留飞控实际模式，不主动切 `Hold`）。

### 5.5 端到端（E2E）制导与退出清理

- **配置与导引头校验**：`e2e`/`midcourse_e2e` 启动期校验 `[e2e].config_file` 含 `[e2e]` 节；首拍要求 `pod_model` 受支持且与 `[e2e].seeker` 一致、本机位置有效，否则立即判败。黑匣子落盘 `<log_dir>/e2e/*.e2elog`。
- **预热与 `60 Hz` 闭环**：全程 `e2e` 以当前本机 WGS84（`altitude` 基准）锁存 NED 原点、设置 `[e2e].v_max_m_s`（`18.0`～`65.0 m/s`），悬停 `Warmup` 满 `[e2e].warmup_duration_ms` 后预发设定值切入 `Active`（`OffboardStart` 超时 `2 s`）；`midcourse_e2e` 在 `"Midcourse"` 首拍后台静默预热（不干预飞控/云台/距离自锁，不计末端超时与失锁），满足信号 + `跟踪有效 = true` + 预热满窗后无缝激活 `Active`（激活拍二次复核光学跟踪）并起算 `[e2e].terminal_timeout_ms` 与失锁保护。
- **距离触发自锁与双轴凝视**：全程 `e2e` 运行期首次满足靶机水平大地线距离 `< [e2e].auto_track_distance_m`（目标未超 `target_timeout_ms`）时触发一次 `AutoLockTarget`（距离拉大不取消）。两轴且 `[e2e].gaze_assist_enable = true` 时：独立 `Warmup` 未锁定转至 `[e2e].caged_pitch_deg`（`[-90, 90]`）；`Active` 未锁定按算法凝视建议引导捕获/重捕（曾锁失锁需满 `state_timeout_s` 且斜距 `> 10 m`），`跟踪有效 = true` 时暂停让权；人工机械接管、`PassAbortLatched` 或退出时永久释放云台通道。
- **超时、越点改平结束与退出清理**：全程 `e2e` 受 `[e2e].timeout_ms` 约束，`midcourse_e2e` 受 `[e2e].terminal_timeout_ms` 与连续失锁 `[e2e].optical_loss_timeout_ms` 约束。`Warmup` 阶段算法返回 `cmd_type = None`（`valid = false`）属正常推进；未武装二次尾追时进入 `PassAbortLatched` 过渡期继续下发阻尼改平并释放云台，直至算法内部确认改平稳定或达兜底时长主动输出 `cmd_type = Handover` 交权。凡算法返回 `cmd_type = Handover`（涵盖越点改平完成、硬包线断路或任意 `step != Ok` 故障强制交权）、推力无效、超时、断连或下发失败，均立即释放云台、停线程、阻塞 `flush_log()` 落盘、按需 `UnlockTarget`，并在实际处于 `Offboard` 时退出切 `Hold`（不发 PX4 `TUNNEL Stop`）。

### 5.6 机载传统末制导（`onboard_terminal`）与退出清理

- **配置与型号约束**：主配置拒绝 `[terminal_algorithm]` 节；按 `pod_model` 从 `[onboard_terminal].config_dir` 自动选取 `terminal_strapdown.ini` 或 `terminal_two_axis_gimbal.ini`（两轴通道仅支持具备惯性视线角速度的 `aisheng-d65`/`aisheng-d75`），进入 `"Midcourse"` 首拍二次校验 `seeker_type` 一致，不匹配立即判败。
- **后台监测与闭环打击**：独立线程按 `[onboard_terminal].control_rate_hz`（`1`～`500 Hz`）运行，飞控姿态遥测自动提频至 `max(telemetry_rate_hz, high_rate_attitude_hz)`（默认 `100 Hz`，捷联强依赖 `omega_body_rad_s`，艾晟两轴不强依赖）。满足中制导信号且 `state = NotStarted && ready = true` 时按 `enter_on_handover` 决定保持中制导或原子切入 `"OnboardTerminal"` 直发 NED 加速度（激活拍二次校验光学锁定）。
- **失败与退出清理**：进入 `"OnboardTerminal"` 后取消本地 `2 s` 目标缺失提示并起算 `[onboard_terminal].timeout_ms`。激活失败、算法 `Failed`（`TargetLost`/`SeekerTimeout`/`InvalidInput`）、异常退回 `NotStarted`、超时、断连、必需遥测无效或下发失败时，立即向算法发 `Stop`、按需 `UnlockTarget`，并在实际处于 `Offboard` 时退出切 `Hold`（人工接管保留飞控模式；不发 PX4 `TUNNEL Stop`）。

## 6. 吊舱控制与目标管理

### 6.1 相机与吊舱控制

- **型号能力与镜头默认策略**：四款型号能力矩阵、坐标约定与北向指令语义见 [地面站与机载交互流程：吊舱控制](../../common/docs/groundstation-onboard-flow.md#吊舱控制) 与 [`POD_PROTOCOLS.md`](POD_PROTOCOLS.md)。`SetRate` 超过 `500 ms` 无新输入自动停车；艾晟 D75/D65 建连或断线/超时重连收到首份有效遥测时自动切短焦（广角）作为默认工作镜头，运行期地面站手动切长焦后保持人工选择（启动 `AntiUav` 不强行切回）。不支持指令通过 `PodState.fields["控制提示"]` 反馈原因。
- **自动锁定退出边界**：自动锁定模式下，人工点选、人工机械控制（连续 `SetRate` 仅首帧退一次）、关闭检测、打开电锁与实际触发焦段翻转的长短焦切换先退出自动模式再执行（人工长短焦切换同步撤销任务自动锁定维持）；单独开启检测、关闭电锁、同焦段幂等切换与中制导未锁定期间的任务 `SetAngles` 不退出自动模式。
- **遥测断流与原始帧转发**：`PodState` 按 `[camera].pod_state_report_hz` 上报；连续 `1 s` 无有效遥测置 `connected = false`、清空过期测量并自动重连。启用原始状态帧转发时仅按序转发校验通过的原始帧（UDP 单帧单报、串口 `raw 8N1` 无流控），拥塞丢旧保新并每 `1 s` 重试，不影响主控制。

### 6.2 目标管理

- 接收公共 `GcsTarget`（`geoPos.altitude` 为唯一 WGS84↔NED 高度基准，机载不做雷达坐标转换、平滑或视觉定位），同 `trackId` 仅接受 `timestamp_ms` 严格递增帧，按 `target_history_size` 保留历史。
- **本地目标缺失诊断**：`"AntiUav"` 创建成功后（含起飞阶段；进入 `"E2e"` 或 `"OnboardTerminal"` 后取消；无任务/独立指令不提示），启动满 `2 s` 后连续 `2 s` 无所需航迹更新时每 `2 s` 记一次本地日志（含上次接收墙钟/原始 `timestamp_ms` 或“从未收到”及单调缺失时长），仅写本地日志不改变超时与告警。

## 7. 通信

对外 JSON、遥测、告警与业务计算保持原始精度。`config/zenoh.json5` 关闭 UDP 组播发现，保留 peer/gossip，单次 TCP 主动建链超时 `2000 ms`。跨端信封、去重与报文定义见 [地面站与机载交互流程](../../common/docs/groundstation-onboard-flow.md)。

### 7.1 地面站

- 机载对入站 `TaskInfo`、`Command` 及单次 `PodCommand` 回发 `Ack`（`SystemParam` 校验 `safeHeight_m > 0` 且无 `Ack`/去重），上报 `VehicleState`、`TaskState`、`PodState`、`MidcourseState`、`SelfCheckResult`、`Alert`；接收友机 `VehicleState` 校验 `planeId == senderId` 且非本机。`VehicleState.inair` 为布尔值（缺省按 `false`，非布尔拒收）。
- **雷达航迹适配与友机过滤（`gcs_sim`）**：独立进程 `gcs_sim` 默认监听 UDP `0.0.0.0:7790`，只消费 `type = "radar_tracks"`（`schema_version = 1`，容忍附加字段），仅发布 `state = "confirmed"` 航迹（空列表或全 `coasting` 合法）。基于 `3 s` 有效期内友机 `VehicleState` 按 NED 速度外推至扫描时刻，以三维 `50 m` 门限做全局一对一匹配剔除友机后尽力发布 `GcsTarget`；友机未出现在雷达帧不阻塞，但无友机状态或存在过期友机状态时整帧暂停转发，每 `5 s` 至多打印一次接收统计。

### 7.2 节点信息与主动查询

按“先订阅与注册查询服务，再声明 `plane/liveliness/{planeId}`”顺序上线；启动或发现节点上线/重连时广播 `AgentInfo`（校验入站 `agentId == senderId`），支持 `queryToAgent/{agentId}/AgentInfo` 主动查询（格式见 [节点上线与查询](../../common/docs/groundstation-onboard-flow.md#节点上线与查询)）。

### 7.3 无人机间

第一版本支持最多 `8` 架无人机参与机间通信，支持 `VehicleState` 交换、单播 `sendToPlane/{planeId}` 与 `sendToAll`（无线通信优先单播承载）。

### 7.4 可靠性

入站控制报文回发 `Ack` 并按最近 `1024` 条去重（接收队列上限 `[communication].rx_queue_max`）；发往 `sendToStation` 一律尽力发送，`[communication].ack_timeout_ms` 与 `ack_max_retries` 仅约束非 `sendToStation` 主题可靠重传；实时状态与目标航迹允许丢失，以最新帧为准。

### 7.5 诊断信息上报

机载向 `sendToStation` 发送 `Alert { type, detail }`（中文描述，保留飞控原文、级别、API 名与字段原名），覆盖 13 类 `type`：

| `type` | 触发时机与上报内容 |
| --- | --- |
| `low_voltage` | 实机飞控已连接且电池电压低于 `[safety].alert_voltage_threshold_v`。 |
| `manual_takeover` | 自动执行期间切入人工接管模式导致中止（同次执行仅报一次）。 |
| `geofence_triggered` | 启用 `[geofence]` 时启动前拒绝超限任务/指令，或自动执行期间相对高度超过 `geofence.max_height_m` 导致中止。 |
| `command_dispatch_failed` | 非 `SelfCheck` 独立指令被拒（含自检互斥）或执行失败（含超时与航线异常）。 |
| `flight_control_status_text` | 飞控 `Info+` `STATUSTEXT` 原级原文（过滤 `Debug`；同级同文 `5 s` 去重，重连重置）。 |
| `command_started` / `command_finished` | 独立指令（含 `SelfCheck`）仲裁通过启动时 / 完成、失败或中止时上报（含 `commandId`、类型与原因）。 |
| `task_started` / `task_finished` | 任务启动时 / 完成、失败、停止、替换或接管结束时上报（含 `taskId`、终态、已知行为树/节点与原因）。 |
| `flight_control_command_started` / `flight_control_command_failed` | 低频飞控操作发起前 / 失败，或 Offboard 设定值连续发送首次失败及原因变化。 |
| `flight_control_state_changed` | 飞控连接/断开/恢复及模式、解锁、离地状态变化（首份有效状态按当前态上报）。 |
| `offboard_send_recovered` | Offboard 设定值从连续失败恢复成功时上报一次。 |

同次执行严格“先报一次开始、再报至多一次结束”；待发 `Alert` 队列上限 `256` 条（满淘汰最旧并记日志，尽力发送不持久化）。

## 8. 系统参数与安全

- 维护默认安全高度 `[system].safe_height_m`，支持配置加载与运行期 `SystemParam` 动态更新；
- 实机飞控已连接且电压低于 `[safety].alert_voltage_threshold_v` 时发送 `low_voltage` 告警（仅告警不自动返航/降落/中止任务）；仿真飞机（`isSim = true`）禁用低电压告警；
- **地理围栏（相对高度上限）**：由独立 `[geofence]` 节控制（`enabled` 默认 `true`，`max_height_m` 默认 `250.0` m，非热加载，以相对起飞点高度 `geoPos.height` 为基准）：
  - **启动前门控**：在中断当前执行之前校验——处于 `max_height_m` 以上时拒绝启动 `AntiUav` 与 `Takeoff`；拒绝目标高度超过 `max_height_m` 的 `Takeoff`（含未指定高度时回退的 `safeHeight_m`）、`Waypoint`、`Route`（任一航点超限或地面启动时前置起飞 `safeHeight_m` 超限）及地面启动 `AntiUav` 时 `safeHeight_m` 超限；被拒请求不中断当前正在执行的控制，并上报 `Alert(geofence_triggered)`、`task_finished` / `command_finished`（`Failed`），独立指令同步上报 `command_dispatch_failed`，任务同步上报一次 `TaskState(Failed)`。
  - **运行期超限中止**：`AntiUav`、`Takeoff` 或正常高度内执行的 `Waypoint`/`Route` 在飞行中 `geoPos.height > max_height_m` 时立即中止行为树（不触发迎头失败二次尾追），按对应分支安全清理顺序退出（`Offboard` 走受控缓减速切 `Hold`；`midcourse_px4_terminal` 仍须先确认 `Stop` 复位，超时严禁强切 `Hold`；`Takeoff`/`Mission` 等非 `Offboard` 模式显式切 `Hold`），上报 `Alert(geofence_triggered)`、`task_finished` / `command_finished`（`Aborted`）及 `TaskState(Aborted)`。
  - **超限返回安全空域放行**：处于 `max_height_m` 以上时，永久放行 `Land`、`RTL`、`Hover`、`Arm`、`Disarm`、`StopMotor`、`SelfCheck` 与人工接管；目标高度全部 `<= max_height_m` 的 `Waypoint` 与 `Route` 允许启动并进入下降返回豁免态，直至实际相对高度回落至 `max_height_m - min(2.0, max_height_m × 0.1)` 以下后再自动恢复运行期上限监控，确保飞机不会因超限而被困在高空无法返回。

## 9. 非目标

第一版本不包含：APM 飞控；Body 机体系速度控制；任务优先级/暂停恢复/等待队列/并行执行；历史任务查询；多机编队或机间避碰协同；机载视觉采集/检测跟踪/推流/雷达坐标转换/轨迹平滑/视觉定位；飞控内部末制导算法；盘旋半径/水平电子围栏/禁飞区；电池电量百分比；固定 CPU/内存/延迟/吞吐量硬指标。

## 10. 验收

需求验收以 [`TESTING.md`](TESTING.md) 的环境、场景与量化标准为准；未执行的硬件、导引头或跨端联调场景不得仅凭编译成功判定通过。
