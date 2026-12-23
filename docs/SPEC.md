# 产品规格

> 本文定义机载系统必须满足的业务能力、行为规则与职责边界。构建打包、服务运维与配置速查见 [`../README.md`](../README.md)，
> 架构与实现约束见 [`ARCHITECTURE.md`](ARCHITECTURE.md)，测试与验收场景见 [`TESTING.md`](TESTING.md)。

## 1. 系统定位与边界

本系统是运行在无人机机载计算平台上的自主任务控制中心，核心职责包括：

- 连接 PX4 飞控并执行解锁、起降、航点航线及 Offboard 飞行控制；
- 维护本机、友机、地面站链路、任务及外部目标航迹状态；
- 接收并执行地面站下发的飞行指令、吊舱控制指令与自主任务；
- 编排反无人机任务（支持“中制导解算 + 两轴云台引导 + 飞控末制导交班”、“中制导 + 机载 E2E 末制导”、“中制导 + 机载 `terminal_alg` 末制导”两阶段方案，以及并行的端到端 `E2e` 制导方案）；
- 接入导引头控制与遥测，并按配置转发导引头原始状态帧；
- 与地面站及其他无人机通信，上报运行遥测、任务状态与诊断安全告警。

系统职责边界约定如下：

- 本系统不实现飞控固件、地面站软件、摄像头底层驱动、飞控内部末制导算法、中制导核心算法、机载末端导引算法或端到端策略推理内核本身；中制导、机载末制导与端到端算法均以可信预编译动态库形式集成。
- 吊舱视频流中的目标检测与跟踪由导引头硬件独立完成；机载系统不承担图像采集、图像预处理、目标检测跟踪、图像推理、画面叠加或视频编码推流职责，启动与部署也不依赖视觉模型或媒体运行库。

## 2. 运行环境

- **操作系统与硬件平台**：Ubuntu 22.04，支持 `x86_64` 与 `ARM64` 架构，首要目标硬件平台为 RK3588，第一版本配套飞控为 PX4。
- **仿真身份判定**：飞控 UDP 连接端口位于 `14580`～`14589` 或兼容端口 `14280`～`14289` 时判定为仿真飞机（`AgentInfo.isSim = true`），自动禁用低电压告警，并持续向飞控发送地面站心跳以满足 PX4 GCS 预检；其余连接保持机载伴随计算机心跳身份。
- **运行日志与轮转**：主日志直接写入 `logs/plane.log`（不按日期建子目录，重启后追加）；单文件达到 `50 MB` 后按序号轮转为 `plane.1.log`～`plane.5.log`，最多保留 `5` 个历史文件，超出时淘汰最旧文件。
- **日志级别热加载**：全局日志级别由 `[logging].level` 配置，默认 `info`，支持 `trace`、`debug`、`info`、`warn`、`error`、`critical`、`off`；运行期修改保存 `config/plane.ini` 后自动热加载生效，文件不可读或取值非法时保留当前有效级别（恢复合法后继续热加载），其余配置项修改均须重启生效。
- **日志落盘策略**：常规日志按 `[logging].flush_interval_ms`（默认 `1000` ms，必填正整数，非法值拒绝加载并保留原有效配置）周期落盘，无后续新日志写入时也按周期落盘已有内容；告警（`[warn]`、`[error]`）、任务/指令/自检终态（完成、失败、中止）摘要及正常退出前均立即落盘。
  日志编码与小数位格式见 [`ARCHITECTURE.md#71-基本规范`](ARCHITECTURE.md#71-基本规范)。
- **行为树调度频率**：`[behavior_tree].tree_update_rate_hz` 指定行为树刷新频率，必填正整数（单位 Hz，随包 `20` Hz）。

### 2.1 机群部署与配置校验

- **运行包唯一来源与前置校验**：同一机群共用一份完整运行包与主配置 `config/plane.ini`，`[deployment].profile`
  必填且非空（随包默认艾晟 D65 仿真预置，单机运行同样使用预置）。停止现网板端程序前必须先校验完整运行包及包内
  相对路径引用的有效性，校验未通过时禁止继续部署。
- **全量覆盖同步**：每次部署以本次运行包为唯一来源，全量覆盖程序、`lib/`（核心动态库、`libmidcourse_alg.so`、`libterminal_alg.so`、`libe2e_alg.so*`、`lib/midcourse_algorithm.ini`、`lib/terminal_strapdown.ini` 与 `lib/terminal_two_axis_gimbal.ini`）、
  运维脚本、主配置、`config/seekers/*.ini`、`config/e2e/`、Zenoh 原生配置与全部预置并清理包外遗留文件，仅保留运行目录下的 `logs/`
  （含 `logs/core/` 与 `logs/e2e/`），不读取或继承板端旧配置。部署交付规范见 [`ARCHITECTURE.md#8-验证与交付`](ARCHITECTURE.md#8-验证与交付)。
- **身份匹配与致命校验**：预置以飞机 ID 为节名，每架飞机配置唯一 `board_ip` 与 `fc_url`，可选配置 `pod_model`、
  视频流地址、吊舱控制地址、`pod_local_ip` 及导引头状态转发项。启动时按本机已启用非回环网卡 IPv4 与 `board_ip`
  唯一匹配飞机身份（`pod_local_ip` 不参与飞机身份匹配）。主配置或预置不可读、`profile` 缺失/为空、飞机 ID 或
  `board_ip` 重复、必填项或数值项非法（所有周期/超时/队列容量/默认安全高度/航线速度/高度容差须为有限正数，`ack_max_retries` 须为非负整数，`voltage_threshold_v` 须为非负有限数）、未匹配到飞机或匹配多架飞机时，记录原因并在启动飞控与通信前致命退出。
- **通信拓扑生成**：预置 `[groundstation]` 节仅允许 `ip` 配置项，支持以英文逗号分隔配置一个或多个互不重复且与所有
  `board_ip` 不同的地面站单播 IPv4（允许留空，拒绝空项与重复项）。机载监听本机 `board_ip:7447`（TCP），按“地面站按配置顺序
  优先、其余友机按 IPv4 数值升序（跳过本机）”自动生成主动连接列表；仅单机且未配地面站 IP 时交由 Zenoh 原生配置处理。
- **吊舱源地址绑定与局部降级**：吊舱控制地址支持 `tcp://<主机>:<端口>`、`udp://<主机>:<端口>` 与
  `serial:///绝对设备路径:<波特率>`。TCP 与 UDP 吊舱必须配置预先绑在网口上的 `pod_local_ip` 作为本地源 IPv4
  （系统分配临时源端口），串口吊舱不要求；`pod_local_ip` 缺失、格式非法或绑定失败时仅禁用吊舱控制，保持
  `PodState.connected = false` 并在 `PodState.fields["控制提示"]` 写入原因，不影响飞控与通信启动。
- **导引头原始帧转发配置**：`pod_status_forward_enabled` 默认 `false`；设为 `true` 时 `pod_status_forward_url`
  必填且须为 `udp://<单播 IPv4>:<端口>` 或 `serial:///绝对设备路径:<波特率>`。配置非法拒绝启动；运行期目的端不可达
  时仅使转发降级并每 `1` 秒重试恢复，不影响其他模块。

### 2.2 开机自启和故障恢复

- **服务安装与时区要求**：运行包支持安装和卸载板端自启服务。安装时自动将板端时区设为 `Asia/Shanghai`（UTC+8，设置
  失败仅警告并继续），登记系统开机满 `10` 秒后自启并立即启动服务；卸载服务不恢复安装前时区。启动脚本在前台与服务启动
  时均检查时区，非 `Asia/Shanghai` 或不可读时提示修复命令并继续启动。
- **前后台运行切换**：主动停止服务将取消待执行的重启，但保留下一次开机自启；服务停止后可直接前台运行（日志同时输出终端与文件），后台服务模式应用日志仅写入日志文件。
- **异常重启限流**：服务模式下崩溃或异常退出后等待 `5` 秒自动重启，`60` 秒窗口内最多启动 `5` 次；超过限额进入失败状态，支持人工排查修复后重新启动服务。
- **崩溃转储保留**：安装服务时配置全局 core 转储路由，由内核将 core 直接写入运行目录 `logs/core/` 并全部保留；卸载时移除受管规则（规则仍生效时恢复安装前路由），并保留配置、运行日志与历史 core。

## 3. 飞控与状态

### 3.1 飞控连接

- 支持通过 UDP 或串口连接 PX4（心跳超时由 `[flight_control].heartbeat_timeout_ms` 配置，随包 `5000` ms），持续监测连接
  建立、异常断开与重连恢复，并向业务模块屏蔽底层飞控通信细节。
- 飞控建连后，按 `[flight_control].telemetry_rate_hz`（正整数，默认 `30` Hz）向 PX4 请求核心运动遥测（`position`、
  `velocity_ned`、`attitude_euler`）发送频率，重连或设置失败时自动重试；着地状态与固定翼空速等慢变遥测保持独立低频请求，
  同时通过 `MAV_CMD_SET_MESSAGE_INTERVAL` 向 PX4 请求标准 MAVLink `CURRENT_MODE`（`msgid = 436`，触发上限 `20` Hz，`vehicle_status`
  更新即推）作为高响应飞行模式通道，在 `3` 秒有效窗口内以 `CURRENT_MODE` 为单一模式真源（屏蔽低频迟到的 `HEARTBEAT`
  防止模式倒退），飞控不支持或超过 `3` 秒无更新时自动无缝回退至 `HEARTBEAT`，并对当前机载未使用的默认高频 MAVLink 遥测流下发停发请求以抑制无效负载。
- 飞控建连后，读取并缓存 `MPC_XY_VEL_MAX`、`MPC_Z_VEL_MAX_UP`、`MPC_Z_VEL_MAX_DN`、`MPC_ACC_HOR_MAX` 四项 PX4 系统参数
  并输出诊断日志（键名保持 PX4 原名）；断连时缓存失效，重连后重新读取，该缓存不覆盖中制导算法限值。
- 持续采集飞控上报的 `STATUSTEXT`，保留原始级别与原文写入运行日志，不翻译飞控原始文本。

### 3.2 飞机状态

系统维护本机及机间通信接收的友机最新状态（新样本到达后立即覆盖旧状态，被替代的旧状态不再作为当前状态使用）：

- WGS84 经度、纬度、海拔高度（`altitude`）与相对起飞点高度（`height`）；
- 姿态角（Roll、Pitch、Yaw）、NED 三维速度与空速；
- 电池电压、当前飞行模式、离地状态（`inair`）及飞控连接状态（`fcLinkState`）。

友机在线状态仅以 Zenoh liveliness 存活标记（`plane/liveliness/*`）为准，只在上线、下线与恢复上线时打印日志；状态报文仅更新缓存，不增加基于状态报文的业务离线超时计时。

### 3.3 状态上报

- 按 `[system].state_report_period_ms`（随包 `100` ms）周期向地面站与其他无人机发送本机 `VehicleState`（含离地布尔字段 `inair`）。
- 向地面站周期上报当前任务状态 `TaskState`（含 `taskId`、`status`、`currentBehaviorTree` 与 `currentNode`）；当前无任务时上报 `status = "None"`，独立 `Command` 不产生 `TaskState`。
- 以 `station/liveliness/{stationId}` 存活标记作为地面站链路连接状态的唯一依据：任一地面站上线时判定连接，最后一个地面站下线时判定断开，业务报文不续期。

## 4. Command 与 Task

### 4.1 控制模型

- **单一活动控制项、最新优先**：任意时刻最多执行一个 `Task` 或一个独立飞行 `Command`，不维护等待队列；新控制请求到达时
  立即终止当前内容并切换执行最新内容。人工接管优先终止当前执行，清理完成后允许新下发请求启动。
- **起飞前自检互斥**：`SelfCheck` 仅在空闲时执行；自检期间拒绝新的普通飞行指令与任务，仅人工接管、`Disarm` 和 `StopMotor` 优先抢占。
- **会话级去重**：同一通信会话内，已处理的 `TaskInfo` 与 `Command` 按 `(senderId, messageId)` 去重，重传报文仅补发 `Ack`。

### 4.2 基础指令

支持的基础飞行指令集包括：`Arm`、`Disarm`、`Takeoff`、`Land`、`RTL`、`Waypoint`、`Route`、`Hover`、`StopMotor`、`SelfCheck`。

- **内部控制边界**：NED 速度控制、NED 加速度控制、姿态/推力与机体角速率/推力 Offboard 仅作为机载内部控制能力，不允许地面站直接下发；Offboard 设定值经校验缓存后
  以 `50` ms 周期重发保活（端到端 `E2e` 激活期间另以 `60` Hz 实时刷新角速率推力设定值，机载传统末制导激活期间以 `[onboard_terminal].control_rate_hz`（默认 `50` Hz）实时直发 NED 加速度设定值）。`StopMotor` 仅允许地面站人工触发，机载任务与其他模块不得自主触发。
- **实际状态判成与超时**：指令完成均依据飞控实际遥测判断。`Arm`、`Disarm`、`Takeoff`、`Land`、`RTL` 在飞控断链期间保持运行（不得凭清零状态误判成功），若飞控连接代次变化（确认断链重连）或超过超时上限则判败。`Takeoff` 未指定起飞高度时使用当前默认安全高度，须观测到飞控进入过
  `Takeoff` 模式、确认在空中（`in_air`）并自动切回 `Hold` 后才判定完成。普通动作统一受 `[behavior_tree].node_timeout_ms`
  （默认 `600000` ms 即 `600` 秒）超时约束；`Route` 航线巡航阶段与末制导阶段不受此上限限制，端到端 `E2e` 阶段受专属 `[e2e].timeout_ms` 约束。
- **`Route` 前置高度调整**：执行 `Route` 前若未在空中，先自动解锁并起飞至默认安全高度；随后校验首航点相对起飞点高度必须 `> 0`
  （`<= 0` 直接失败），并在当前水平位置通过临时非穿越航点调整至首航点相对高度（受 `node_timeout_ms` 约束，航线速度由
  `[flight_control].route_speed_m_s` 配置）。临时航点结束切回 `Hold` 后，若超过 `2000` 毫秒实际相对高度仍未进入
  `[behavior_tree].height_adjust_tolerance_m`（随包 `1.0` m）容差则直接判败；因未进入 `Mission` 或已切出 `Mission` 失败时不额外下发 `Hold`。
- **航点与航线异常监测**：`Waypoint`、`Route` 及其前置调高下发前须确认飞控已连接、已解锁且在空中；启动航线后须在
  `[behavior_tree].mission_start_timeout_ms`（默认 `3000` ms，正整数）内进入 `Mission` 模式（已直接完成除外）。运行中发生飞控断连或重连、
  意外上锁、离地状态丢失、航点总数异常变化，或未完成即异常退出 `Mission` 模式（切入 `Posctl`/`Stabilized`/`Hold` 由人工接管优先处理，
  并对异常切入 `Hold` 保留 `1500` ms 兜底判败；航点正常完成切入 `Hold` 设 `1200` ms 遥测核对窗口）时立即判败。失败详情包含实际
  `flight_mode`、`armed`、`in_air`、航点进度及下发后最近一条 `Warning` 及以上 `STATUSTEXT` 原文，并通过 `command_finished`
  （`status = "Failed"`）与 `command_dispatch_failed` 告警上报地面站。
- **`SelfCheck` 起飞前自检**：地面端单播触发，要求飞控已连接且有效遥测确认处于地面、已上锁，飞行模式为 `Posctl`、`Altctl`、`Stabilized`
  或 `Manual`。依次执行普通解锁与普通上锁，每步最多等待 `3` 秒确认实际状态，两次确认均完成方为通过。解锁可能已生效但确认失败或正常停机时，
  仅在同一飞控连接确认飞机仍在地面且保有控制权（未发生人工接管）时尝试恢复上锁，并通过 `SelfCheckResult` 返回 `commandId`、`success`
  与 `detail`（无法确认恢复上锁时明确标注）。跨端回执约定见 [地面站与机载交互流程：起飞前自检](../../common/docs/groundstation-onboard-flow.md#起飞前自检)。

### 4.3 任务

- `Task` 仅表达任务意图，不包含指令序列或行为树结构；只能由地面站下发（拒绝友机下发），收到后返回 `Ack`（仅表示接收确认），
  支持使用匹配的 `taskId` 中止当前任务。
- 系统当前仅支持 `taskCode = "AntiUav"`；收到其他不支持的任务类型时在启动阶段立即返回不可用并结束，不运行残缺流程，也不误报完成。
- 任务步骤按序执行，任一步骤失败后不得继续后续步骤，须立即向 `sendToStation` 上报一次 `TaskState`（含 `taskId`、`status = "Failed"`
  及已知的 `currentBehaviorTree` 与 `currentNode`），随后恢复周期上报无任务状态（`status = "None"`）。任务状态涵盖待执行（`"Pending"`）、执行中（`"InProgress"`）、
  完成（`"Completed"`）、中止（`"Aborted"`）与失败（`"Failed"`）。

### 4.4 人工接管

- **基线建立与触发判定**：人工接管始终优先于自动任务与指令，以 PX4 上报的飞行模式作为唯一接管真源（若需飞手仅打摇杆脱离 `Offboard`，由 PX4 参数 `COM_RC_OVERRIDE` 切出 `Offboard`）。每次飞控连接以首个有效模式建立基线（飞前处于 `Position` 可正常启动任务）。自动执行中（含遥控器或 QGroundControl 操作）发生以下任一模式切入时立即中止：
  - 切入任意手飞/半自动模式：`Position`（`Posctl`）、`Stabilized`、`Altitude`（`Altctl`）、`Manual`、`Acro` 或 `Rattitude`；
  - 非预期切入 `Loiter`（`Hold`）；
  - 非 `Mission` 且非机载主动发起 `RTL`/`Land` 期间切入 `ReturnToLaunch` 或 `Land`（机载主动 `RTL` 落地自动切 `Land` 豁免，`Mission` 期间切入 `RTL`/`Land` 仍交由航点节点附带 `STATUSTEXT` 判败）；
  - `Offboard` 控制会话已激活后切出到任意非 `Offboard` 模式，或在 `OffboardStart` 成功后 `1500` ms 确认窗口内始终未观测到 `Offboard` 模式（防止低频心跳下的同模式往返漏检）。机载在同一次 Offboard 会话激活后禁止自动重发 `OffboardStart` 抢夺控制权。
- **正常 `Hold` 豁免与核对窗口**：机载主动下发 `Hold` 及起飞完成后飞控自动切回 `Hold` 均属正常流程，不触发接管判定；航点执行完成后的
  `Hold` 在 `300` ms 窗口内核对完成遥测并暂停后续自动控制下发（窗口内切入 `Position`、`Stabilized`、`Altctl`、`Manual`、`Acro` 或 `Rattitude` 仍立即中止；核对失败或超时则保留
  首次进入 `Hold` 前的模式判定接管）。
- **单次中止、无阻塞中断与状态上报**：同一次执行只中止一次，立即停止飞控指令、唤醒并取消在途异步飞控等待（避免清理阻塞在 RPC 超时）及停止 Offboard 设定值下发，清理时析构旧 `Offboard` 句柄撤销内部定时发送并保留飞控实际模式（不主动切 `Hold`）；后续拨杆或重传旧报文
  均不恢复旧执行。机载向地面站上报一次 `Alert(type = "manual_takeover")`（`detail` 含前后模式与中止的 `taskId` 或 `commandId`），
  任务同时上报 `TaskState(status = "Aborted")`。跨端交互见 [地面站与机载交互流程：人工接管](../../common/docs/groundstation-onboard-flow.md#人工接管)。

## 5. 反无人机任务

`"AntiUav"` 任务按本机状态与 `[anti-uav].guidance_mode`（支持 `midcourse_px4_terminal`、`midcourse_e2e`、`midcourse_onboard_terminal` 或 `e2e`，代码缺省值与随包值均为 `midcourse_px4_terminal`，非热加载，非法值拒绝启动）顺序编排：
- 未在空中时先按解锁状态执行自动解锁与起飞，已在空中则直接进入 `"WaitTarget"`；
- 当 `guidance_mode = midcourse_px4_terminal`（中制导+PX4 飞控末制导两阶段方案）时：满足首帧目标门控后进入 `"Midcourse"`，满足完整交班条件后按 `[midcourse].enter_on_handover` 决定保持中制导或交班进入 `"TerminalGuidance"`（飞控负责末制导开始条件判定与打击控制算法，机载负责目标门控、中制导解算、云台引导、交班条件组合与打击状态跟踪）；
- 当 `guidance_mode = midcourse_e2e`（中制导+机载 E2E 末制导两阶段方案）时：满足首帧目标门控后进入 `"Midcourse"`，首拍锁定航迹的同时在后台启动机载 E2E `60` Hz `Warmup` 静默预热（仅演进算法隐状态与姿态消旋缓冲，不占用飞控与云台控制权）；当同时满足中制导配置信号（`[midcourse].handover_signal`）、导引头有效光学跟踪（`跟踪有效 = true`）且后台预热满 `[e2e].warmup_duration_ms` 时，按 `[midcourse].enter_on_handover` 决定保持中制导或在同一 `Offboard` 会话内零跳变交班进入 `"E2e"` 执行 `60` Hz 末端闭环打击（不依赖飞控末制导 `TUNNEL` 状态，也不发送 `TUNNEL Start/Stop`）；
- 当 `guidance_mode = midcourse_onboard_terminal`（中制导+机载传统末制导两阶段方案）时：满足首帧目标门控后进入 `"Midcourse"`，首拍锁定航迹后在后台启动机载末制导独立高频线程（默认 `50` Hz，处于 `NotStarted` 态，不占用飞控与云台控制权）持续喂入导引头量测（捷联式强依赖飞控 `omega_body_rad_s`；两轴平台式仅支持艾晟 D65/D75 并消费其 NED 惯性视线角速度报文，不强依赖 `omega_body_rad_s`）与飞控高频姿态/运动遥测并实时评估算法内部 `ready`；当同时满足中制导配置信号（`[midcourse].handover_signal`）与算法返回 `state = NotStarted && ready = true` 时，按 `[midcourse].enter_on_handover` 决定保持中制导或在同一 `Offboard` 会话内零跳变交班进入 `"OnboardTerminal"` 执行 `50` Hz NED 加速度末端打击（不依赖飞控末制导 `TUNNEL` 状态，也不发送 `TUNNEL Start/Stop`）；
- 当 `guidance_mode = e2e`（全程端到端方案）时：满足首帧目标门控后进入 `"E2e"`，由机载集成的端到端制导库按 `60` Hz 闭环输出机体角速率与归一化推力并协同双轴预锁凝视与导引头自动跟踪。

### 5.1 目标门控与超时

- **候选锁定规则**：指定 `targetTrackId` 时锁定该航迹；未指定时仅允许自动锁定唯一候选航迹，存在多个候选航迹时必须立即失败。
- **本次任务独立帧累计**：`[midcourse].target_history_size`（必填整数，范围 `5`～`30`，随包 `20`）同时配置单航迹历史缓存帧数与中制导初始化
  所需的有效帧数 N。本次任务的有效帧由“`TaskInfo(Start)` 随带的有效 `targetHistory`（最多 `20` 帧，跨端报文约定见 [地面站与机载交互流程：反无任务](../../common/docs/groundstation-onboard-flow.md#反无任务)） + 任务启动后新到达的锁定航迹时间戳严格递增 `GcsTarget`”共同组成（未随 `TaskInfo(Start)` 下发的启动前旧缓存不参与初始化；解锁与起飞期间收到的新有效帧正常累计）。
- **首帧门控与初始化收集上限**：`"WaitTarget"` 要求至少拥有 `1` 帧本次任务有效且未超时的目标帧才允许进入后续制导阶段（零帧或仅有超时帧
  禁止创建制导会话）。两阶段方案进入 `"Midcourse"` 时若已收齐 N 帧且最新帧未超时，立即以本机起始位置为参考点初始化并使用 Offboard（起飞已入 Offboard 则沿用）；
  不足 N 帧时继续等待，最长不超过 `[midcourse].init_timeout_ms`（随包 `30000` ms 即 `30` 秒）。端到端方案进入 `"E2e"` 时无需等待攒满 N 帧历史，立即取最新有效目标帧作为初始引导脉冲启动会话。
- **目标连续无更新超时**：`[midcourse].target_timeout_ms`（必填正整数，单位 ms，随包 `5000` ms）约束 `"WaitTarget"` 阶段及两阶段方案 `"Midcourse"` 阶段当前锁定航迹连续无有效更新的超时阈值（解锁与
  起飞阶段豁免）。在 `"WaitTarget"` 与 `"Midcourse"` 中每接受一帧锁定航迹新数据即重新计时；恰好等于阈值时仍运行，严格超过阈值后在下一控制拍立即使整个 `"AntiUav"` 任务失败（不再解算或下发
  控制，停止 Offboard、清空设定值与会话并上报 `TaskState(status = "Failed")`）。重复、乱序或其他航迹数据不计入 N 帧且不刷新计时；失败后恢复收到目标
  数据不会重启旧任务。中制导 `30` 秒初始化收集上限与 `target_timeout_ms` 同时生效，目标超时可提前结束等待。端到端方案进入 `"E2e"` 后雷达目标停止更新不直接触发任务失败，改由内部脉冲世界模型、导引头光学跟踪与 `"E2e"` 运行超时及安全回退机制管控。

### 5.2 导引头与中制导初始化

- **导引头型号与静态参数**：按部署预置 `pod_model` 区分导引头类型（映射定义在 `../common/common_include/device/seeker.h`，参数真源在 `../common/config/seekers/<pod_model>.ini` 并随包分发至 `config/seekers/`）——`jielian_a2416a` 为固定光轴捷联导引头，不要求也不读取导引头 INI 文件；
  `aisheng-d75`、`aisheng-d65` 与 `zhongke_d80` 为两轴导引头，启动加载、吊舱驱动初始化（加载机械角度限位与最大角速度）及进入 `"Midcourse"` 首拍（等待 N 帧历史前）读取 `[deployment].seeker_config_dir`
  （两轴必填非空，代码默认空，随包 `config/seekers`）下 `<pod_model>.ini` 的 `[seeker]` 节，须包含 `mount_yaw_deg`、`mount_pitch_deg`、`az_min_deg`、`az_max_deg`、
  `el_min_deg`、`el_max_deg`、`az_rate_max_deg_s`、`el_rate_max_deg_s`、`state_timeout_s` 共 9 项必填参数。未知、留空或通用 `two_axis` 的 `pod_model` 在进入
  `"Midcourse"` 首拍立即失败（不等收齐 N 帧），上报 `TaskState(currentBehaviorTree = "AntiUav", currentNode = "Midcourse", status = "Failed")`。
- **中制导算法配置**：主配置 `config/plane.ini` 不包含 `[midcourse_algorithm]` 节，机载也不以飞控参数缓存覆盖算法速度或加速度限值。算法配置路径由
  `[midcourse].algorithm_config_file` 指定（缺省及随包值为 `lib/midcourse_algorithm.ini`）：显式配置该键（含随包配置）时在程序启动阶段校验文件可读且含
  `[midcourse_algorithm]` 节；省略该键取默认路径时在中制导初始化阶段校验。算法内部末端确认开关 `enable_internal_terminal_confirmation` 固定关闭（`false`）。
- **前置末制导状态非门槛**：中制导启动不以前置飞控末制导状态为门槛；状态缺失、过期或不为 `NotStarted` 时记录告警后继续初始化并启动 Offboard。

### 5.3 中制导控制与两轴云台引导

- **固定周期解算与设定值下发**：收齐 N 帧严格递增雷达历史后，按固定控制周期 `1.0 / tree_update_rate_hz`（覆盖算法 INI 同名周期参数，量测保留原始时间戳）
  逐拍运行中制导解算。输出为 `Velocity` 或 `VelocityAcceleration` 档时，均下发纯 NED 速度与航向（无期望航向时保持当前航向，不下发加速度前馈）；
  输出为 `Attitude` 档时，下发姿态四元数与 `[0, 1]` 归一化推力标量 `thrust_normalized`。第 N+1 帧到达前允许输出悬停；算法预测宽限期（默认 `3` 秒）
  结束后至机载 `target_timeout_ms` 触发前，继续执行算法返回的保持指令。
- **故障失败与辅助降级边界**：导引头型号不支持或配置缺失、导引头/算法初始化失败、飞行控制解算失败、新目标量测更新失败、控制输出非法或飞控下发错误时，
  整个 `"AntiUav"` 任务失败，停止 Offboard、重置中制导会话并上报 `TaskState(status = "Failed")`。两轴云台角度引导解算失败、姿态缺失、云台输出非法或
  展示遥测快照读取失败时，仅限频记录告警并停止本拍云台角度下发，不中断飞行控制。
- **两轴云台持续引导与恢复**：中制导运行期间（尚未进末制导且无人工机械接管），只要导引头未处于有效跟踪状态（无有效吊舱遥测或 `跟踪有效 = false`），
  每拍结合本机实际姿态与吊舱实测偏航/俯仰角及角速度解算指向角，按“右偏航为正、上俯仰为正”下发任务级 `SetAngles`（不交换轴或反号，不退出已启用的自动锁定）。
  当 `跟踪有效 = true` 时暂停云台引导并清除待发角度；目标丢失（`跟踪有效` 恢复 `false` 或遥测失效）且仍在中制导时立即恢复引导重新指向目标。吊舱反馈超过
  `state_timeout_s` 失效或保持状态时清除待发角度，不发送回零或零速。
- **中制导遥测上报**：中制导阶段产生有效解算后，按 `camera.pod_state_report_hz` 频率向 `sendToStation` 上报 `MidcourseState`；交班、失败、中止、
  人工接管或退出中制导后立即清空快照并停发。字段定义见 [地面站与机载交互流程：状态上报](../../common/docs/groundstation-onboard-flow.md#状态上报)。

### 5.4 中末制导交班与退出清理

- **交班触发信号与自动锁定**：`[midcourse].handover_signal` 指定自动锁定触发与交班判定使用的算法输出信号，合法值为 `handover_ready` 或 `following`
  （代码缺省值为 `handover_ready`，随包配置值为 `following`，非热加载，非法值拒绝加载）。同一 `"AntiUav"` 任务中有效解算首次满足配置信号为 `true` 时，
  立即声明一次自动锁定期望（为 `false` 不声明，持续或再次为 `true` 不重复声明）：吊舱控制立即执行 `AutoLockTarget`，未确认时每 `250` ms 重试
  （艾晟以 `自动锁定已启用 = true` 确认，捷联与中科以 `跟踪有效 = true` 确认；已确认状态在后续遥测中失效后立即告警并恢复 `250` ms 周期重试；满 `1` 秒未确认后按 `1` Hz 限频告警，不直接判任务失败）。中制导期间收到
  人工 `SetRate`、单轴归零或地面站 `SetAngles` 时记为本会话人工机械接管，停止本会话后续任务云台角度引导（若发生在首次满足信号前，不阻止稍后触发一次
  `AutoLockTarget`）；自动锁定触发后的人工点选、人工机械控制、关闭检测、打开电锁或 `UnlockTarget` 撤销本次任务自动锁定期望且不再恢复（中制导未有效跟踪
  期间的任务 `SetAngles` 不撤销自动锁定期望）。
- **同拍三步顺序与完整交班条件**：满足配置信号为 `true` 的控制拍严格按“① 请求导引头自动锁定（若首次）→ ② 下发本拍最后一帧中制导设定值 → ③ 检查末制导就绪条件”
  顺序执行；若仍留在中制导，再按时间顺序注入本拍新到达的雷达量测供下一拍生效。PX4 末制导分支完整交班条件要求：本拍配置信号为 `true`，且飞控末制导状态属于当前飞控连接、
  距最近接收不超过 `[px4_terminal].status_validity_ms`（随包 `200` ms）、`ready = true`（唯一就绪依据，`ready_msg` 低 4 位仅作目标识别/解锁/高度/
  打击开关诊断并附带 `geoPos.height`，保留位非零或与 `ready` 不一致仅告警不拒收，机载不复算）且 `state = NotStarted`。
- **交班开关与末制导运行监控**：`[midcourse].enter_on_handover` 代码缺省值为 `true`，随包值为 `false`（非热加载，适用于全部两阶段模式）。设为 `false` 时满足完整交班条件后不移交控制权、不发 `Start`，继续运行中制导；设为 `true` 时在交班同拍结束任务云台角度引导（继续保持任务自动锁定维持期望，直至整个任务退出清理或迎头转二次尾追回合间清理时才执行 `UnlockTarget`），在 `midcourse_px4_terminal` 分支停止机载 Offboard 设定值定时重发（不主动退出 PX4 Offboard 模式，禁止中末制导并发写设定值），进入 `"TerminalGuidance"` 并以 `50` ms 周期幂等重发 `Start`。超过 `[px4_terminal].start_timeout_ms`（随包 `200` ms）未进入
  `Striking` 则失败；进入 `Striking` 后，状态间隔超过 `[px4_terminal].status_timeout_ms`（随包 `1000` ms）、进入 `Failed`、从 `Striking` 异常退回
  `NotStarted` 或飞控连接代次变化均立即判败。PX4 侧末制导集成仅引入参数 `DYT_TG_STAT_HZ`（默认 `20` Hz，范围 `10`～`50` Hz，仅新 uORB 样本限频上报，
  不得重发旧缓存；SITL 模拟模块不进入实机生产配置）。
- **迎头打击失败自动二次尾追**：`[midcourse].reattack_following_on_failure`（代码默认 `false`，随包 `true`，非热加载，非法值拒绝加载）控制全部含中制导两阶段模式（`midcourse_px4_terminal`、`midcourse_e2e`、`midcourse_onboard_terminal`）在首轮以 `handover_signal = handover_ready`（迎头）且 `enter_on_handover = true` 交班进入末制导后，发生可重攻的业务打击失败时是否自动切回 `"Midcourse"` 并以 `following`（尾追）信号执行一次二次打击（最多重攻 `1` 次；首轮本身为 `following`、中制导自身失败、飞控断连/代次变化、人工接管或二次尾追仍失败时均直接结束任务，不循环重试）：
  - 可重攻打击失败判据：`midcourse_px4_terminal` 为飞控上报 `state = Failed`、`start_timeout_ms` 启动确认超时或 `Striking` 异常退回 `NotStarted`（`status_timeout_ms` 断流超时不可重攻）；`midcourse_e2e` 为算法进入 `PassAbortLatched` 越点改平保护（立即判定迎头失败）、连续光学失锁满 `optical_loss_timeout_ms` 或超过 `terminal_timeout_ms`；`midcourse_onboard_terminal` 为激活失锁/未进 `Striking`（非 `InvalidInput`）、算法进入 `Failed`（`TargetLost` 或 `SeekerTimeout`）或超过 `onboard_terminal.timeout_ms`。
  - 回合间清理顺序：① `midcourse_px4_terminal` 先按 `50` ms 周期重发 `Stop` 并等待确认复位至 `NotStarted`（超时未确认禁止恢复机载 Offboard，直接判失败），确认后下发当前速度保活；`midcourse_e2e` 与 `midcourse_onboard_terminal` 先切回当前速度 Offboard 保活再停止末制导线程（含 E2E 日志落盘）并恢复本地目标缺失监测；② 下发 `UnlockTarget` 退出自动锁定并取消残余跟踪，避免掉头绕飞期间误锁杂波阻塞两轴云台引导；③ 将本轮信号切换为 `following`、攻击轮次置为 `2` 并重新进入 `"Midcourse"`（通过既有 `TaskState.currentNode` 切回 `"Midcourse"` 上报地面站，不额外发送业务 `Alert`）。
- **退出清理顺序**：任务停止、替换、异常或进程退出时按序清理：① 以 `50` ms 周期重发末制导 `Stop`，最多 `[px4_terminal].stop_timeout_ms`（随包 `200` ms）
  或首次 `Stop` 后确认收到新发布的 `NotStarted`（清理前已为 `NotStarted` 仍须发满窗口，除非先观测到非 `NotStarted` 再回到 `NotStarted`；停止清理不构成
  下一任务启动中制导的前置门槛）；② **仅在本次任务曾触发过自动锁定时**下发 `UnlockTarget` 退出自动模式并取消跟踪（独立指令、自检及未触发自动锁定的反无任务不发）；
  ③ 同步清理中制导会话与设定值缓存，停止 Offboard 并进入 `Hold`（人工接管执行相同清理但保留飞控实际模式，不主动切 `Hold`）。底层 uORB 与 MAVLink `TUNNEL`
  字节协议及状态机见 [机载与 PX4 末制导交互协议](../../common/docs/onboard-px4-terminal-guidance.md)。

### 5.5 端到端（E2E）制导与退出清理

- **配置校验与导引头一致性**：当 `[anti-uav].guidance_mode` 为 `e2e` 或 `midcourse_e2e` 时，启动阶段校验 `[e2e].config_file`（默认及随包值为 `config/e2e/config/e2e.ini`）非空、可读且包含 `[e2e]` 节。进入 `"E2e"`（或在 `midcourse_e2e` 进入 `"Midcourse"` 启动后台预热）首拍要求本机 `pod_model` 属于受支持导引头型号（`aisheng-d75`、`aisheng-d65`、`zhongke_d80` 或 `jielian_a2416a`），且 `e2e.ini` 中 `[e2e].seeker` 声明的规范导引头型号须与本机 `pod_model` 一致，不一致或本机位置遥测无效时立即判任务失败。黑匣子日志输出至 `<log_dir>/e2e/*.e2elog`。
- **预热与 `60` Hz 闭环控制**：
  - 全程 `e2e` 模式：会话以进入 `"E2e"` 时的本机 WGS84 坐标（以海拔高度 `altitude` 为高度基准）锁存局部 `NED` 参考原点，按 `[e2e].v_max_m_s`（范围 `18.0`～`65.0` m/s，默认 `40.0` m/s）设置速度上限，先进入 `Warmup` 悬停预热阶段（持续 `[e2e].warmup_duration_ms`，默认 `2000` ms，正整数），满预热时长后无扰切入 `Active` 闭环追击；
  - `midcourse_e2e` 末端模式：在 `"Midcourse"` 首拍锁存局部 `NED` 参考原点并启动后台静默 `Warmup` 预热（不干预飞控指令、云台角度与 `200` m 距离自动锁定，不计入末端超时也不触发光学失锁保护），满足中制导配置信号、`跟踪有效 = true` 且预热满 `[e2e].warmup_duration_ms` 时无缝激活为 `Active` 接管末端打击，并从接管时刻起算 `[e2e].terminal_timeout_ms` 与光学失锁监测；若预热初始化或运行异常，立即使任务失败。
  - 两种模式切入 `Active` 后均由独立 `60` Hz 单调时钟线程向飞控独占直发机体 FRD 三轴角速率与 `[0, 1]` 归一化总推力（`BodyRateThrust`）。
- **水平距离触发导引头自动跟踪**：`[e2e].auto_track_distance_m`（有限正数，默认及随包值为 `200.0` m）配置开启自动跟踪的水平距离阈值。`"E2e"` 运行期间，基于未超过 `midcourse.target_timeout_ms` 的最新有效锁定靶机坐标与本机当前经纬度实时计算水平大地线距离；同一任务会话内首次满足水平距离严格小于 `auto_track_distance_m` 时，立即触发一次吊舱自动锁定（`AutoLockTarget`，由相机模块按 `250` ms 周期维持重试，后续距离波动拉大不自动取消锁定）。
- **双轴吊舱待命、凝视重捕与可逆让权**：两轴导引头且 `[e2e].gaze_assist_enable = true`（默认 `true`）时，进入 `"E2e"` 正式控制即开启任务云台通道：独立 `Warmup` 未有效跟踪期间驱动至固定待命俯仰角 `[e2e].caged_pitch_deg`（默认 `-52.0°`，范围 `[-90, 90]`）；`Active` 阶段未有效跟踪且算法输出有效凝视建议（首次锁定前立即启用；曾锁定后失锁需连续失锁满导引头 `state_timeout_s` 且目标斜距 `> 10` m）时下发任务级机械角引导捕获或重捕。当导引头处于有效光学跟踪（`跟踪有效 = true`）时暂停角度下发并清空待发队列、让权给导引头内部跟踪环；发生人工机械接管、触发 `PassAbortLatched` 越点改平保护或会话退出时永久释放任务云台角度控制通道（不撤销已触发的自动锁定维持）。
- **最长运行超时、末端失锁保护与退出清理**：
  - 按制导模式独立约束自进入 `"E2e"` 节点起算的最长允许运行时长：全程 `e2e` 模式使用 `[e2e].timeout_ms`（正整数，默认及随包值为 `300000` ms 即 `5` 分钟，面向 `5000` m 全向远距追击）；`midcourse_e2e` 模式使用 `[e2e].terminal_timeout_ms`（正整数，默认及随包值为 `60000` ms 即 `1` 分钟，面向交班后高速末端冲刺安全封顶）。
  - `midcourse_e2e` 末端失锁保护：仅在 `midcourse_e2e` 正式进入 `"E2e"` 节点后生效（不影响全程 `e2e` 远距未锁段与中制导后台预热期）。若导引头光学跟踪连续无效达到 `[e2e].optical_loss_timeout_ms`（正整数，默认及随包值为 `2000` ms；期间重新锁定即清零计时），立即释放任务云台角度控制、退出 Offboard 切回飞控 `Hold` 悬停并结束任务。
  - 严格超过对应模式运行超时、触发末端连续失锁超时、算法 `step` 返回非 `Ok`、输出无效、请求 `hold_fallback_requested`、飞控断连或角速率设定值下发失败时，立即释放任务云台角度控制、退出 Offboard 切回飞控 `Hold` 并上报 `TaskState(currentBehaviorTree = "AntiUav", currentNode = "E2e", status = "Failed")`。任务停止、替换、超时、失败、人工接管或进程退出清理时：停止 `60` Hz 控制线程、释放任务云台通道、阻塞调用 `flush_log()` 确保 `.e2elog` 完整落盘、**仅在本次任务曾触发过自动锁定时**下发 `UnlockTarget`，并停止 Offboard 切回 `Hold`（人工接管保留飞控实际模式；E2E 分支不向飞控发送末制导 `TUNNEL Stop`）。

### 5.6 机载传统末制导（`onboard_terminal`）与退出清理

- **配置校验与导引头一致性**：主配置 `config/plane.ini` 拒绝未知配置项与 `[terminal_algorithm]` 节；机载末制导分档 INI 目录由 `[onboard_terminal].config_dir` 指定（默认及随包值为 `lib`），启动加载时按本机 `pod_model` 映射的 `SeekerType` 自动选取 `<config_dir>/terminal_strapdown.ini`（捷联）或 `<config_dir>/terminal_two_axis_gimbal.ini`（两轴平台），并在显式配置 `config_dir` 或 `guidance_mode = midcourse_onboard_terminal` 时校验文件可读且含 `[terminal_algorithm]` 节（`guidance_mode = midcourse_onboard_terminal` 且 `pod_model` 未知/留空时拒绝启动）。`TerminalAlgorithm::initFromIni` 直接消费对应分档 INI（含各自安装角 `strapdown_mount_*` / `gimbal_mount_*`），不读取 `common/config/seekers/<pod_model>.ini`。进入 `"Midcourse"` 首拍启动后台监测时二次校验 INI 中的 `seeker_type` 与本机 `pod_model` 映射的 `SeekerType` 一致，且两轴平台通道仅接受具备惯性视线角速度报文的艾晟 D65/D75（`aisheng-d65`、`aisheng-d75`），不一致或型号不支持则立即判任务失败。
- **后台就绪评估与 `50` Hz 闭环控制**：`[onboard_terminal].control_rate_hz`（范围 `1`～`500`，默认及随包 `50` Hz）决定独立控制线程周期 `update_dt_s = 1.0 / control_rate_hz`；`midcourse_onboard_terminal` 模式下飞控 `ATTITUDE` 遥测自动提频至 `max(telemetry_rate_hz, 100)` Hz。中制导阶段后台线程保持 `NotStarted` 态喂入新导引头帧与本机运动遥测评估 `ready`（捷联式强依赖 `omega_body_rad_s`；艾晟两轴平台按惯性视线角速度解算，不强依赖 `omega_body_rad_s`）；满足中制导交班信号且 `state = NotStarted && ready = true` 时，按 `[midcourse].enter_on_handover` 决定保持中制导或交班进入 `"OnboardTerminal"` 节点，原子下发 `Start` 切入 `Striking` 并在同一 Offboard 会话内以 `50` Hz 独占直发 NED 加速度设定值。
- **运行超时、失败与退出清理**：进入 `"OnboardTerminal"` 后取消雷达目标 `2` 秒本地缺失监测，并自接管打击起算 `[onboard_terminal].timeout_ms`（正整数，默认及随包 `60000` ms）。激活未能进入 `Striking`、算法进入 `Failed`（`TargetLost` / `SeekerTimeout` / `InvalidInput`）或异常退回 `NotStarted`、严格超过 `timeout_ms`、飞控断连、本机必需遥测无效（捷联含 `omega_body_rad_s`）或加速度下发失败时，立即向算法发送 `Stop`、退出 Offboard 切回 `Hold` 并上报 `TaskState(currentBehaviorTree = "AntiUav", currentNode = "OnboardTerminal", status = "Failed")`。任务停止、替换、失败、人工接管或进程退出清理时：停止中制导与 `50` Hz 控制线程、调用 `Stop` 复位算法、**仅在本次任务曾触发过自动锁定时**下发 `UnlockTarget`，并停止 Offboard 切回 `Hold`（人工接管保留飞控实际模式；不向飞控发送 `TUNNEL Stop`）。

## 6. 吊舱控制与目标管理

### 6.1 相机与吊舱控制

- **型号能力与断流保护**：艾晟 D75（`aisheng-d75`）、艾晟 D65（`aisheng-d65`，均使用 TCP 客户端，支持流式切帧与断线重连）与中科 D80（`zhongke_d80`，UDP）支持双轴连续速度（`SetRate`，
  `500` ms 无新输入自动停车）、单轴归零（`ZeroPitch`/`ZeroYaw`，保持另一轴最新实测角）、双轴指定角度（`SetAngles`）及框架电锁开关；捷联 A2416A
  （`jielian_a2416a`，TCP 客户端，支持流式切帧与断线重连）为固定光轴，不支持机械转向与电锁（拒绝时通过 `PodState.fields["控制提示"]` 反馈原因）。四款型号均支持左上原点 `[0, 1]`
  归一化图像坐标点选锁定（`LockClickTarget`）、自动锁定（`AutoLockTarget`，先开启检测再自动锁定）、取消锁定（`UnlockTarget`，退出自动模式并取消锁定）与
  目标检测开关。其中艾晟 D75 与艾晟 D65 为双可见光镜头型号，支持地面站幂等下发短焦/广角与长焦切换指令（`SwitchToWideLens` / `SwitchToTeleLens`；中科 D80 与捷联 A2416A 不支持，拒绝时通过 `PodState.fields["控制提示"]` 反馈原因）；真实 D75/D65 上电默认处于长焦模式，机载程序在建连或断线/遥测超时重连收到首份有效遥测时自动将其切换至短焦（广角）作为默认工作镜头，若运行期地面站手动切至长焦则保持人工选择（后续启动 `AntiUav` 任务亦不强行切回）。`PodState.seekerType` 上报公共 `plane::common::SeekerType` 枚举名（`TwoAxisGimbal` / `Strapdown` / `Unknown`），供地面站判断可执行的操作能力。
- **自动锁定退出规则**：自动锁定模式下，人工点选锁定、人工机械控制（含地面站 `SetAngles`，连续速度控制仅首帧执行一次退出动作）、关闭目标检测、打开电锁和实际触发镜头翻转的长短焦切换
  均先退出自动模式再执行（人工长短焦切换指令同时取消任务自动锁定维持）；单独开启目标检测、关闭电锁、已在目标焦段的幂等镜头切换及中制导未有效跟踪期间下发的任务 `SetAngles` 不退出自动模式。
- **状态上报与断线重连**：地面站 `PodCommand` 使用单播主题独立于飞行指令处理；`PodState` 按 `[camera].pod_state_report_hz`（必填正整数，单位 Hz，
  随包 `5` Hz）向地面站上报（型号特有状态使用中文键值对象 `fields`，视频流地址通过 `AgentInfo.videoUrl` 上报）。连续 `1` 秒无有效遥测时置
  `PodState.connected = false` 并清除过期控制测量；对端断开或遥测超时后自动重连并清空残余流缓冲。
- **原始状态帧转发**：启用导引头状态转发时，仅将通过帧长、帧头和校验和检查的厂商原始状态帧按接收顺序提交有界队列转发（非法帧不转发）：UDP 单帧对应单个数据报，
  串口采用 `raw 8N1`、无流控原字节连续写入。拥塞或断开时丢旧保新并每 `1` 秒重试恢复，不影响吊舱控制与 `PodState`（艾晟和捷联 SITL 借此将 `104` 字节原始帧
  转发至 PX4 桥接端口核对协议全字段）。
- 北向指令语义见 [地面站与机载交互流程：吊舱控制](../../common/docs/groundstation-onboard-flow.md#吊舱控制)，厂商协议与坐标换算见
  [`POD_PROTOCOLS.md`](POD_PROTOCOLS.md)（[公共指令和坐标](POD_PROTOCOLS.md#2-公共指令和坐标)、[型号映射](POD_PROTOCOLS.md#3-型号映射)）。

### 6.2 目标管理

- 机载接收公共 `GcsTarget` 报文，包含字符串航迹 ID `trackId`、Unix 毫秒时间戳 `timestamp_ms` 和 WGS84 位置 `geoPos`（`geoPos.altitude` 为海拔高度）；
  雷达入口已提供 WGS84 坐标，机载不做雷达坐标转换、轨迹平滑或视觉目标地理定位。
- 同一 `trackId` 仅接受 `timestamp_ms` 严格递增的数据（非法、重复或乱序数据直接忽略并记录原因），每条航迹按 `[midcourse].target_history_size` 保留最近 N 条历史。
- **目标缺失本地诊断提示**：`"AntiUav"` 任务创建成功后（从解锁/起飞阶段起监测，自动锁定前仅观察唯一候选，实际锁定后只监测锁定航迹；进入端到端 `"E2e"` 阶段后取消该监测；无任务和独立指令不提示），
  任务启动满 `2` 秒后若连续 `2` 秒未收到所需航迹有效更新，按 `2` 秒周期输出本地诊断提示（记录 `trackId`、上次接收墙钟时间及原始 `timestamp_ms` 或“从未收到”、
  按单调时间计算的未更新时长）；收到有效更新后重置间隔，任务停止、替换、人工接管、失败或完成时停止。此提示仅写本地日志，不改变任务超时与地面站告警行为。

## 7. 通信

所有对外协议 JSON、遥测报文、告警载荷与业务计算均保持原始数值精度。Zenoh 原生配置（`config/zenoh.json5`）关闭 UDP 组播发现（`scouting.multicast.enabled = false`），保留默认 peer 模式与 gossip，单次主动建链超时设为 `open_timeout = 2000` ms。

### 7.1 地面站

- 地面站可下发飞行指令、任务、任务中止、系统参数、吊舱控制与目标信息，机载收到合法 `TaskInfo`、`Command`（均要求 `messageId` 非空且载荷坐标/高度为有限数值）或除连续 `SetRate` 外的单次 `PodCommand` 后向 `sendToStation` 返回 `Ack`（`senderId`
  标识发送方，`SystemParam` 要求 `safeHeight_m` 为有限正数且不回发 `Ack`），并上报 `VehicleState`、`TaskState`、`PodState`、`MidcourseState`、`SelfCheckResult` 与 `Alert`；机间接收 `VehicleState` 时校验 `planeId` 与信封 `senderId` 一致且非本机 `plane_id`；视频流不由机载采集、处理或转发。
- `VehicleState.inair` 为布尔值（默认 `false`），直接取飞控 `in_air` 遥测缓存；接收时缺少该字段按 `false` 处理，字段存在但非布尔值时解码失败，
  飞控链路可用性仍由 `fcLinkState` 表示。
- **雷达航迹接入与友机过滤（`gcs_sim`）**：由配套地面站仿真/雷达适配进程 `gcs_sim`（非机载 `plane` 进程）默认监听 UDP `0.0.0.0:7790`，只处理
  `type = "radar_tracks"`（`schema_version = 1`，忽略版本差异、未知字段及径向速度/方位角等附加字段），仅发布 `state = "confirmed"` 航迹（空列表或仅含
  `coasting` 均为合法扫描）。`gcs_sim` 基于 `3` 秒有效期内的友机 Zenoh `VehicleState` 按 NED 速度外推至扫描时刻，以三维距离 `50` 米门限做全局一对一匹配
  剔除友机，未匹配的 `confirmed` 航迹按 `GcsTarget` 尽力发布（无 `Ack` 或重发）；友机未出现在雷达扫描中不阻塞当帧，但尚无友机状态或存在过期友机状态时整帧
  暂停转发，且每 `5` 秒至多输出一次接收统计。

### 7.2 节点信息与主动查询

- 机载按“先订阅 `sendToAll`、`plane/liveliness/*`、`station/liveliness/*` 并注册查询接口，再声明 `plane/liveliness/{planeId}`”顺序上线；通信启动及发现
  其他节点新上线或重连时向 `sendToAll` 广播本机 `AgentInfo`（`agentId = planeId`、`agentType = "Vehicle"`、配置 IP、`videoUrl` 与 `isSim`），按存活标记去重。
- 机载接收其他节点 `AgentInfo` 时校验载荷 `agentId` 必须与信封 `senderId` 一致；支持 `queryToAgent/{agentId}/AgentInfo` 主动查询并返回标准 `Message` 信封
  （失败时返回错误）。跨端握手与状态字段定义见 [状态上报](../../common/docs/groundstation-onboard-flow.md#状态上报) 与
  [节点上线与查询](../../common/docs/groundstation-onboard-flow.md#节点上线与查询)。

### 7.3 无人机间

- 第一版本支持最多 `8` 架无人机参与机间通信，支持 `VehicleState` 状态交换、指定飞机单播（`sendToPlane/{planeId}`）及面向除本机外节点的 `sendToAll`
  （无线通信优先单播承载，不要求网络层广播）。

### 7.4 可靠性

- 入站控制消息（`TaskInfo`、`Command` 及除 `SetRate` 外的单次 `PodCommand`）由机载回发 `Ack` 接收确认，并在同一通信会话内按最近 `1024` 条去重（接收队列上限由 `[communication].rx_queue_max` 配置，随包 `1024`；`SystemParam` 无 `Ack` 与会话去重）。机载发往 `sendToStation` 的消息一律采用尽力发送；`[communication].ack_timeout_ms`（随包 `500` ms）与 `ack_max_retries`（随包 `3`）仅约束机载在非 `sendToStation` 主题上的可靠消息重传。
- 实时状态与目标航迹允许丢失，接收端以最新有效状态为准，不逐条确认。

### 7.5 诊断信息上报

机载向 `sendToStation` 发送 `Alert { type, detail }`（`detail` 使用中文描述，保留飞控原文、原始级别、API 名、错误枚举和协议字段名），完整 12 类 `Alert.type` 如下：

| `type` | 触发时机与上报内容 |
| --- | --- |
| `low_voltage` | 实机飞控连接正常且电池电压低于安全告警阈值。 |
| `manual_takeover` | 自动执行期间飞控切入人工接管模式导致任务或指令中止（同次执行仅报一次）。 |
| `command_dispatch_failed` | 任意非 `SelfCheck` 独立飞行指令派发被拒（含自检互斥拒绝）或执行失败（含动作超时及航点/航线/前置调高飞控异常判败）。 |
| `flight_control_status_text` | 飞控 `Info` 及以上级别 `status_text` 原始级别与全文（过滤 `Debug`；同级别同文本 `5` 秒去重，重连重置去重状态）。 |
| `command_started` | 独立指令（含 `SelfCheck`）仲裁通过、准备执行时上报，包含指令类型与 `commandId`。 |
| `command_finished` | 独立指令（含 `SelfCheck`）完成、失败或中止时上报，包含指令类型、`commandId` 及派发错误、超时等明确原因。 |
| `task_started` | 任务仲裁通过、准备执行时上报，包含任务类型与 `taskId`。 |
| `task_finished` | 任务完成、失败、显式停止、被新内容替换或人工接管结束时上报，含任务类型、`taskId`、终态、已知行为树/节点及原因。 |
| `flight_control_command_started` | 调用低频飞控操作（解锁/上锁、起降/返航、自检、航线上传与启动、Offboard 启停/重启）前的动作名与关键参数（不展开完整航线）。 |
| `flight_control_command_failed` | 低频飞控操作失败，或周期 Offboard 设定值连续发送首次失败及失败原因变化（保留底层原始结果及未连接、参数无效等原因）。 |
| `flight_control_state_changed` | 飞控首次连接、断开、恢复，以及实际飞行模式、解锁/上锁、离地/着地变化（每次连接首份有效状态按当前状态上报，不误报切换）。 |
| `offboard_send_recovered` | 周期 Offboard 设定值接口从连续发送失败恢复成功时上报一次（高频正常设定值本身不上报）。 |

- 同一次执行严格遵循“先报一次开始、再报至多一次结束”，旧报文重传及迟到结果不重复产生生命周期事件；人工接管在产生一次 `manual_takeover` 的同时补齐结束事件。
- 待发 `Alert` 最多缓存 `256` 条（允许缓存通信启动前的诊断），队列满时淘汰最旧项并记录本地日志，停止后拒绝新入队；采用尽力发送，不提供持久化或断网历史补发。

## 8. 系统参数与安全

- 机载维护默认安全高度（`[system].safe_height_m`，随包 `20.0` m），支持启动配置加载和地面站运行时动态更新。
- 实机在飞控连接正常时持续监测电池电压，低于 `[safety].alert_voltage_threshold_v`（随包 `21.0` V）时向地面站发送 `low_voltage` 告警；第一版本低电压只告警，不自动返航、降落、中止任务或接管友机任务。
- 仿真飞机（`AgentInfo.isSim = true`）不执行低电压告警。

## 9. 非目标

第一版本不要求以下能力：

- APM 飞控；
- Body 机体系速度控制；
- 任务优先级、暂停恢复、等待队列或并行执行；
- 历史任务查询；
- 多机编队、机间避碰或其他机间协同决策（友机状态当前仅用于机载状态缓存及 `gcs_sim` 雷达友机航迹过滤）；
- 机载图像采集、视觉检测跟踪、视频推流、雷达坐标转换、目标轨迹平滑或视觉目标地理定位；
- 飞控内部的末制导开始条件和控制算法；
- 盘旋半径、电子围栏和禁飞区；
- 电池电量百分比；
- 固定的 CPU、内存、延迟或吞吐量指标。

## 10. 验收

需求是否满足以 [`TESTING.md`](TESTING.md) 定义的测试环境、验收场景与通过标准为准；未执行的硬件、导引头或跨端联调场景不得仅凭编译成功判定为通过。
