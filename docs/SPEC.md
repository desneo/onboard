# 产品规格

> 本文定义系统必须满足的业务能力、行为和边界，不描述具体代码结构。当前实现与使用方法见
> [`../README.md`](../README.md)，实现约束见 [`ARCHITECTURE.md`](ARCHITECTURE.md)，验收场景见
> [`TESTING.md`](TESTING.md)。

## 1. 系统定位

本系统是运行在无人机机载计算平台上的自主任务控制中心，负责：

- 连接 PX4 飞控并执行飞行动作；
- 管理本机、友机、地面站链路、任务和目标状态；
- 接收并执行地面站指令和任务；
- 编排反无人机任务；
- 与地面站及其他无人机通信；
- 上报运行状态和安全告警。

系统不实现飞控固件、地面站、摄像头驱动或中制导算法本身；中制导算法作为可信预编译库集成。

吊舱视频流中的检测和跟踪由导引头实现。机载程序完全移除 Perception 及图像相关能力，
不承担取图、图像预处理、视觉检测跟踪、图像推理或视频推流职责。

## 2. 运行环境

- 操作系统：Ubuntu 22.04；
- CPU 架构：x86_64、ARM64；
- 首要硬件平台：RK3588；
- 第一版本飞控：PX4；
- 飞控 UDP 连接默认使用场景 02 的 API/Offboard 端口 `14580`～`14589`；兼容旧 onboard payload
  配置的 `14280`～`14289`。连接端口位于上述任一范围时判定为仿真飞机，
  判定结果通过 `AgentInfo.isSim` 上报。

运行主日志默认直接写入 `logs/plane.log`，不按日期创建子目录；重启后追加。
单文件达到 50 MB 后按序号轮转，历史文件为 `plane.1.log` 至 `plane.5.log`，超过保留数量淘汰最旧文件。
全局日志级别由 `[logging].level` 配置，默认 `info`，支持 `trace`、`debug`、`info`、`warn`、
`error`、`critical` 和 `off`。程序运行中保存 `config/plane.ini` 后，文件日志和前台控制台须自动应用
新级别；配置文件不可读或级别非法时保留当前有效级别，恢复合法后继续热加载。其他配置修改后须重启生效。
普通 `[info]` 日志按 `[logging].flush_interval_ms` 周期批量刷新，默认 1000 ms，须为正整数；
非法值导致配置加载失败并保留原有效配置。没有后续日志时也须按周期刷新已有内容。
`[warn]`、`[error]` 和任务、指令、自检的成功、失败、中止结束摘要立即刷新。
前台与 `--no-console` 模式使用相同策略；正常退出前刷新剩余日志。
这里的刷新指 `fflush`，使内容进入系统文件缓存并可被 `tail` 读取，不提供 `fsync` 的断电持久化保证。

本项目人工编写的机载和 `gcs_sim` 日志摘要中，经纬度固定显示 6 位小数，高度固定显示 1 位小数，电压、速度、
加速度、角度、角速度和 `eta_seconds` 固定显示 2 位小数；四元数固定显示 4 位小数，
`thrust_body` 固定显示 3 位小数。显示时舍入；速度、加速度、角度、角速度、`eta_seconds`、四元数和
`thrust_body` 舍入为零时不保留负号。
协议 JSON、遥测报文、告警详情和业务计算沿用原始数据及其格式。

`[behavior_tree].tree_update_rate_hz` 指定行为树刷新频率，必填正整数，单位为 Hz。
起飞、降落、返航、高度调整、航点和航线节点按 `5 × tree_update_rate_hz` 次 tick 记录一次运行进度。
各节点分别从本次进入时开始计数，进入节点的 tick 计为第 1 次。
起飞运行和完成时记录本机状态缓存中的相对高度 `geoPos.height` 和海拔 `geoPos.altitude`。
飞控未连接或高度数值无效时显示「位置遥测不可用」。已连接且首个位置样本尚未写入时，显示缓存中的高度。
航点进度以 `10/100` 形式显示当前正在飞向的航点序号和总数，序号从 1 开始。尚未观测到飞控进入 `Mission` 模式前提示等待进入 `Mission` 模式及当前 `flight_mode`；进入 `Mission` 模式后收到飞控进度前提示等待遥测。
飞控每次收到 `MissionProgress` 回调时，记录 MAVSDK 原始字段 `current` 和 `total`。
飞控动作节点的结果日志记录执行结果，运行和结果日志均省略计时和 tick 次数。发生超时仍记录触发阈值。

### 2.1 机群部署

- 同一机群的板卡须能共用一份运行包和主配置。主配置的 `[deployment].profile` 必填且非空，
  随包默认选择场景 02 的 D75 平台式导引头（艾晟 `aisheng-d75`，安装直径 75 mm）仿真预置。只运行一架飞机时，也使用包含该飞机的预置。
- 每次部署以完整运行包为唯一来源，部署配置从包内生成，预置须以包内相对路径引用实际随包文件。
  部署不读取或继承板端已有配置；程序、`lib/`（核心动态库与 `lib/midcourse_algorithm.ini`）、脚本、主配置、`config/seekers/*.ini`、Zenoh 原生配置和全部预置全量同步，
  包外遗留部署文件删除，只保留运行目录的 `logs/` 及其中的 core。回退备份不作为配置来源。
- 完整运行包和配置引用必须在停止现有板端程序前校验，包无效时不得继续部署。
- 预置以飞机 ID 为节名，每架飞机配置唯一的板卡 IPv4 地址和飞控 URL，可配置吊舱型号、视频流地址、
  控制地址、吊舱通信本地源 IPv4，以及导引头状态原始帧转发开关和目的端点。启动时根据本机启用的
  非回环网卡 IPv4 地址与 `board_ip` 唯一确定本机配置，
  `pod_local_ip` 不参与飞机身份匹配。
- 预置可用 `[groundstation]` 的 `ip` 配置一个地面站单播 IPv4，地址须与所有板卡地址不同。机载监听本机 `board_ip` 的 TCP `7447` 端口，主动连接配置的地面站和所有其他飞机。连接列表先列地面站，再按 IPv4 数值升序列出友机，跳过本机。
- 飞机身份、飞控和吊舱连接只从预置读取，Zenoh TCP 连接和监听端点由预置统一生成。
  仅有本机且地面站地址缺省时，连接列表由 Zenoh 原生配置处理。
- 主配置或预置无法读取、`profile` 缺失或为空、预置的飞机 ID 或板卡 IP 重复、必填项无效、
  无法匹配或匹配多架飞机时，程序记录原因并在启动飞控和 Zenoh 前退出。
- 吊舱控制链路支持 `tcp://<主机>:<端口>`、`udp://<主机>:<端口>` 与 `serial:///绝对设备路径:<波特率>`。
  TCP 与 UDP 吊舱均必须配置 `pod_local_ip` 作为本地源 IPv4，并绑定系统分配的临时源端口；串口吊舱不要求 `pod_local_ip`。
  `pod_local_ip` 由 RK3588 的 Ubuntu 网络配置预先添加到对应网口；缺失、格式非法或绑定失败时只禁用吊舱控制，
  记录中文提示并在 `PodState` 中保持断开，不影响飞控、Zenoh 和其他模块启动。
- `pod_status_forward_enabled` 缺省为 `false`。启用时 `pod_status_forward_url` 必填，且必须为
  `udp://<单播 IPv4>:<端口>` 或 `serial:///绝对设备路径:<波特率>`。非法值导致配置加载失败；
  运行时目的地址不可用只使转发降级并重试，不影响其他模块。

### 2.2 开机自启和故障恢复

- 运行包支持在板端安装和卸载自启服务。安装时将板端时区设为 `Asia/Shanghai`（UTC+8 北京时间），设置失败时警告并继续安装；随后启动服务并登记开机自启，服务最早在系统开机满 10 秒时运行。卸载服务不恢复安装前的时区。
- 随包脚本支持后台服务和前台运行。主动停止服务取消待执行的重启，保留下一次开机自启。服务停止后可直接前台运行，应用日志同时输出到终端和日志文件。后台服务的应用日志只写日志文件。
- 启动脚本在前台、后台服务和 systemd 启动时检查时区名称。时区不是 `Asia/Shanghai` 或无法读取时，提示修复命令并继续启动。
- 服务模式下，崩溃或其他异常退出后等待 5 秒重启。60 秒内最多启动 5 次，超过限额进入失败状态，支持修复后重新启动服务。
- 安装时配置板端全局 core 路由，内核直接将 core 写入运行目录的 `logs/core/`，保留全部 core。卸载时移除服务管理的规则，在该规则仍生效时恢复安装前的路由，保留配置、日志和历史 core。

## 3. 飞控与状态

### 3.1 飞控连接

- 必须支持通过 UDP 或串口连接 PX4。
- 必须监测飞控连接建立、异常和恢复，并向业务模块提供当前链路状态。
- 飞控连接建立后，必须按 `[flight_control].telemetry_rate_hz`（正整数，默认 30 Hz）向 PX4 请求核心运动遥测（`position`、`velocity_ned`、`attitude_euler`）的发送频率，并在重连或设置失败时自动重试；着地状态与固定翼空速等慢变遥测保持独立低频请求，同时对当前机载链路未使用的默认高频 MAVLink 遥测流下发停发请求，避免无效解码开销。
- 飞控连接建立后，后台读取并缓存 `MPC_XY_VEL_MAX`、`MPC_Z_VEL_MAX_UP`、`MPC_Z_VEL_MAX_DN`、`MPC_ACC_HOR_MAX` 四项 PX4 系统参数并输出中文诊断日志（键名保持 PX4 原名）；断连时缓存失效，重连后重新读取。
- 飞控异常不得导致业务模块直接依赖 MAVSDK 或 PX4 细节。
- 必须将 MAVSDK 接收的 `STATUSTEXT` 以 `[info]` 写入运行日志，保留原始 `type` 和 `text`，不翻译飞控文本。
- 连接场景 02 的 SITL 端口并判定为仿真时，必须持续提供 MAVSDK `GroundStation` 心跳，以满足 PX4 的 GCS 预检；其他连接保持 `CompanionComputer` 身份。

### 3.2 飞机状态

系统必须维护本机和通过机间通信获得的友机最新状态，包括：

- WGS84 经纬度、椭球高和相对起飞点高度；
- Roll、Pitch、Yaw；
- NED 速度和空速；
- 电压、飞行模式和飞控连接状态。

旧状态被新状态替代后不得继续作为当前状态使用。

飞控模块直接维护本机最新状态真源，遥测回调原地更新对应字段，中制导与行为树经状态接口直读最新快照（无周期拷贝或双份状态缓存）。仅在飞控连接状态或电压变化时向状态监控发布事件，对外网络上报由通信模块按 `[system].state_report_period_ms` 独立低频周期拉取发送。

友机上下线使用 Zenoh liveliness 存活标记感知，只在上线、下线及恢复上线时打印日志。
位置、速度等状态报文更新缓存并发布内部事件，不逐条打印；不增加基于状态报文的业务离线计时。

### 3.3 状态上报

- 必须按可配置周期向地面站和其他无人机发送本机状态。
- 必须向地面站上报当前任务状态、行为树和执行节点。
- 无任务时上报无任务；独立 Command 不产生 Task 状态。
- 必须以 `station/liveliness/{stationId}` 存活标记作为地面站链路状态的唯一依据：任一地面站上线时连接，最后一个地面站下线时断开；业务报文不续期。

## 4. Command 与 Task

### 4.1 控制模型

- 任意时刻最多执行一个 Task 或一个独立 Command。
- 不维护任务队列或指令队列。
- 新控制内容到达时，立即终止当前内容并执行最新内容。人工接管时优先终止当前执行，清理完成后允许新下发的内容启动。
- 起飞前自检仅在空闲时执行。自检期间拒绝新的普通飞行指令和任务，人工接管、`Disarm` 和 `StopMotor` 优先。
- 同一通信会话内，已处理的 `TaskInfo` 和 `Command` 按 `senderId`、`messageId` 去重，重传仍返回 `Ack`。

### 4.2 基础指令

必须支持：

- Arm、Disarm、Takeoff、Land、RTL；
- Waypoint、Route、Hover；
- StopMotor、SelfCheck。

补充规则：

- 未指定起飞高度时使用当前默认安全高度。
- NED 速度是机载内部控制能力，不允许地面站直接下发。
- 中制导支持 NED 纯速度以及 Attitude Offboard。设定值必须校验、缓存，并以 50 ms 周期重发。
- StopMotor 只能由地面站人工触发，任务和其他机载模块不得自主触发。
- 指令完成必须依据实际状态判断，不能只依据指令下发成功。其中 `Takeoff` 须观测到飞控进入过 `Takeoff` 模式、确认在空中（`InAir`）并切换回 `Hold` 状态后才判定完成，使用普通行为树节点的默认超时 600 秒。
- Route 航线飞行不设置整体执行超时，持续等待飞控任务进度完成；新的 Task 或 Command 仍可中止并替换当前航线。
- `Waypoint`、`Route` 的 `Mission` 节点和 `Route` 前置的 `AdjustHeight` 节点均依据飞控实际状态监测异常：下发前须确认飞控已连接、已解锁且处于空中；下发 `StartMission` 后须在 `[behavior_tree].mission_start_timeout_ms`（默认 `3000` 毫秒，正整数）内进入 `Mission` 模式（任务已直接完成时除外）；运行期间若发生飞控断连或连接重建、意外上锁、离地状态丢失、航点总数异常变化，或在任务未完成时异常退出 `Mission` 模式（`Posctl`/`Stabilized`/`Hold` 仍由人工接管机制优先处理，并对 `Hold` 保留 `500` 毫秒兜底），均立即判定节点失败。失败详情包含实际 `flight_mode`、`armed`、`in_air`、航点进度及本次下发后飞控最近一条 `Warning` 及以上 `STATUSTEXT` 原文，并通过既有 `command_finished`（`status=Failed`）与 `command_dispatch_failed` 告警及时反馈地面站。
- Route 开始前必须通过当前位置的临时非穿越航点调整到首航点的相对起飞点高度；未起飞时先自动解锁并起飞到默认安全高度。
  高度调整使用普通行为树节点的统一超时配置 `behavior_tree.node_timeout_ms`；因未进入 `Mission` 或已切入非 `Mission` 模式而失败时不额外下发 `Hold`。
- `SelfCheck` 由地面端向指定飞机单播。飞机须连接 PX4，在有效遥测中处于地面、已上锁且飞行模式为
  `Posctl`、`Altctl`、`Stabilized` 或 `Manual`。自检下发普通解锁，确认实际解锁后立即执行普通上锁。
  每个动作返回后最多等待 3 秒确认实际解锁状态。两次确认均完成时自检通过，起飞由后续指令触发。
- 解锁可能已生效但确认失败时，只有在同一飞控连接上确认飞机仍在地面且保有控制权时才尝试普通上锁。
  人工接管后停止自动动作。正常停机时满足同样条件则尽力恢复上锁。
- 每架飞机通过 `SelfCheckResult` 返回本次 `commandId`、是否通过和结果详情。无法确认恢复上锁时须明确说明。
  `Ack` 只确认接收。重传使用同一报文 ID 时只补发接收确认。

### 4.3 任务

- Task 表达任务意图，不包含 Command 序列或 BehaviorTree 结构。
- Task 只能由地面站下发，其他无人机不得向本机下发。
- 收到 Task 后必须返回接收确认；确认只表示已经收到。
- 必须支持使用匹配的任务 ID 中止当前任务。
- 任务步骤顺序执行；任一步骤失败后不得继续后续步骤。
- 任务状态包括待执行、执行中、完成、中止和失败。任务执行失败时须立即向 `sendToStation` 上报一次
  `TaskState`，包含本次 `taskId`、`status = "Failed"` 及已知的行为树和节点；随后周期上报无任务状态。

### 4.4 人工接管

- 人工接管始终优先于自动任务和指令。机载依据当前 PX4 连接上报的实际模式切换判定接管。每次飞控连接的首个有效模式建立基线，飞前处于 `Position` 可以正常启动任务。
- 执行中切入 `Position`（`Posctl`）或 `Stabilized` 时立即中止。执行中非预期进入 `Loiter`（`Hold`）时中止。机载下发 `Hold` 属于正常流程；起飞动作中飞控完成起飞后自动切回 `Hold` 也属于正常交接，不参与接管判定，起飞完成由 `Takeoff` 节点按实际模式与离地状态判定。航点执行完成后的 `Hold` 需在 300 ms 内核对本次航点完成遥测。核对期间暂停后续自动控制下发，此间切入 `Position` 或 `Stabilized` 时仍立即中止。QGroundControl 切入这些模式按相同规则判定。
- 同一次执行只中止一次。停止旧执行的飞控指令、重试和 Offboard 设定值下发，清理时保留飞控实际模式。随后拨动遥控器或收到旧控制报文均不恢复旧执行。
- 机载停止当前自动控制后记录一次接管操作日志，包含触发判定的前后模式 `previous`、`value`、停止自动控制操作，
  以及中止的 `taskId` 或 `commandId`。`Hold` 核对失败或超时时保留首次进入 `Hold` 的前序模式，不被核对期间的后续模式覆盖。
  机载向地面站发送 `Alert`，其中 `type = "manual_takeover"`，`detail` 与接管操作日志一致。任务同时上报
  `TaskState::Aborted`。同一次执行只记录一次接管操作日志和发送一次告警，地面站对同一告警只提示一次。

## 5. 反无人机任务

`AntiUav` 编排中制导，并按配置决定满足交班条件后持续中制导或与飞控末制导交班，不恢复本地视觉处理。
末制导开始条件和控制算法由飞控负责，机载负责交班条件组合、命令下发和打击状态跟踪：

- 已在空中时先执行 `WaitTarget`，未在空中则按解锁状态执行 Arm／Takeoff 后执行 `WaitTarget`；
  只有收到任务启动 revision 之后且未超时的有效首帧，才进入 Midcourse；完整交班条件满足后是否进入
  `TerminalGuidance` 由 `terminal_guidance.enter_on_handover` 决定；
- 指定 `targetTrackId` 时锁定该航迹；未指定时只允许自动锁定唯一候选，多个候选必须失败；
- `[midcourse].target_history_size` 配置每航迹目标历史缓存帧数，同时作为中制导初始化所需的本次任务有效帧数 N。
  必须填写 5～30 的整数。执行引擎在反无任务启动时记录目标版本，任务启动前缓存不参与中制导算法初始化；
  从任务启动起收到的锁定航迹有效数据在 Arm／Takeoff 期间继续累计。进入 Midcourse 时已收到 N 帧时间戳严格递增且
  最新帧未超时的数据，就立即初始化算法并使用 Offboard；若起飞阶段已进入 Offboard，则继续使用该模式。
  历史不足时继续等待，最长等待 30 秒。
  初始化参考点使用本机起始位置。聚合算法使用 `update_dt_s` 作为固定制导周期，初始化与增量量测保留原始时间戳；
- `[midcourse].target_timeout_ms` 配置当前目标连续无有效更新的超时阈值，单位为毫秒，必填正整数。
  `WaitTarget` 在 Midcourse 前等待本次任务首帧，并检查最后接收时间；零帧或仅有已超时帧时不得创建
  中制导会话。此后每帧被本次任务接受的锁定航迹数据都重新开始计时；恰好等于阈值时仍运行，
  严格超过阈值后在下一次 BT tick 失败。重复、乱序和其他航迹的数据不计入本次 N 帧，也不刷新计时；
  失败 tick 不再调用算法或下发控制。
  目标更新超时不适用于 Arm／Takeoff；
- 主配置 `config/plane.ini` 不包含 `[midcourse_algorithm]` 节，机载不维护算法与平台参数的字段映射，也不从飞控参数缓存覆盖算法速度或加速度限值。
  中制导算法与平台共享配置来自随包打包到 `lib/midcourse_algorithm.ini` 的 INI 文件（含 `[midcourse_algorithm]` 节），
  主配置通过 `[midcourse].algorithm_config_file` 指定其路径（缺省及随包值为 `lib/midcourse_algorithm.ini`），启动加载配置时校验文件可读且包含 `[midcourse_algorithm]` 节；
- `MidcourseSeekerType` 由机载按部署预置的 `pod_model` 确定：`jielian_a2416a` 为 `Strapdown`，`aisheng-d75` 和 `zhongke_d80` 为
  `TwoAxisGimbal`；未知或未配置的型号不得启动中制导。两轴导引头静态参数按型号存放在独立 INI 文件
  `config/seekers/aisheng-d75.ini` 与 `config/seekers/zhongke_d80.ini` 的 `[seeker]` 节中，包含
  `mount_yaw_deg`、`mount_pitch_deg`、`az_min_deg`、`az_max_deg`、`el_min_deg`、`el_max_deg`、
  `az_rate_max_deg_s`、`el_rate_max_deg_s`、`state_timeout_s` 九项度数/秒制必填参数。主配置通过
  `[deployment].seeker_config_dir`（随包值为 `config/seekers`）指定导引头配置目录；两轴型号启动加载时自动解析
  `<seeker_config_dir>/<pod_model>.ini` 并校验文件可读且含 `[seeker]` 节，捷联 `jielian_a2416a` 不要求也不读取导引头 INI 文件。
  中制导会话首拍（等待 N 帧雷达历史前），两轴型号调用 `MidcourseAlgorithm::initSeekerFromIni(ini_path, seeker_type, error)`
  加载 `[seeker]` 配置（由算法库内部解析并换算为弧度与 rad/s），用于约束交班候选和吊舱角度跟踪，并以 `state_timeout_s`
  判定重复或失效的反馈并输出 `Hold`；捷联型号不调用 `initSeekerFromIni`（算法默认捷联式）。
  中制导运行期间（尚未进入末制导且未发生人工机械接管），只要导引头未处于有效跟踪状态
  （当前无有效吊舱遥测或有效遥测中 `跟踪有效=false`），机载在每个留在中制导的成功 `update` tick 使用本机实际姿态生成
  body→NED 四元数，将艾晟或中科的实际偏航／俯仰角和角速度由 deg／deg/s 转换为 rad／rad/s，调用
  `updateGimbal()`；`AngleTrack` 的 `az_rad/el_rad` 直接转换为右偏航为正、上俯仰为正的
  `yaw_deg/pitch_deg`，通过 Camera Control 下发最新任务 `SetAngles`（不交换轴或反号，且不退出已启用的自动锁定）。
  当导引头处于有效跟踪状态（`跟踪有效=true`）时暂停调用 `updateGimbal()` 并清除待发任务角度；目标丢失
  （`跟踪有效` 恢复 `false` 或遥测失效）且仍在中制导时立即恢复调用 `updateGimbal()` 重新指向目标。
  `Hold` 清除待发任务角度，不发送回零或零速；
- 本次任务收齐 N 帧严格递增雷达历史后，机载以行为树 tick 周期 `update_dt_s = 1.0 / tree_update_rate_hz` 调用
  `MidcourseAlgorithm::initFromIni(history, ned_ref, ini_path, update_dt_s, error)` 完成初始化（传入的 `update_dt_s` 覆盖算法 INI 中同名周期）。
  `MidcourseAlgorithm::initSeekerFromIni`（仅两轴型号）、`MidcourseAlgorithm::initFromIni` 与 `MidcourseAlgorithm::updateTarget`
  的每次调用均以 `[info]` 按调用顺序记录完整输入（其中 `initSeekerFromIni` 记录 `ini_path` 与 `seeker_type`，
  `initFromIni` 记录逐帧 `history`、`ned_ref`、`ini_path`、`update_dt_s`、`trackId` 与 `seeker_type`）、
  返回值和原始 `error`；算法库自身同时输出 `[配置]` 指纹与参数摘要。`update` 的完整输入输出按 1 Hz 成对记录，
  会话首次调用和调用失败时立即记录；有效控制输出包含实际指令类型及全部字段，
  `yaw_rad` 或 `quat_body_to_ned` 为空时明确记录 `nullopt`，`update` 失败时标记无有效输出，
  不重复附加会话号、调用号或更新号。输出完整记录 `eta_seconds`、`following`、
  `terminal_confirmed` 和 `handover_ready`；
  每个 BT tick 将飞控实际航向由度转换为弧度传给算法并调用 `update`；有效输出首次满足
  `midcourse.handover_signal` 指定的信号为 `true` 时
  先请求导引头自动锁定，再下发本 tick 中制导控制，随后调用 `getTelemetry()` 刷新展示遥测快照并检查飞控末制导状态。
  若本 tick 满足完整交班条件且 `enter_on_handover=true`，则结束任务云台角度控制并交班进入末制导；否则仍留在中制导，
  两轴模式在注入本 tick 新雷达量测前按上述有效跟踪状态规则调用或暂停 `updateGimbal()`（调用返回 false、姿态缺失或输出非法时
  清除待发角度、限频记录 `[warn]`，但不中断本 tick 飞行控制），随后按时间顺序用全部新雷达测量调用 `updateTarget`，
  使新估计在下一 tick 生效；
  `getTelemetry()` 失败时仅限频记录 `[warn]`，不中断中制导控制；
  中制导阶段按 `camera.pod_state_report_hz` 周期向 `sendToStation` 上报 `MidcourseState`（飞机 ID 取信封 `senderId`，保留算法原字段名，`phase` 与 `trajectory_kind` 使用枚举名字符串，`trajectory_points` 仅含前 `trajectory_point_count` 个有效采样点）；交班、失败、中止、人工接管或关闭退出中制导后立即清空快照并停止上报；
- 默认的 `Velocity` 档以及 `VelocityAcceleration` 档均下发纯 NED 速度与航向（不含加速度前馈），算法未提供期望航向时保持当前航向。
  `Attitude` 档下发由四元数和推力换算得到的姿态及推力设定值；
- 导引头型号不支持或配置文件缺失、`initSeekerFromIni/initFromIni/update/updateTarget` 调用失败、飞行控制输出校验或飞控下发错误时，
  整个 `AntiUav` 任务失败，停止 Offboard 并重置中制导会话。机载日志记录失败原因并向地面站上报任务失败状态；
  `updateGimbal` 调用或云台输出错误按前述规则仅告警并停止本拍吊舱角度下发；
- 第 N+1 帧到达前允许算法输出悬停。算法 `target_invalid_grace_s` 的预测宽限期默认 3 秒，
  宽限期结束后、机载目标更新超时前，继续执行算法返回的保持指令；
- 目标更新超时以明确的中文日志记录 `trackId`、未更新时长和实际配置阈值，
  本次任务从未收到首帧或后续更新中断时须明确说明。首帧门控超时不创建中制导会话；运行期超时使整个
  `AntiUav` 任务失败，停止 Offboard、清空设定值、
  重置中制导会话、取消目标需求并上报 `TaskState::Failed`；恢复收到目标数据不会恢复旧任务。
  30 秒初始化数据收集上限继续生效，目标更新超时可提前结束等待；
- `[midcourse].handover_signal` 指定中制导满足判断（自动锁定触发、交接提示及交班条件）使用的算法输出信号，
  合法值为 `handover_ready` 或 `following`，缺省及随包值为 `handover_ready`，非热加载；非法值导致配置加载失败并保留原配置。
  算法内部末端确认保持关闭，机载不调用 `notifyHandoverConfirmed()`。有效 `MidcourseAlgorithm::update`
  输出首次满足当前配置信号为 `true` 时，任务层立即声明自动锁定期望，不以本 tick 后续目标检查或
  中制导设定值下发成功为前置条件，也不依赖另一未选信号；当前配置信号为 `false` 时不得声明。
  同一 `AntiUav` 只声明一次，信号持续为 true 或再次进入 true 均不重复声明。
  Camera Control 立即执行 `AutoLockTarget`，未确认时每 250 ms 重试：艾晟以
  `自动锁定已启用=true` 确认，捷联和中科以 `跟踪有效=true` 确认；1 秒仍未确认后按 1 Hz 限频告警，
  不直接使任务失败。中制导会话期间，人工 `SetRate`、单轴归零或 `SetAngles` 锁存为本次中制导会话人工接管，
  清除待发任务角度并停止后续 `updateGimbal()` 调用（后续导引头丢目标也不再恢复）；若人工接管发生在首次
  满足配置信号之前，不阻止稍后由配置信号触发的 `AutoLockTarget`，新中制导会话重新允许算法角度控制。
  自动锁定触发后的人工点选、人工机械控制、关闭检测、打开电锁或人工取消仍会取消任务自动锁定期望，本次任务不再自动恢复；
  中制导在未处于有效跟踪状态期间下发的任务 `SetAngles` 不退出自动锁定，也不取消任务自动锁定期望；
- 自动锁定请求后仍须下发本 tick 最后一帧中制导设定值，再读取飞控末制导状态。只有本 tick
  满足 `midcourse.handover_signal` 指定信号为 `true`，且状态属于当前连接、距最后接收不超过
  `terminal_guidance.status_validity_ms`（随包 200 ms）、
  `ready=true/state=NotStarted` 时才构成完整交班条件；Midcourse 启动不以前置末制导状态为门槛，状态缺失、过期或
  不是 `NotStarted` 时记录 `[warn]` 后继续初始化算法并启动 Offboard；每当实际记录的
  `MidcourseAlgorithm::update` 输出满足当前配置信号为 `true` 时，紧接着单独记录一行
  “中制导已具备交接: handover_signal=<handover_ready|following>”；
- `terminal_guidance.enter_on_handover` 缺省及随包值为 `true`，且不热加载。设为 `false` 时，完整交班条件满足后继续逐 tick
  调用中制导算法并下发控制，不释放设定值发布权、不发送 `Start`、不进入 `TerminalGuidance`；条件每次由不满足变为
  满足时记录一次明确的中文提示。设为 `true` 时执行交班：交班 tick 已按“自动锁定请求（若首次）、最后一帧中制导设定值、
  飞控末制导状态检查”的顺序完成处理，随后结束任务云台角度控制、停止
  机载设定值定时重发并发送 `Start`，但不主动退出 PX4 Offboard；任务随后进入 `TerminalGuidance`，不得让中制导和
  末制导持续并发写入控制设定值；
- 飞控通过标准 MAVLink `TUNNEL` 周期上报 3 字节 `[ready,ready_msg,state]`；机载通过同一通道下发
  只包含 `desired_state` 的 `Start/Stop`。命令为幂等期望状态，不增加业务序号或独立 ACK。`ready` 是交班判断的
  唯一依据；`ready_msg` 低四位只用于目标识别、飞机解锁、高度条件和遥控器打击开关诊断，不参与交班判断；
- 机载在首次收到状态或 `ready/ready_msg/state` 任一字段变化时记录状态。高度条件位无论为 0 或 1，均附带
  当前飞控连接最新位置遥测的 `geoPos.height`；当前连接无有效位置遥测时记录“不可用”。机载不得按高度值复算
  飞控算法的判断；`ready_msg` 保留位非零或与 `ready` 不一致时只告警，不拒绝状态；
- 打击状态包括 `0=NotStarted`、`1=Striking` 和 `2=Failed`。机载每 50 ms 重发 `Start`，超过
  `terminal_guidance.start_timeout_ms`（随包 200 ms）未进入 `Striking` 则失败；`Striking` 保持任务执行中，
  直到 Task Stop、任务替换、人工接管、异常或进程退出；`Failed` 或状态超过
  `terminal_guidance.status_timeout_ms`（随包 1000 ms）未更新使任务失败，`Failed` 保持到收到 `Stop`；
- 飞控连接代次变化时旧打击状态立即失效。飞控只有收到新的末制导 uORB 状态后才允许按
  `DYT_TG_STAT_HZ` 限频上报，不得用缓存状态掩盖算法停发；该参数默认 20 Hz，是本功能唯一新增的 PX4 参数；
- Stop、任务替换及异常退出必须先幂等发送 `Stop`；本任务触发过自动锁定时随后通过 `UnlockTarget`
  退出自动模式并取消当前跟踪，再执行 Offboard 清理并进入 Hold。人工接管执行同样的末制导 Stop、
  导引头清理和机载设定值清理，但保留飞控实际模式，不得主动进入 Hold。`Stop` 每 50 ms
  重发，最长 `terminal_guidance.stop_timeout_ms`（随包 200 ms）或收到首次 `Stop` 之后发布的 `NotStarted`，
  不得把清理前缓存的 `NotStarted` 当作确认；清理前已经为 `NotStarted` 时仍须在整个清理窗口重发，除非
  先观察到非 `NotStarted` 再恢复为 `NotStarted`。停止清理不构成下一任务启动中制导的前置门槛；
  中制导会话和设定值缓存同步清理；
- 末制导算法未交付时，PX4 SITL 使用 `dyt_tg_sim` 按正式 uORB 契约模拟持续打击、失败、启动超时和状态更新超时。
  模拟模块不进入实机启动配置，也不作为生产降级能力。

## 6. 图像职责边界与目标管理

### 6.1 图像能力移除范围

- 完全移除 Perception 实现、接口、事件和 DisabledPerception 占位实现。
- 移除机载图像采集、预处理、检测跟踪、画面叠加、编码及视频推流相关内容。
- 移除对应视觉插件管理、模型及算法配置、图像配置项、构建依赖和媒体测试要求。
- 保留通用 PluginManagement 模块，当前可为空实现，用于后续非图像插件扩展。
- 启动和部署不检查或安装图像模型、RKNN、视觉插件及媒体运行库。
- 导引头状态和人工机械控制由相机控制模块接入，末制导控制独立于该接口。

### 6.2 相机／吊舱控制

- 艾晟 D75（`aisheng-d75`）使用 TCP 客户端（`TCP_NODELAY`、流式切帧与断线重连），中科 D80 使用 UDP，二者均支持连续双轴速度、单轴归零和指定双轴角度指令。单轴归零保持另一轴的最新实测角，速度断流 500 ms 时停车。捷联 A2416A 为固定光轴，使用 UDP 提供状态上报与目标控制。
- 三款型号接收左上原点的 `[0, 1]` 归一化图像坐标并执行点选锁定，也支持自动锁定、取消锁定和目标检测开关。
  `AutoLockTarget` 无附加字段，先开启目标检测，再要求导引头自动选择视频目标进行锁定；`UnlockTarget`
  退出自动模式并取消当前锁定。自动模式运行时，人工点选锁定、人工机械控制（含地面站 `SetAngles`）、关闭目标检测和打开电锁
  先退出自动模式再执行，连续速度控制只在首帧执行一次退出动作；单独开启目标检测、关闭电锁，以及中制导任务在导引头未处于有效跟踪
  状态时下发的任务 `SetAngles` 不退出自动模式。
  艾晟和中科支持电锁开关；捷联不支持机械转向和电锁，拒绝时通过 `PodState.fields["控制提示"]`
  反馈原因。`PodState.canMove` 只表示机械转向能力，不表示点选、自动锁定、取消锁定或目标检测能力。
- 地面站 `PodCommand` 使用指定飞机的 Zenoh 单播主题，与地面站飞行指令独立；`AntiUav` 任务可在
  满足 `midcourse.handover_signal` 指定信号时通过相同 Camera 能力声明任务自动锁定期望。`PodState` 按
  `camera.pod_state_report_hz` 指定的频率向地面站上报，该项必填正整数，单位为 Hz。型号特有信息使用中文键值对象，连续 1 秒无有效遥测时标记断开并清除过期测量。
- `debug` 日志在 `PodState` 成功发布后记录完整 `payload`，用于核对 `fields` 的实际键值；默认 `info` 级别不输出该高频日志。
- 相机控制接口处理控制帧和遥测帧。吊舱传输层通过专用异步 I/O 线程接收 UDP、TCP 或串口遥测数据，字节到达后立即回调通知相机控制工作线程提取最新控制测量（云台角、角速度、跟踪与自动锁定状态）并缓存最新原始帧；`PodState.fields` 中文键值字典仅在对外读取 `PodState`（由通信模块按 `camera.pod_state_report_hz` 低频拉取）时按需组装。预置记录型号、本地源地址和控制地址，视频流地址通过
  `AgentInfo` 上报。吊舱 TCP/UDP socket 在连接远端前均绑定 `pod_local_ip:0`；配置或绑定失败时吊舱控制
  降级为不可用，主程序继续运行。TCP 对端断开或遥测超时后自动重连并清空流拆帧缓存。
- 启用导引头状态转发时，型号驱动将每个通过帧长、帧头和校验和检查的厂商原始状态帧
  按接收顺序提交转发，非法候选帧不转发。UDP 一帧对应一个数据报；串口使用 raw 8N1、
  无流控并按原字节连续写入。转发使用有界队列，拥塞或断开时丢弃旧状态帧，每秒重试恢复，
  不改变吊舱连接状态、控制调度或 `PodState`。
- 艾晟和捷联 SITL 将 104 字节原始状态帧转发到 PX4 型号桥接端口；桥接模块校验并解析后发布
  `dyt_aisheng_telemetry`。联动验收须按设备时间戳关联原始帧与 uORB 样本，并核对除 PX4 本地
  `timestamp` 外的全部协议字段。
- 三款导引头的厂商接口来源、控制帧映射、坐标换算和 SITL 验证边界见
  [`POD_PROTOCOLS.md`](POD_PROTOCOLS.md)。

### 6.3 目标管理

- 本地目标管理不再订阅 Perception 检测事件或保存本地图像检测结果。
- 机载使用公共 `GcsTarget`，包含字符串航迹 ID `trackId`、Unix 毫秒时间戳 `timestamp_ms` 和 WGS84 位置 `geoPos`，其中 `altitude` 为海拔高度。
- 同一航迹只接受时间戳严格递增的数据，每个目标按 `midcourse.target_history_size` 保留最近 N 条历史。
- 每个严格递增且被接受的目标都立即记录 `info`，包含 `trackId`、`timestamp_ms`、`history_size`、
  全局递增 `revision` 和完整 `geoPos`。非法、重复或乱序数据记录忽略原因及原始字段。
- `AntiUav` 任务创建成功后，从 Arm／Takeoff 阶段起监测所需目标。任务开始至少 2 秒后，
  连续 2 秒未收到该航迹有效更新时，每 2 秒记录一次 `info` 提示；无任务和独立 Command 不提示。
  提示包含 `trackId`、本机上次接收的可读时间及其时区偏移、原始 `timestamp_ms` 和实际未更新时长。
  从未收到时明确显示“从未收到”和 `timestamp_ms=<无>`，未更新时长从任务开始计算。
- 提示使用本机单调时间判断间隔，显示时间使用墙钟；任务开始前的陈旧缓存保留真实接收时间。
  其他航迹、非法、重复和乱序数据不刷新所需航迹的接收时间；有效更新恢复后重新计算 2 秒间隔。
  自动模式在锁定前仅观察唯一候选，多候选不误报缺失；实际锁定后只监测锁定航迹。
  任务停止、替换、人工接管、失败、完成或退出时停止提示。此提示仅记录本地日志，
  不改变现有初始化超时、任务控制及地面站告警行为。
- 雷达入口已提供 WGS84 坐标；本版本不做雷达坐标转换、视觉目标地理定位或轨迹平滑。

## 7. 通信

### 7.1 地面站

地面站至少能够下发指令、任务、任务中止、系统参数和目标信息，并获取：

- 本机状态；
- 当前任务状态；
- 中制导阶段算法遥测状态（`MidcourseState`）；
- 系统告警；
- 任务接收确认。

视频流不由机载程序采集、处理或转发。

本机和友机的 `VehicleState.inair` 为布尔值，表示飞控报告的是否离地，默认 `false`。
本机状态直接取已有的飞控 `in_air` 遥测缓存，并随 `VehicleState` 广播。接收时缺少该字段取
`false`，字段存在但不是布尔值时解码失败；链路是否可用仍由 `fcLinkState` 表示。

机载收到合法 `TaskInfo` 或 `Command` 后交给任务调度，并向 `sendToStation` 返回 `Ack`。
`senderId` 用于标识发送方，机载按报文类型和内容处理控制消息。

配套 GCS 雷达入口默认监听 UDP `0.0.0.0:7790`，只处理 `radar_tracks`：

- 雷达 UDP 对外只有 `type=radar_tracks`、`schema_version=1` 一种协议报文，每个扫描周期发送一个完整数据报；
- `tracks` 为空、仅含 `state=coasting` 或同时含 `confirmed`/`coasting` 都是合法扫描；只发布 `state=confirmed` 的航迹；
- 忽略 schema 版本差异和未知字段，其他 `type` 不参与业务处理；
- 7790 只承载雷达扫描，不要求包含防守飞机航迹；友机坐标来自 Zenoh `VehicleState`；
- 友机状态按发送方缓存 3 秒，按 NED 速度外推到扫描时间，使用三维距离做全局一对一匹配；
- 50 米内实际匹配到的友机航迹被过滤，未匹配的 confirmed 航迹作为靶机发布；
- 友机没有出现在雷达扫描中不阻塞该帧；尚无友机状态或存在过期状态时整帧暂停转发；
- 靶机数据按公共 `GcsTarget` 尽力发布，不增加 Ack 或重发。雷达扫描中的径向速度和方位角作为额外字段忽略。

### 7.2 节点信息与主动查询

- 飞机和地面站以公共 `AgentInfo` 广播节点信息。机载填写 `agentId = planeId` 和 `agentType = Vehicle`，从配置读取 IP 和视频地址，从仿真判定读取 `isSim`。
- 机载先订阅 `sendToAll`、`plane/liveliness/*` 和 `station/liveliness/*` 并注册查询接口，再声明 `plane/liveliness/{planeId}`。通信启动和发现其他节点上线或重连时，机载向 `sendToAll` 发布本机 `AgentInfo`，按存活标记去重。
- 机载接收并校验其他节点的 `AgentInfo`，要求 `agentId` 与信封的 `senderId` 一致。
- 支持 Zenoh 原生 get/queryable 查询 `queryToAgent/{agentId}/AgentInfo`，返回标准 `Message` 信封。查询失败时返回错误。
- 查询读取节点元数据，视频地址用于下游播放。

### 7.3 无人机间

- 第一版本支持最多 8 架无人机参与业务通信。
- 必须支持状态交换、指定飞机单播和面向其他节点的 `sendToAll`。
- `sendToAll` 表示投递给除本机外的节点，不要求使用网络层广播；无线通信优先单播。

### 7.4 可靠性

- 任务、指令等控制消息必须具备接收确认和可靠传输机制。
- 实时状态允许丢失，以最新有效状态为准，不逐条确认。

### 7.5 诊断信息上报

机载通过 `sendToStation` 发送 `Alert { type, detail }`，便于地面站粗略定位飞控与任务执行问题。
`detail` 使用中文描述，保留飞控原文、原始级别、API 名、错误枚举和已有字段名。

| `type` | 上报内容 |
| --- | --- |
| `flight_control_status_text` | 飞控 `Info` 及以上的 `status_text` 原始级别和完整文本，过滤 `Debug`。 |
| `command_started`、`command_finished` | 独立指令（含 `SelfCheck`）开始、完成、失败或中止，包含指令类型、`commandId` 和结果原因。 |
| `task_started`、`task_finished` | 任务开始和结束，包含任务类型、`taskId`、最终状态、已知行为树和节点及原因。结束包括完成、失败、显式停止、被新控制内容替换和人工接管。 |
| `flight_control_command_started` | 实际调用低频飞控操作前的动作名和关键参数，覆盖任务内动作、自检、航线上传和启动，以及 Offboard 启动、重启和停止；不展开完整航线。 |
| `flight_control_command_failed` | 飞控操作名和失败原因，保留 MAVSDK 原始结果，也包含未连接、参数无效等无法下发的原因。 |
| `flight_control_state_changed` | 首次连接、断开、恢复，以及实际模式、解锁/上锁、离地/着地变化。每次连接首份有效状态按当前状态上报，不误报为状态切换。 |
| `offboard_send_recovered` | 周期 Offboard 设定值接口从连续失败恢复成功；只表示接口恢复成功。 |

- 相同级别和文本的 `status_text` 在 5 秒内只报一次，不同文本或级别立即上报，重连重置去重状态。
- 周期 Offboard 速度、加速度、姿态和推力设定值不上报；连续发送失败只报首次和原因变化，恢复时报一次。
- 开始事件在仲裁通过、准备调用执行引擎时上报；同一次执行先报开始，再报至多一次结束。
  旧报文重传及迟到结果不重复产生生命周期事件；普通节点的派发错误、超时和明确失败原因必须进入结束详情。
- 保留 `TaskState`、`SelfCheckResult`、低电压、人工接管和指令失败上报。
  人工接管仍只产生一次 `manual_takeover`，并补齐对应执行的结束事件。
- Alert 由通信线程从最多 256 条的队列发送，允许缓存通信启动前的诊断。
  队列满时淘汰最旧消息并记录本地日志，停止后拒绝新入队。
  发送采用尽力发送，不增加持久化或断网历史补发；进程退出期间的诊断不保证送达。

## 8. 系统参数与安全

- 必须维护默认安全高度，支持启动配置和地面站运行时更新。
- 实机必须在飞控连接正常时监测低电压，并向地面站发送告警。
- 第一版本低电压只告警，不自动返航、降落、中止任务或接管友机任务。
- 仿真飞机不执行低电压告警。

## 9. 非目标

第一版本不要求：

- APM 飞控；
- Body 坐标系速度控制；
- 任务优先级、暂停恢复、队列或并行执行；
- 历史任务查询；
- 雷达坐标转换、目标轨迹平滑或视觉目标地理定位；
- 飞控内部的末制导开始条件和控制算法；
- 盘旋半径、电子围栏和禁飞区；
- 电量百分比；
- 固定 CPU、内存、延迟或吞吐量指标。

## 10. 验收

需求是否满足以 [`TESTING.md`](TESTING.md) 中的对应场景为准。未执行的硬件或联调场景不得仅凭编译成功判定为通过。
