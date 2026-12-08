# 系统架构与工程规范

> 本文定义实现架构、模块边界、工程目录、编码依赖和验证交付规范。业务要求见
> [`SPEC.md`](SPEC.md)，使用方法见 [`../README.md`](../README.md)，测试细则见
> [`TESTING.md`](TESTING.md)。修改代码、依赖或构建方式前应阅读相关章节。

## 1. 信息与变更原则

信息发生冲突时按以下顺序处理：

1. 用户最新明确要求；
2. 现有代码、配置和测试体现的实际行为；
3. 已确认的产品与架构文档；
4. 开发者或 Agent 的推测。

不得静默处理冲突。涉及产品行为、架构边界或外部接口变化时，应先说明影响并等待确认。

实现遵循：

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
 PX4 / Camera control
```

核心职责关系：

- Task 表达“做什么”；
- Task Execution Engine 决定执行策略；
- BehaviorTree 负责步骤编排和状态判断；
- Capability Module 提供明确能力；
- Adapter 和 Plugin 隔离具体外部技术。

## 3. 模块边界

Perception、检测节点、视觉目标接口和视频推流已完全移除，不保留 DisabledPerception。
Camera Control 管理吊舱生命周期和命令调度，按 `pod_model` 选择 `PodDriver`。驱动负责型号协议，
`PodTransport` 负责吊舱帧收发，独立的状态帧转发器将驱动已验证的原始帧输出到 UDP 或串口。
中制导通过 common 中的唯一公共接口
直接链接 `libmidcourse_alg.so`，不通过 Plugin Management 或 Pluma 加载。构建及运行不依赖
OpenCV、RGA、Pluma 或 RKNN。
Midcourse Controller 在中制导会话首拍（等待 N 帧雷达历史前）按 `pod_model` 确定 `MidcourseSeekerType`：捷联 `jielian_a2416a` 为
`Strapdown`，艾晟 `aisheng-d75` 和中科 `zhongke_d80` 为 `TwoAxisGimbal`；两轴型号调用 `MidcourseAlgorithm::initSeekerFromIni`
加载 `<seeker_config_dir>/<pod_model>.ini` 的 `[seeker]` 节（由算法库内部解析度数/秒制参数并换算为 rad 与 rad/s，供交班候选规划和角度跟踪使用），
捷联型号不调用 `initSeekerFromIni`（算法默认捷联式）。收齐本次任务 N 帧严格递增雷达历史后，控制器以行为树 tick 周期
`update_dt_s = 1.0 / tree_update_rate_hz` 调用 `MidcourseAlgorithm::initFromIni` 加载随包打包的 `lib/midcourse_algorithm.ini`
（`[midcourse_algorithm]` 节），机载不维护算法与平台参数的字段映射，也不从飞控参数缓存覆盖算法限值。
每个留在中制导的成功 `update` 后，若未发生人工机械接管且导引头未处于有效跟踪状态，控制器使用本机
body→NED 四元数和实际吊舱反馈调用 `updateGimbal()` 并下发任务 `SetAngles`（不退出自动锁定）；导引头处于有效跟踪状态时
暂停调用并清除待发任务角度，丢目标后立即恢复；Camera Control 只保留最新任务角度，工作线程下发前二次校验跟踪状态，
人工机械指令可锁存接管本次会话。机载不调用 `notifyHandoverConfirmed()`。
Midcourse Controller 通过 Camera Control 声明任务自动锁定期望：按 `midcourse.handover_signal`
（可选 `handover_ready` 或 `following`，默认 `handover_ready`）判定中制导条件满足，有效算法输出首次满足时先请求自动锁定，再下发本 tick 中制导设定值并检查飞控末制导准备状态；
未选中的另一信号不参与自动锁定触发或交班判断。正式交班进入末制导时停止任务云台角度控制。
完整交班条件及是否进入末制导仍由飞控状态和 `terminal_guidance.enter_on_handover` 决定。
通用 Plugin Management 模块保留在 `src/plugin`，当前为空实现，仅接入模块生命周期，供后续插件扩展。
`AntiUav` 编排 Arm／Takeoff／WaitTarget／Midcourse／TerminalGuidance，不包含本地视觉或飞控内部末制导算法；
独立飞行指令保持可用。

| 模块 | 主要职责 |
| --- | --- |
| Core Runtime | 配置、日志、事件总线、模块生命周期和致命退出 |
| Plugin Management | 通用插件管理入口，当前为空实现 |
| Communication | Zenoh 收发、报文序列化、确认重试和状态上报 |
| UAV State Management | 本机、友机和地面站链路的最新状态 |
| StateMonitor | 安全状态监测和告警 |
| Flight Control | PX4/MAVSDK 连接、遥测、连接后四项 PX4 参数预读诊断缓存、飞行动作、Offboard 下发及末制导 MAVLink 状态／命令适配 |
| Task Scheduler | Task 与独立 Command 的唯一仲裁者 |
| Task Execution Engine | 创建并运行任务树和指令树 |
| Target Management | 雷达／地面站目标的最新值与按配置保留的严格递增历史 |
| Midcourse Controller | 会话内持有聚合门面 `MidcourseAlgorithm`，完成初始化、输入量测、飞行及平台式吊舱控制和规划状态记录；首次满足 `midcourse.handover_signal`（默认 `handover_ready`，可选 `following`）时声明任务自动锁定期望，留在中制导期间按导引头有效跟踪状态暂停或恢复算法角度控制，正式交班进入末制导时停止任务云台控制 |
| TerminalGuidance 节点 | 依据飞控打击状态完成启动确认、持续运行监测、失败映射和清理，不实现末制导算法 |
| Camera Control | 相机链路、状态和控制能力 |
| Geographic Tool | 地理距离和方位计算 |

安全高度等跨模块配置由 Core Runtime 的系统参数能力维护，启动时加载默认值并接受地面站动态更新。当前不单独设置场景管理模块。

### 3.1 控制边界

- 任意时刻只允许一个 Task 或独立 Command 执行，不维护等待队列。
- 新控制内容由 Task Scheduler 先中止当前内容，再启动最新内容。
- `SelfCheck` 只占用空闲的调度槽，执行期间保留人工接管、`Disarm` 和 `StopMotor` 的优先级。
  执行引擎通过自检节点确认两次飞控状态，调度器按飞行指令 ID 上报 `SelfCheckResult`。
  Flight Control 请求 PX4 发送 `EXTENDED_SYS_STATE`，用于确认当前连接中的着地状态。
  实机请求 2 Hz，SITL 请求 10 Hz 以适应仿真 MAVLink 链路的限速。
  同时，Flight Control 在连接后按 `[flight_control].telemetry_rate_hz`（默认 30 Hz）异步请求 `GLOBAL_POSITION_INT`（同时驱动 `position` 与 `velocity_ned`）和 `ATTITUDE`（驱动 `attitude_euler`）核心运动遥测流，在连接重建或设置失败时按周期重试；并将 `VFR_HUD` 设为 2 Hz，同时在当前机载链路上停发 `HIGHRES_IMU`、`ATTITUDE_QUATERNION`、`GPS_RAW_INT`、`LOCAL_POSITION_NED`、`ODOMETRY` 等机载未使用的默认高频遥测流（不影响 QGC 链路与飞控日志）。
  Flight Control 直接作为本机状态的唯一真源（`std::shared_mutex` 读共享／写独占），遥测回调原地更新缓存字段；`StateStore` 通过直读回调代理返回最新本机快照，无双份拷贝或周期同步线程。仅在电压或飞控连接状态变化时发布 `kOwnStateChanged` 通知 `StateMonitor`，对外状态上报由 Communication 按 `[system].state_report_period_ms` 独立拉取。
- Task Scheduler 不创建 BehaviorTree，也不直接控制 PX4。
- Task Execution Engine 可同步调用 Flight Control、State 和 Camera Control 能力。
- Task 不包含 Command 序列，GCS 不定义机载 BehaviorTree。
- 其他无人机不得向本机下发 Task。
- StopMotor 只能由地面站人工触发。

### 3.2 通信边界

Communication 通过 ZenohTransport 声明 `plane/liveliness/<plane_id>`，并订阅
`plane/liveliness/*` 和 `station/liveliness/*`，开启 history 以发现先上线的节点。
其他飞机的上下线变化按存活标记去重记录。任一地面站标记在线时地面站链路为已连接，
最后一个标记下线时为已断开。存活性判断由 Zenoh 负责，业务报文和状态更新日志不作为在线心跳。

`model/message.h` 定义 `AgentInfo`、`AgentType`、查询地址与两类存活标记。Communication 先订阅报文、
存活标记并声明查询服务，再声明自身标记，由工作线程向 `sendToAll` 发布 `AgentInfo`。
发现其他节点新上线或重连时补报，按存活标记去重。机载上报和查询读取同一 `AppConfig` 的飞机 ID、
IP、视频地址与仿真判定结果。

ZenohTransport 管理原生 queryable 的生命周期和带超时的 get。`CommunicationApi::queryAgent` 通过
`queryToAgent/{agentId}/AgentInfo` 查询，校验响应 key、消息类型、发送方和载荷中的 Agent ID。
查询属于信息接口，回包为标准 `Message`。停止时先释放 queryable，再关闭 Session。

`PodCommand` 使用指定飞机单播，Communication 校验报文并向 Camera 交接指令，设备 I/O 在 Camera 工作线程执行。Communication 读取 Camera 与 Task Execution Engine（经 `MidcourseStateProvider`）的最新快照，按必填的 `camera.pod_state_report_hz` 配置频率向 `sendToStation` 分别上报 `PodState` 和中制导阶段的 `MidcourseState`；无吊舱配置时仍可独立上报 `MidcourseState`。

Camera 只对机械指令检查 `PodDriver::can_move()`；点选、自动锁定、取消、检测和电锁指令由型号驱动判断能力。
`AutoLockTarget` 由驱动顺序下发检测开启和自动锁定；`UnlockTarget` 顺序退出自动模式并取消当前跟踪。
Camera Control 还维护 `AntiUav` 的任务自动锁定期望：启用后立即执行 `AutoLockTarget`，未确认时每 250 ms
重试；艾晟以自动锁定启用状态确认，捷联和中科以实际跟踪状态确认。确认失效后恢复重试，1 秒未确认后
按 1 Hz 限频告警，但不向任务返回失败。任务最终清理时执行 `UnlockTarget`，中末制导交班本身不清除该期望。
自动模式运行时，人工点选、人工机械控制、关闭检测和打开电锁先退出自动模式再执行；连续 `SetRate` 只在首帧
执行一次退出动作，并取消任务自动锁定期望，防止任务重新抢占人工操作。中制导任务在导引头未有效跟踪时通过
`PodDriver::apply_task_angles()` 下发任务角度，不退出自动模式也不取消任务自动锁定期望。艾晟使用 TCP 链路
（`TCP_NODELAY`）按单帧发送离散控制帧，并在驱动内对相邻离散帧及离散帧后的首帧 `0xB1` 保持 ≥50 ms 间隔
（模块正常退出前短暂排空待发 `UnlockTarget` 队列）；捷联按 UDP 协议将每个单次动作控制帧同步发送三次；
中科每个触发式控制帧发送一次。
Camera Control 同时保存艾晟和中科最新有效偏航／俯仰角、角速度、遥测时间戳及有效跟踪状态，供 Midcourse Controller
转换为算法的 rad／rad/s 输入并决策云台暂停/恢复；任务角度使用独立的最新值槽位，不积压旧 tick，工作线程下发前二次校验
有效跟踪状态。算法输出 `Hold`、调用失败、有效跟踪暂停、进入末制导或会话结束时清除此槽位而不发送回零或零速。
人工 `SetRate`、单轴归零或 `SetAngles` 会清除槽位并锁存本会话人工接管；其余人工指令不改变算法角度控制权，
交班时 `AutoLockTarget` 仍可接管。
驱动映射和协议来源见
[`POD_PROTOCOLS.md`](POD_PROTOCOLS.md)。

型号驱动在快速帧校验与标量解码成功后立即将每个有效原始状态帧提交给转发器，因此一次 tick 内的多个有效帧
会逐帧输出，而非只转发 `PodState` 保留的最新遥测。高频接收路径仅更新控制所需的轻量测量字段并缓存最新有效原始帧；`PodState.fields` 中文键值字典推迟到 `CameraControlModule::pod_state()` 读取时在锁外按需解码生成。转发器使用独立工作线程和有界队列；
目的链路打开、重试、部分串口写入和丢帧统计不阻塞 Camera 工作线程。失败会清理过期队列并限频记录中文日志，
恢复时记录一次结果，不向 `PodState` 添加转发状态。

吊舱传输层和状态帧转发器底层统一基于 Standalone Asio（纯头文件依赖 `plane::asio`，封装在 `src/camera` 内）。
吊舱传输工厂识别 `udp://<主机>:<端口>`、`tcp://<主机>:<端口>` 与 `serial:///绝对设备路径:<波特率>`；每条传输链路内部由 1 条专用 Asio I/O 线程串行驱动异步接收、超时发送与断线重连，收到新字节后通过 `set_rx_notify` 立即唤醒 `CameraControlModule` 工作线程解码更新快照（独立 `std::shared_mutex` 保护），对外仍由 Communication 按 `camera.pod_state_report_hz` 低频拉取上报。UDP 型号注入周期会话保活；
艾晟 TCP 客户端启用 `TCP_NODELAY` 与 `SO_KEEPALIVE`，主动建连即接收 104 字节遥测流，不发送 `0x00` 心跳，并在对端断开、
建连失败或遥测超时时自动重连并清空流缓存。TCP 与 UDP transport 在连接远端前均绑定预置的 IPv4 `pod_local_ip`
和系统分配的临时端口，系统网络负责在 RK3588 网口上持久化该地址；地址缺失、非法或绑定失败只使 Camera Control
报告吊舱控制无法使用，不影响其他模块启动，有效地址绑定失败或远端暂不可达时工作线程按周期重试。串口 transport
以 raw 8N1、无流控打开设备并按异常自动重开，不要求配置 `pod_local_ip`。艾晟、捷联和中科驱动在字节流传输
（TCP 或串口）下统一通过 `FrameStreamParser` 处理粘包、拆包和坏字节重同步；艾晟和捷联的厂商串口参数为
`230400 8N1`，中科默认 `115200 8N1`。


| 场景 | 机制 |
| --- | --- |
| GCS/UAV 网络通信 | Zenoh，仅限 Communication 模块 |
| 状态查询、目标查询、明确能力调用 | 同步 C++ API |
| 状态变化、接收消息、执行进度和结果 | EventBus/eventpp 事件 |
| 飞控动作和中制导控制指令下发 | 同步调用 FlightControl 并检查结果 |

同级模块不得交叉包含对方实现头文件。同步协作依赖稳定 API，事件协作使用唯一事件 ID。业务模块不得以事件“发出成功”替代需要确认结果的飞控调用。

Communication 对外提供 `sendToStation`、`sendToPlane` 和 `sendToAll` 三类发送能力。网络输入由 Communication 接收为字符串，根据 `MessageType` 使用 nlohmann-json 转换成对应数据对象，再通过 EventBus 交给业务模块；JSON 类型和解析逻辑不得进入业务模块。

Flight Control 使用内部诊断事件发布公共 `Alert` 载荷，Communication 在 `init` 阶段订阅，
因此可接收其他模块启动时产生的诊断。所有 `sendToStation(Alert)` 均进入最多 256 条的有界队列，
返回值仅表示是否成功入队。队列满时淘汰最旧消息并记录中文日志；停止时关闭入队入口并清理队列。
通信工作线程在队列锁外调用底层发送函数，避免递归入队和飞控回调执行网络 I/O。
实际发送失败只记录本地错误，不再次生成 Alert。发往地面站的消息采用尽力发送，不进行可靠重试。

EventBus 的发布同步执行订阅回调；诊断回调只负责轻量入队，不反查飞控、不等待任务调度锁。
任务开始事件在调用执行引擎前生成，终态按 `execution_id` 认领一次；停止、替换和接管也必须结束旧执行。
执行引擎通过通用节点失败详情传递派发错误、超时和明确失败原因。
结果回调不获取用于派发和等待执行线程退出的锁，以免形成同步事件与线程 `join` 的死锁。

`gcs_sim` 是 7790 雷达 UDP 与 Zenoh 之间的独立适配工具。雷达过滤、目标编码及其测试位于
`tools/gcs_sim`。它与主程序共用 `plane_protocol` 的报文编解码、查询和 Zenoh 传输。
机载目标缓存和中制导直接使用 `common_include/model/message.h` 定义的 `plane::common::GcsTarget`。
防守机状态只从 `sendToAll` 的
`VehicleState` 缓存获得，雷达 UDP 不承担友机状态输入。适配器按扫描时间用 NED 速度外推友机，
对 confirmed 航迹执行允许“友机未出现在扫描中”的全局一对一门限匹配；只过滤 50 米内实际匹配的
航迹。尚无友机状态或状态过期时失败关闭，友机未匹配到雷达航迹时不阻塞靶机转发。

### 3.3 外部技术边界

业务模块不得直接依赖：

- Zenoh API；
- MAVSDK、PX4 或 MAVLink 细节；
- GeographicLib API；
- nlohmann-json。

这些技术只能出现在相应 Adapter、Capability 或基础设施模块内。不得形成模块循环依赖，也不得让外部适配层反向依赖业务实现。

## 4. 工程目录

工程根目录指本仓库根目录，以下称为 plane 工程根。

| 路径 | 职责 |
| --- | --- |
| `src/main.cpp` | 模块装配、启动和关闭入口 |
| `src/core` | Runtime、配置、日志、事件、系统参数和构建信息 |
| `src/plugin` | 通用插件管理模块，当前为空实现 |
| `src/communication` | Zenoh Transport、通信业务和 JSON 序列化 |
| `src/state` | 本机/友机状态和地面站链路监测 |
| `src/flight_control` | MAVSDK 飞控适配 |
| `src/task` | 调度器、执行引擎、上下文和行为树节点 |
| `src/target` | 地面站目标存储 |
| `src/camera` | 相机控制能力 |
| `src/geo` | 地理计算封装 |
| `config` | 默认运行配置（`plane.ini`、`zenoh.json5`）、两轴导引头静态参数（`seekers/*.ini`）与机群部署预置（`profiles/*.ini`） |
| `tests/fleet.ini` | `fleetctl.py` 的测试环境清单 |
| `tests/unit` | 模块、协议、配置及部署工具单元测试 |
| `tests/harness` | 测试公共脚本 |
| `scripts` | 源码树中的程序启停脚本；打包后复制到运行目录根部 |
| `tools` | 打包和辅助工具 |
| `tools/gcs_sim` | 地面站联调工具、雷达适配和对应测试 |
| `cmake` | CMake 依赖和平台配置 |
| `docs` | 产品、架构和测试文档 |

明确允许读取的工程外目录：

| 路径 | 职责 |
| --- | --- |
| `../common/common_include` | 跨工程报文、地理类型和插件接口 |
| `../../../3rdparty/common` | 本地预编译第三方库 |
| `../algorithm/midcourse_alg/build/libmidcourse_alg.so` | 中制导 AArch64 预编译动态库；消费方公共接口引用 common |
| `../algorithm/midcourse_alg/config/midcourse_algorithm.ini` | 随包打包至 `lib/midcourse_algorithm.ini` 的中制导共享配置 |

禁止使用 `find /`、全盘 `rg` 或类似方式扫描工程外目录。需要确认公共定义时直接读取上述准确路径；若检索意外命中其他外部路径，应停止并说明。

## 5. 公共接口

跨工程数据结构和插件接口统一放在 `../common/common_include`：

- 公共数据模型与跨模块契约使用 `plane::common`；
- 插件接口使用 `plane::algorithm`；
- 数据模型头文件只依赖 C++ 标准库；
- 本工程不引用图像插件接口，不引入 OpenCV 或图像帧类型；
- JSON 序列化只在 Communication 内实现；
- 业务模块不得另行定义等价的报文或插件结构。

项目内部模块通过 `*_api.h` 暴露同步能力，通过 `*_events.h` 暴露事件契约。新增接口前应先确认职责和依赖方向。

## 6. 生命周期与并发

- Core Runtime 从 `config/plane.ini` 加载通用运行参数（不包含 `[midcourse_algorithm]` 节），要求 `[deployment].profile` 存在且非空，
  并校验 `[midcourse].algorithm_config_file`（默认 `lib/midcourse_algorithm.ini`）可读且含 `[midcourse_algorithm]` 节。
  按本机 IPv4 在预置中唯一匹配飞机 ID、板卡 IP、飞控和吊舱配置，生成 Zenoh TCP 端点。
  两轴型号（`aisheng-d75`、`zhongke_d80`）通过 `[deployment].seeker_config_dir` 自动解析 `<seeker_config_dir>/<pod_model>.ini`
  并校验文件可读且含 `[seeker]` 节；捷联 `jielian_a2416a` 不要求也不读取导引头 INI 文件。
  Core Runtime 以有效飞控地址计算仿真判定，并将同一份 `AppConfig` 交给各模块。
  `AppConfig` 保留模块需要的有效配置字段，身份和连接信息仅由预置填充；配置加载失败时不替换原配置。
- Runtime 按注册顺序执行 `init/start`，按逆序执行 `stop/release`。
- 日志保留同步写入和线程安全 sink，由 spdlog 内置的一个周期线程批量刷新普通日志。
  `[logging].level` 对应 `AppConfig::log_level` 和 `LogOptions::level`，默认 `info`；支持
  `trace`、`debug`、`info`、`warn`、`error`、`critical` 和 `off`。Core 通过 Linux `inotify`
  监控 `config/` 目录，只在 `plane.ini` 完成直接写入或原子替换时重新读取级别，并通过 logger 的
  原子级别切换同时作用于文件和控制台，不重建 logger、sink 或刷新线程。非法配置保留当前有效级别；
  其他运行配置不热加载。
  `[logging].flush_interval_ms` 对应 `AppConfig::log_flush_interval_ms` 和 `LogOptions::flush_interval_ms`，
  默认 1000 ms，必须为正整数；前台与 `--no-console` 使用相同策略。
  `[warn]`、`[error]` 自动立即刷新，`TaskScheduler::report_finished` 在统一结束摘要后主动刷新，
  覆盖 Task、Command、自检的成功、失败和中止。刷新使用 `fflush`，不调用 `fsync`。
  配置加载后应用实际周期；日志重新初始化前先停止并回收旧刷新线程，正常退出前刷新剩余日志。
- Flight Control 在飞控连接建立后后台读取并缓存 `MPC_XY_VEL_MAX`、`MPC_Z_VEL_MAX_UP`、`MPC_Z_VEL_MAX_DN`、`MPC_ACC_HOR_MAX`
  四项 PX4 飞控系统参数并输出中文诊断日志（键名保持 PX4 原名）；断连使缓存失效，重连后后台重读。
- Midcourse Controller 在中制导会话首拍对两轴型号调用 `MidcourseAlgorithm::initSeekerFromIni` 加载导引头 `[seeker]` 配置；
  收齐本次任务 N 帧严格递增雷达历史后，以行为树 tick 周期 `update_dt_s = 1.0 / tree_update_rate_hz` 调用
  `MidcourseAlgorithm::initFromIni` 加载算法 INI 并覆盖同名周期。
- 中制导每个 BT tick 先调用 `MidcourseAlgorithm::update`，下发飞控指令并检查是否正式交班进入末制导。
  若继续留在中制导，`TwoAxisGimbal` 在未人工接管且导引头未处于有效跟踪状态时，将实际 roll/pitch/yaw 组成
  body→NED 四元数，将吊舱反馈由 deg／deg/s 转换为 rad／rad/s 并调用 `updateGimbal()`；`AngleTrack` 的
  `az_rad/el_rad` 直接转换为右偏航为正、上俯仰为正的 `yaw_deg/pitch_deg` 下发，`Hold` 不下发；导引头处于有效跟踪状态时
  暂停调用并清除待发任务角度，丢目标后立即恢复。云台调用或输出错误仅限频告警，不阻止本 tick 飞控指令。
  随后按时间顺序调用 `updateTarget`，使本 tick 新量测在下一 tick 生效。
- `[midcourse].target_history_size` 必须填写 5～30 的整数，同时作为每航迹目标历史缓存深度和
  Midcourse 初始化所需的本次任务有效帧数 N。Target Management 独立于任务生命周期持续保留每个航迹最近 N 帧；
  中制导启动和停止不得清除此全局历史。Task Execution Engine 在反无任务启动时记录 revision 快照，Midcourse 只使用
  快照后的锁定航迹数据，使 Arm／Takeoff 期间收到的数据参与初始化、任务启动前的全局历史不参与初始化。
- Target Management 在接受有效目标时原子更新最新值、历史、本机单调接收时间和墙钟接收时间，
  并逐帧记录航迹、时间戳、历史深度、revision 和完整地理位置。独立的可唤醒监测线程只在存在目标需求时工作，
  连续 2 秒无所需目标更新后每 2 秒输出提示，不等待 BehaviorTree、MAVSDK 或算法锁。
- Target Management 为每条被接受的目标更新分配进程内全局递增 revision，并在历史项中保存 revision 和本机
  单调接收时间；重复或乱序数据不递增 revision。`TargetStoreApi::gcs_target_updates_after` 返回反无任务 revision
  快照后的锁定航迹数据和最后接收时刻。
  `[midcourse].target_timeout_ms` 必填正整数，单位为毫秒。`WaitTarget` 在 Midcourse 前只使用 revision
  快照后的数据等待首帧，并按最后接收时间判断数据是否仍在有效期内；零帧或只有已超时帧时不创建中制导会话。
  随后每帧被本次任务接受的锁定航迹数据刷新计时；
  重复、乱序和其他航迹既不进入本次初始化数据集，也不刷新计时。
  严格超过阈值时由 BT tick 返回失败，沿用执行引擎清理、取消目标需求和 `Failed` 上报链路。
  收齐本次任务 N 帧后才调用算法初始化并启动 Offboard；30 秒初始化上限从进入 Midcourse 起独立生效。
  这些检查覆盖初始化等待，不扩展到 Arm／Takeoff；目标管理的 2 秒接收提示和算法预测宽限期保持各自职责。
- Flight Control 使用标准 MAVLink `TUNNEL` 适配飞控末制导 uORB。状态应用负载为 `ready/ready_msg/state`，命令应用负载为
  `desired_state`；完整契约见
  [`../../common/docs/onboard-px4-terminal-guidance.md`](../../common/docs/onboard-px4-terminal-guidance.md)。状态使用
  `payload_type=32768` 和 3 字节 `[ready,ready_msg,state]`，命令使用 `payload_type=32769`
  和 1 字节 `[desired_state]`。`state` 依次定义 `0=NotStarted/1=Striking/2=Failed`，`desired_state`
  定义 `Stop/Start`。状态缓存绑定飞控连接代次并记录本机单调接收时间，连接变化立即使旧状态失效。
  `ready` 是交班判断的唯一依据；`ready_msg` 低四位只用于诊断，首次状态或任一状态字段变化时翻译记录。
  高度条件位无论满足与否均附带当前连接最新 `geoPos.height`，没有有效位置遥测时记录“不可用”；机载不复算
  飞控算法的高度判断。保留位或 `ready` 与位图不一致只告警，不拒绝状态。
- `terminal_guidance.enter_on_handover` 缺省及随包值为 `true`，且不热加载。设为 `false` 时，完整交班条件满足后继续中制导，
  不释放 MAVSDK 设定值发布权、不发送 `Start`、不进入 `TerminalGuidance`；条件每次由不满足变为满足时记录一次提示。
  设为 `true` 时，中末制导交班在一个 BT tick 内完成最后一帧中制导下发、停止 MAVSDK 设定值重发和首个 `Start`，
  保持 PX4 Offboard 供飞控末制导接管。`TerminalGuidance` 负责 50 ms 命令重试，按 `[terminal_guidance]` 配置判断状态有效期、
  启动确认、运行状态更新和停止清理超时；`Striking` 持续运行，`Failed` 映射任务失败。所有退出路径先发 `Stop`，
  再清理机载设定值；普通停止进入 Hold，人工接管保留飞控实际模式。只有首次 `Stop` 后收到的
  `NotStarted` 才构成停止确认。Midcourse 初始化
  前若已经缓存 `NotStarted`，则持续重发满清理窗口，除非状态先变化再恢复。Midcourse 初始化算法和启动
  Offboard 不以前置末制导状态为门槛；状态缺失、过期或不是 `NotStarted` 时记录 `[warn]` 后继续启动。
- Task Execution Engine 在成功创建 `AntiUav` 任务树后、启动执行线程前声明目标需求，
  在停止、替换、接管、失败、完成及退出时取消需求；取消必须先于等待执行线程退出。
  `TargetStoreApi::set_required_gcs_target` 以 `nullopt` 取消、空字符串表示自动模式、非空字符串指定航迹。
  Midcourse 自动锁定后调用 `lock_required_gcs_target` 收敛已启用的自动需求，不重新启用已取消的需求。
- 每个模块负责自身资源创建、线程停止和资源释放，Runtime 只协调顺序。
- 系统使用少量长期线程处理网络、飞控遥测和行为树，不采用“一个模块固定一个线程”的原则。
- EventBus 处理函数不得执行不可控的长时间阻塞、AI 推理或视频编码。
- 阻塞 IO、推理和编码可使用专用线程，但应有明确停止条件并能被生命周期管理。
- Plugin 初始化或运行失败可请求 fatal；主线程必须有序关闭并返回非零状态。

## 7. 编码与依赖

### 7.1 基本规范

- 语言标准：C++17；
- 构建系统：CMake；
- 根命名空间：`plane`；
- 日志：spdlog，项目代码不使用 `printf` 或 `std::cout`；
- 人工编写的运行日志和业务描述必须使用中文；
- 日志级别保留 spdlog 的 `[info]`、`[warn]`、`[error]` 等原始英文标识；
- 高频接口输入输出日志不重复打印可由日志顺序判断的会话号、调用号或更新号，会话结束日志可保留累计统计；
- API 名、协议名、类型名、枚举值、配置键、函数参数名、结构体及其字段名和第三方库原始错误等
  代码标识保留原文；
- 日志数据存在公共字段名、配置键、函数参数名或外部参数名时必须直接使用原名，禁止中文意译；
- 格式：现有 clang-format，Google Style、4 空格缩进、120 列、左侧指针对齐；
- 头文件顶层禁止 `using namespace`；
- 优先使用清晰的普通实现，避免复杂语法和过度抽象。

### 7.2 依赖规范

- 第三方库优先通过 CMake `find_package` 使用已有本地构建。
- 三方库统一来自 `../../../3rdparty/common`，不得擅自联网下载或换用其他来源。
- 缺少依赖时应报告准确名称和路径，请求用户补充，不在项目内重新实现。
- CMake 依赖传播应正确选择 `PRIVATE`、`PUBLIC` 或 `INTERFACE`。
- 中制导必须使用 imported target 直接链接 `libmidcourse_alg.so`，按其 SONAME 打包并由 `$ORIGIN/lib` 加载；不得使用 Pluma 或 `libpluma`。
- 构建不得引入已经移除的图像处理或媒体运行库。
- 枚举与字符串转换统一使用项目已有的 `magic_enum`，不重复实现映射工具。

## 8. 验证与交付

- 部署统一采用全量运行包，程序、`lib/`（核心动态库与 `lib/midcourse_algorithm.ini`）、启停与服务脚本、主配置、`config/seekers/*.ini` 导引头参数文件、Zenoh 原生配置和全部部署预置
  均以本次包为唯一来源。部署配置只能从包内生成，不读取、合并或继承板端旧配置，
  不为旧版本、旧格式或旧板端配置增加迁移及兼容路径。
- 部署前必须校验完整运行包及其配置引用；`deployment.profile` 必须非空，
  以包内相对路径引用实际随包的预置文件。包校验失败时不得停止现有板端程序。
- 全量同步覆盖全部预置并删除包外遗留部署文件，只保护运行目录的 `logs/`，
  保留其中的日志和 `logs/core/`。整目录回退备份独立保存，不作为配置来源。
- SITL 部署使用包内预置声明的 UDP 端口和 `tests/fleet.ini` 的 `simulator.host`，
  必须验证对应端口实际监听以及启动后的飞控连接和遥测；串口连接按包内预置执行。
- 修改后直接使用 AArch64（ARM64）工具链构建算法库、相关测试程序和完整运行包。
  除非用户明确要求，无需对 x86_64（x64）版本执行构建或测试验证，也不以其结果替代交付验证。
- ARM64 测试程序和完整运行包部署到 `tests/fleet.ini` 的 uav1 验证；动态库解析和
  `./plane --deps-check` 必须在板端执行。
- 优先运行与改动直接相关的现有测试，测试选择和命令见 `TESTING.md`。
- 修改公共接口、插件加载、配置解析或媒体链路时，必须运行相应契约或集成测试。
- 硬件、飞控、摄像头或真实流环境不可用时，明确记录未执行项，不得宣称通过。
- 不通过删除断言、放宽标准或静默跳过来掩盖失败。
- 交付说明应包含修改内容、实际执行的验证、未验证项和剩余风险。
- 产品行为变化同步更新 `SPEC.md`；架构或工程规则变化同步更新本文；测试标准变化同步更新 `TESTING.md`；使用方式变化同步更新 README。

## 9. 架构红线

以下变化必须先说明影响、获得确认并更新架构记录：

1. 从单进程改为多进程；
2. 替换 Zenoh、EventBus/eventpp、PX4/MAVSDK 或 BehaviorTree 主路径；
3. 合并 Task Scheduler 与 Task Execution Engine；
4. 让 Task 包含 Command 序列或让 GCS 定义 BehaviorTree；
5. 让业务模块直接依赖具体插件、MAVSDK、Zenoh 或 GeographicLib；
6. 允许地面站直接下发 NED 速度；
7. 允许机载任务自主触发 StopMotor；
8. 允许其他无人机向本机下发 Task；
9. 引入模块循环依赖；
10. 改变公共报文或插件接口而不评估其他工程兼容性。

## 10. 已确认的架构决策

| 决策 | 结论 |
| --- | --- |
| 部署 | 单进程模块化应用 |
| 网络通信 | Zenoh |
| 进程内事件 | 基于 eventpp 的 EventBus |
| 飞控 | PX4 + MAVSDK + MAVLink |
| 任务执行 | BehaviorTree.CPP |
| 控制仲裁 | Task Scheduler 统一管理 Task 和独立 Command |
| 执行职责 | Scheduler 与 Execution Engine 分离 |
| 感知帧模型 | 消费最新帧，不积压旧帧 |
| 地理计算 | 统一封装 GeographicLib |
| GCS 目标历史 | 按 `midcourse.target_history_size` 为每个目标全局保留最近 N 条；Midcourse 初始化仅使用本次会话进入后重新收到的 N 条 |
| 中制导集成 | 引用 `common_include/algorithm/midcourse_alg.h`，直连带 SONAME 的 `libmidcourse_alg.so`（不使用 Pluma）；随包分发 `lib/midcourse_algorithm.ini` 与 `config/seekers/*.ini`，通过 `initSeekerFromIni` 与 `initFromIni` 由算法库直接解析参数 |
| 中制导输出 | 读取 `MidcourseOutput` 的 `plane::common::ControlCommand`，`Velocity` 模式（无论是否带加速度前馈）统一向飞控下发纯 NED 速度与航向，`Attitude` 模式下发姿态四元数与归一化推力标量 Offboard；飞控层转换单位及 MAVSDK 设定值格式，先发设定值再启动 Offboard |
| 导引头规划边界 | 机载按 `pod_model` 将捷联映射为 `Strapdown`、艾晟和中科映射为 `TwoAxisGimbal`；平台式在中制导期间按导引头有效跟踪状态暂停或恢复 `updateGimbal()`（未跟踪或丢目标时持续以任务 `SetAngles` 保持目标在视野中，不退出自动锁定）；首次满足 `midcourse.handover_signal`（默认 `handover_ready`，可选 `following`）时声明任务自动锁定；完整交班条件须同时满足配置信号与当前连接内有效的飞控准备状态，正式进入末制导时停止任务云台控制 |
| 末制导交互 | 标准 MAVLink `TUNNEL` 承载最小状态和命令；飞控算法通过专用 uORB 解耦，SITL 模拟模块使用相同契约 |
| 雷达友机过滤 | 友机状态来自 Zenoh；只过滤门限内实际匹配航迹，友机未出现在雷达帧中不阻塞靶机 |

重大决策变化时应在本节补充背景、选择、替代方案和影响，不得只修改代码。
