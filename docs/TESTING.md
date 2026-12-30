# 测试说明

> 本文定义机载软件的测试环境、执行方式和量化验收标准。产品规格见 [`SPEC.md`](SPEC.md)，构建与运行命令见 [`../README.md`](../README.md)，
> 跨端报文与回执流程见 [`groundstation-onboard-flow.md`](../../common/docs/groundstation-onboard-flow.md)。新增或修改功能时，应同步补充对应场景。

## 1. 测试原则

- 测试结果只允许标记为：通过、失败、跳过、未执行。
- 只有实际执行且满足全部断言的场景可以标记为通过。
- 因硬件、仿真器或网络环境缺失而未运行时，必须说明原因和影响。
- 不得通过删除断言、放宽标准或静默跳过掩盖失败。
- 自动化脚本覆盖不完整时，仍需按本文执行人工或联调验收。
- 默认直接验证 AArch64（ARM64）产物。除非用户明确要求，无需对
  x86_64（x64）版本执行构建或测试验证，也不以其结果代替板端结果。
- 测试产生的临时文件应放在测试临时目录，不污染工程和正式配置。
- SITL 仿真场景因命中仿真端口（`isSim=true`）自动禁用低电压告警，不验证该项。

## 2. 基准环境

运行环境、完整运行包交付规范与地面站雷达协议规格见 [`SPEC.md#2-运行环境`](SPEC.md#2-运行环境)、[`SPEC.md#71-地面站`](SPEC.md#71-地面站) 和 [`ARCHITECTURE.md#8-验证与交付`](ARCHITECTURE.md#8-验证与交付)。

### 2.1 PX4 SITL 环境

SITL 测试使用 `tests/fleet.ini` 的 `simulator.host`（当前为 `192.168.1.56`）和 `simulator.scenario_dir`。场景的 `start.sh`（含 `--simulink` CJ 模式）支持 `-n <架数>` 连续启动 `1..N` 号机，也支持 `--aircraft-ids <编号列表>`（逗号分隔的 `1～10` 正整数，如 `--aircraft-ids 2` 或 `--aircraft-ids 2,4`，与 `-n/--count` 互斥）按编号单独或子集启动对应 PX4 实例（`instance = aircraft_id - 1`）、飞控/吊舱控制/转发端口及 RTSP 流，不占用未选编号的实例锁和端口；捷联机型 `rocket_jielian_a2416a` 另支持 `--mount-pitch-deg <度>`（范围 `[0, 90]`，`0°` 水平朝前 `+X`，`90°` 竖直朝上 `+Z`，默认取模型 `parameters.ini` 的 `90°`）。`fleetctl.py` 启动 SITL 时按选中飞机的飞控端口自动推导启动编号（非从 `1` 连续时自动传 `--aircraft-ids`），针对捷联预置自动读取运行包 `config/seekers/jielian_a2416a.ini` 的 `[mount].mount_pitch_deg` 并附带 `--mount-pitch-deg` 传参；复用既有 SITL 时自动核对远端实际运行角度与运行包配置一致，不一致则报错阻止误测。
飞控 UDP 端口以本次运行包内预置为准，主机使用清单中的仿真主机；启动前检查对应端口实际监听，启动后验证实际飞控连接和遥测。
当需要进行 SITL 验证但仿真环境处于被占用状态（如端口或会话被占、残留进程、导引头型号不匹配或状态不可用）时，默认允许按 `tests/fleet.ini` 的 `stop_command` 与目标机型对应的 `start_command` 自动全量重启 SITL 环境以完成测试（除非用户明确要求复用当前 SITL 现场）；重启后仍须核对目标端口监听、飞控连接与实际遥测。
在 `192.168.1.56` 仿真环境中开展涉及靶机的 SITL 测试时，除非测试场景明确指定其他型号或速度，默认使用小蝙蝠靶机（`xiaobianfu`）并以 `10 m/s` 速度运行（中制导算法共享配置 `lib/midcourse_algorithm.ini` 默认水平速度上限 `max_horizontal_speed_m_s = 20.0`，靶机速度过高会导致中制导阶段难以追赶并稳定进入交班窗口）。

### 2.2 板端测试环境

1. 每架机载对应一块板卡。
2. 4 架飞机分别为 `192.168.1.100`、`192.168.1.101`、`192.168.1.102`、`192.168.1.103`，均使用 `firefly/firefly`。
3. 机器可读清单以 `tests/fleet.ini` 为准；请求飞机数超过其中声明的板卡数时，必须在启动任何程序前报告环境不足。

### 2.3 多机自动化

执行约束：

- 用户要求启动或验证多架飞机时，必须使用 `python3 tools/fleetctl.py`，不得临时拼接远端命令绕过预检。
- `fleetctl.py` 默认读取 `tests/fleet.ini`，可通过全局选项 `--config <路径>` 指定清单，只使用清单声明的板卡；各子命令均支持 `--count <架数>`（按清单顺序取前 N 架）或 `--planes <ID列表>`（逗号分隔指定单机或子集，如 `--planes uav2` 或 `--planes uav2,uav4`，二者互斥）。
- `fleetctl.py` 默认将验收报告与原始日志输出至 `/tmp/onboard_logs/fleet/<run_id>/`（可通过全局选项 `--log-dir <路径>` 覆盖）；单机部署暂存目录在 `/tmp` 下自动创建并在同步完成后即时回收，不向源码工作区写入临时日志或运行包副本。
- 对已安装自启服务的板卡，执行 `sudo systemctl disable --now plane.service` 后再运行 `fleetctl` 的部署与启停测试。
- 请求数量超过清单声明数量时，只报告环境不足，不启动部分 SITL 或机载程序。
- 板端架构或 Ubuntu 版本与清单不一致时，必须在修改远端环境前终止，不得跨发行版混装 APT 依赖。
- 飞控端口使用本次包内预置声明的值，并在每次启动后验证对应 UDP 端口均已实际监听；所有端点都必须通过数量和唯一性校验。

只做连接和环境预检：

```bash
python3 tools/fleetctl.py preflight --count 2
```

启动两架飞机并验证双方通过 Zenoh liveliness 感知到友机在线：

```bash
python3 tools/fleetctl.py test --count 2
```

全量部署双机并验证上下线及日志降频，不重启 SITL；飞控使用包内预置端口和清单中的仿真主机 `192.168.1.56`，机间单次主动建链超时使用随包的 `2 秒`配置：

```bash
python3 tools/fleetctl.py test-presence --count 2
```

该命令预检并操作清单中的前两块板卡，备份旧程序及配置，验证双向正常退出、恢复上线，再终止二号机进程以验证异常退出及恢复。
初始和结束各观察 `10 秒`，检查重复上下线和位置更新日志。报告及各阶段原始日志保存在 `/tmp/onboard_logs/fleet/<run_id>/`，成功后双机保持运行。

用户按包内预置手动启动 `192.168.1.56` 的 PX4 SITL（默认一号机端口为 `14580`）后，部署一号机并验证中末制导（不启停 SITL）：

```bash
python3 tools/fleetctl.py test-midcourse --count 1 --target-track-id <track_id>
```

设 `N` 为包内 `midcourse.target_history_size` 的配置值。完成板端自检后（`fleetctl.py test-midcourse` 自动在板端启动监听 `:7790` 的 `gcs_sim`），持续向 `192.168.1.100:7790` 发送至少 `N+1` 个时间戳严格递增且包含指定 `track_id` 的 `confirmed` 航迹 `radar_tracks` 扫描，
通过运行日志中的雷达接收统计区分 UDP 未到达、合法但无靶机输出的扫描和已发布靶机。

场景 02 已启动后，自动执行真实 `AntiUav` 中末制导闭环：

```bash
python3 tools/fleetctl.py test-midcourse --count 1 --sitl-auto-target
```

该模式调用场景正式的 `radar_manager.py` 和 `target_manager.py` 按 2.1 节默认约定启动唯一 `xiaobianfu` 靶机（速度 `10 m/s`），将雷达航迹发往板端 GCS `192.168.1.100:7790`，并启动 PX4 `dyt_tg_sim striking`。
工具在本次部署副本中显式确保 `midcourse.enter_on_handover` 为 `true`，按当前 `midcourse.handover_signal` 核对交班证据，实际下发 `AntiUav` 并逐项核对：
有效算法类型、初始化、Offboard、平台式吊舱角度控制、自动锁定请求与状态确认、PX4 交班、`Start`、`Striking` 持续运行、Task Stop、`Stop`、解锁请求与状态确认；任一环节缺失都不得报告通过。

用户通过地面站自行下发反无任务时，使用人工发令模式：

```bash
python3 tools/fleetctl.py test-midcourse --count 1 --manual-task
```

该模式全量部署 uav1 到 `/home/firefly/plane`，复用既有 SITL 核对飞控连接、实际遥测、通信和日志采集，同时预检运行包中的飞控 UDP、吊舱控制（TCP 或 UDP）和已启用的状态转发 UDP 端口，
要求收到当前 `pod_model` 的实际吊舱遥测（自动锁定验收还须确认状态反馈和抓包证据）。观测 GCS 不接管雷达 UDP 输入、不发布目标，也不发送 Task、Command 或 Task Stop。
输出 `"环境已就绪，可以开始下发反无任务。"` 后，由用户保持目标雷达更新并下发任务，按实际 `taskId` 和目标航迹验证初始化、Offboard 持续控制、平台式 `updateGimbal` 及至少 `5 秒`稳定的 `1 Hz` 中制导日志与持续目标更新。
`midcourse.enter_on_handover=false` 时验证完整交班条件满足后仍持续中制导且未发送 `Start`；设为 `true` 时验证中末制导交班和打击状态。
正常阶段通过后提示用户暂停该目标更新，验证严格超过配置阈值后的失败日志、Offboard 停止、会话清理和 `TaskState::Failed`；恢复目标数据后旧任务不得重启。报告及原始证据保存在 `/tmp/onboard_logs/fleet/<run_id>/`。

监控会话中断时，不重启现场复核并重写该次报告（将当前板端日志采集到指定本地证据目录，不读取板端历史运行）：

```bash
python3 tools/fleetctl.py verify --count 2 --run-id <run_id>
```

停止本次环境：

```bash
python3 tools/fleetctl.py down --count 2
```

`test` 使用完整的 `output/plane`。停止现有机载进程前，先校验包内 `profile` 非空、为包内相对路径且引用实际存在的预置；
每次部署在启动程序前均须在目标板完成相关 ARM64 单测、`ldd` 动态库解析检查和 `./plane --deps-check`，失败时不得启动：

1. 校验板端架构与 Ubuntu 版本，将清单代理写入板端 `/etc/apt/apt.conf.d/99zz-fleet-proxy`。
2. 按清单补装 `libzmq5` 等核心运行依赖。
3. 重启 SITL，解析飞控地址。
4. 从本次包内配置生成部署目录，保留整目录回退备份后全量同步到 `/home/firefly/plane`（只保护 `logs/` 与 `logs/core/`），
   启动并持续分析日志；`logs/plane.stdout.log` 覆盖保存本次启动的标准输出和错误输出。
   无地面站时 Zenoh 通过预置机间端点通信；验证通过或失败均保留现场并提示使用 `down` 停止。

## 3. 基础验证

### 3.1 构建

先交叉构建 ARM64 中制导库与端到端算法库（Python 扩展不进入部署验证）：

```bash
cmake -S ../algorithm/midcourse_alg -B ../algorithm/midcourse_alg/build \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_TOOLCHAIN_FILE=../algorithm/midcourse_alg/cmake/toolchains/aarch64-linux-gnu.cmake \
  -DMIDCOURSE_BUILD_PYTHON=OFF \
  -DBUILD_TESTING=ON
cmake --build ../algorithm/midcourse_alg/build -j8

cmake -S ../algorithm/e2e_alg -B ../algorithm/e2e_alg/build \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_TOOLCHAIN_FILE=../algorithm/e2e_alg/cmake/toolchains/aarch64-linux-gnu.cmake \
  -DE2E_ALG_BUILD_PYTHON=OFF
cmake --build ../algorithm/e2e_alg/build --target e2e_alg -j8
```

再使用同一 ARM64 算法库构建完整机载运行包及测试程序：

```bash
cmake -S . -B /tmp/onboard_build -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_CXX_COMPILER=/usr/bin/aarch64-linux-gnu-g++ \
  -DPLANE_MIDCOURSE_ALG_LIBRARY=../algorithm/midcourse_alg/build/libmidcourse_alg.so \
  -DPLANE_E2E_ALG_LIBRARY=../algorithm/e2e_alg/build/libe2e_alg.so \
  -DBUILD_TESTING=ON
cmake --build /tmp/onboard_build -j8
```

通过标准：

- CMake 配置和编译成功，`file` 确认主程序、算法库和测试程序均为 AArch64 ELF；
- 生成 `output/plane/plane`，打包阶段成功生成独立运行目录；
- 不新增编译警告；已有警告应在交付说明中列出。

### 3.2 依赖自检

在 uav1 完整部署运行包后执行：

```bash
cd /home/firefly/plane
./plane --deps-check
```

通过标准：

- 程序退出码为 `0`，日志包含依赖版本和检查成功信息；
- 源码不引用 `Perception`、`DetectionResult`、`VisionTarget` 或 `OpenCV` 图像帧类型；
- 编译参数、链接命令、构建产物与运行包动态依赖（`ldd`）均不包含 `OpenCV`、`RGA`、`Pluma` 或 `RKNN`；
- 启动脚本不要求视觉模型或图像插件，保留自动修复执行权限。

### 3.3 部署预置板端验收

1. 确认 `tests/fleet.ini` 指定的场景 02 已显式启动 D65 平台式导引头模型 `rocket_aisheng_d65` 一号机，在 `192.168.1.56:14580` 提供飞控 UDP 连接、`192.168.1.56:8001` 提供吊舱 TCP 服务端，并提供 `rtsp://192.168.1.56:8554/aisheng_d65_1` 视频流。
2. 从 `tests/fleet.ini` 选取 `uav1`（`192.168.1.100`），在运行目录外备份现有完整运行目录。使用本次包内主配置默认选择的 `sitl_aisheng-d65.ini` 预置，全量部署整个运行包到 `/home/firefly/plane`，再执行 `./runplane.sh`。
3. 确认机载监听 `192.168.1.100:7447`，主动连接正在 TCP `7447` 监听的地面站（`192.168.1.40`、`192.168.1.41`）及其他飞机。检查地面站收到 `uav1` 的 `AgentInfo` 和持续的 `VehicleState`。可从同一网络显式连接机载并查询：

```bash
/tmp/onboard_build/gcs_sim --connect tcp/192.168.1.100:7447 --query AgentInfo --agent-id uav1 --no-radar-udp --listen-seconds 5
```

通过标准为启动日志显示匹配 `uav1`、飞控实际连接到 `14580`、吊舱 TCP 使用本地源地址 `192.168.1.120` 连接远端 `8001`，并收到 `fcLinkState=connected` 的有效位置遥测。
查询结果应包含 `agentId=uav1`、`boardIp=192.168.1.100`、`videoUrl=rtsp://192.168.1.56:8554/aisheng_d65_1` 和 `isSim=true`。

### 3.4 开机自启和崩溃恢复验收

- 本地对部署与启停脚本执行 `bash -n`，通过模拟 `timedatectl` 验证时区正确、时区错误、读取失败、设置成功和设置失败路径，对生成的 `plane.service` 执行 `systemd-analyze verify`，并完成构建和相关回归。在隔离的 systemd 测试环境中验证连续异常触发启动限额。
- 在 uav1（`192.168.1.100`）的 `/home/firefly/plane` 部署，使用 3.3 节的 SITL 环境。记录安装前的 `sysctl -n kernel.core_pattern`，备份并停止已有服务，再部署运行包并执行安装。
  确认 `timedatectl show -p Timezone --value` 输出 `Asia/Shanghai`，启动输出中没有时区警告，新路由指向运行目录的 `logs/core/`，服务为 `enabled` 和 `active`。重复安装和重复执行 `./runplane.sh --service` 后服务 PID 相同，执行 `./runplane.sh` 时提示先停服务。
- 检查后台服务启动日志只写入 `logs/plane.log`，journal 可查询 systemd 服务启停和异常记录。记录 `MainPID`，确认 `/proc/<PID>/exe` 指向 `plane`，再执行 `sudo systemctl kill --kill-who=main --signal=SIGABRT plane.service`。
  用 `file` 确认 `logs/core/` 中的 `core.<进程名>.<PID>.<Unix 时间戳>` 为 ELF core，核对文件名中的 PID，确认旧 core 保留。用 `journalctl -u plane.service -o short-monotonic` 检查 `5 秒`重启间隔和新进程，按 3.3 节确认飞控连接和有效位置遥测恢复。
- 分别在服务正常运行时和崩溃后 `SubState=auto-restart` 的等待窗口内执行 `./stopplane.sh`。等待超过 `5 秒`，检查 `MainPID=0`、服务保持停止且仍为 `enabled`。
  在终端执行 `./runplane.sh`，确认应用日志同时显示在终端并写入日志文件。按 `Ctrl+C` 退出，再执行 `./runplane.sh --service`，确认后台服务恢复且遥测正常。
- 卸载后检查服务注册已移除，`kernel.core_pattern` 已恢复为安装前的值，历史 core 可读。重新安装并确认服务处于 `enabled` 和 `active`。在维护窗口实际重启板卡，验证系统开机满 `10 秒`后服务启动、全局 core 路由生效，并检查飞控连接和遥测。

## 4. 自动化测试

### 4.1 核心回归

- `runtime_event_bus_lifecycle`、`flight_control_async_wait` 与 `flight_action_nodes`：验证 `Runtime` 逆序停机/释放/析构与 `init`/`start` 半失败精确回滚、`EventBus::ScopedSubscription` 跨线程并发退订排空与同线程自退订无死锁、`AsyncWaitHub` 重复回调幂等/回调丢弃唤醒/`notify_all` 中断唤醒与超时、以及 `Arm`/`Disarm`/`Takeoff`/`Land`/`RTL` 断链保持运行与重连判败、多航点 `Waypoint` 正常完成。构建支持可选 `-DPLANE_ENABLE_SANITIZER=OFF|address|undefined|thread`（默认 `OFF`），开启后可对并发与生命周期单测做内存/未定义行为/数据竞争回归。
- `zenoh_liveliness`：在本机关闭组播和 gossip，使用两个互相拨号的机载 peer 和一个地面站 peer 验证 TCP 单播收发、`AgentInfo` 查询、退出下线、重连上线以及并发 `put`/`close` 安全性。
  默认运行包包含 `config/zenoh.json5`（由 `plane.ini` 的 `zenoh_config_file` 加载），显式关闭 UDP 组播发现（`scouting.multicast.enabled = false`），`transport/unicast/open_timeout` 为 `2000` 毫秒；机群预置生成 `zenoh_connect`，原生配置保留默认 peer 模式和 gossip。
  在一号机验证 `AgentInfo` 上报与查询、正常停止耗时，确认未触发停止脚本的强制结束；部署工具按最新运行中的上下线事件验证在线状态。
- `state_store_quiet` 与 `serialization_vehicle_state`：连续状态更新发布内部事件并更新缓存但不产生日志；`inair` 默认为 `false`、`true`/`false` 往返一致、缺字段时覆盖旧值为 `false`，拒绝数字、字符串、`null`、数组和对象值。
- `target_store_log` 与 `task_target_monitor`：可控时间验证有效目标逐帧日志、`1999`／`2000` 毫秒缺失边界、持续缺失、恢复、任务前陈旧缓存、从未收到、错误航迹和无效数据不续期、自动需求及停止清理；
  真实目标管理与执行引擎模拟 `Arm`/`Takeoff` 同步阻塞超过 `4 秒`，验证缺失提示独立运行、取消需求先于等待行为树退出，任务失败、替换和独立 Command 不残留提示。
- 运行日志规范检查：人工编写的消息和业务描述均使用中文，不出现英文句子；API 名、协议名、类型名、枚举值、配置键、函数参数名、结构体及其字段名和第三方库原始错误保留原文。
  PX4 系统参数诊断缓存日志四项键名必须为 `MPC_XY_VEL_MAX`、`MPC_Z_VEL_MAX_UP`、`MPC_Z_VEL_MAX_DN`、`MPC_ACC_HOR_MAX`（断连失效，重连重读）。
  日志级别保留 spdlog 的 `[info]`、`[warn]`、`[error]` 英文标识；主程序与 `gcs_sim` 格式一致，线程 ID 仅显示为 `[%t]` 且不带“线程”前缀，不自动输出英文函数名。
- `geofence`：验证 `Geofence` 纯策略状态机与 `TaskExecutionEngine` + `TaskScheduler` 集成，覆盖围栏开关关闭放行、启动前超限前置拒绝（不中断在途 `Land`/下降航点）、运行期 `AntiUav`（含武装二次尾追不误重攻与 PX4 末制导 `Stop` 超时禁止强切 `Hold`）及 `Mission`/`Takeoff` 超限中止切 `Hold`、上报 `geofence_triggered` 与 `Aborted`、处于 `max_height_m` 以上放行 `Land`/`RTL`/`Hover` 及低高度 `Waypoint`/`Route` 下降返回与回落迟滞恢复监控。
- `config_simulation`：验证 `14580`～`14589` 为场景 02 默认仿真链路、`14280`～`14289` 为兼容仿真端口，范围外端口和串口不判定为仿真；
  覆盖按 `board_ip` 匹配飞机 ID/RTSP、UDP 与串口飞控、单机预置、`[groundstation].ip` 留空/单 IP/逗号分隔多 IP 保序连接（含拒绝空项、重复 IP、非法 IP、与 `board_ip` 冲突及 `[groundstation]` 未知键）及 `profile` 缺失/为空、读取失败、重复 ID/IP、必填项无效（含 `camera.pod_state_report_hz`、`behavior_tree.tree_update_rate_hz`、`midcourse.target_history_size`、`midcourse.target_timeout_ms`）、零匹配和多匹配。
  覆盖 `pod_local_ip` 正常读取及缺失/格式非法/非本机地址时仍完成主配置加载且不参与身份匹配、不阻塞 `fleetctl` 部署；覆盖状态帧转发缺省/显式关闭、UDP/串口地址及非法值校验；
  覆盖 `midcourse.handover_signal`（缺省 `handover_ready`、显式 `handover_ready`/`following` 及非法值）、`midcourse.reattack_following_on_failure`（缺省 `false`、显式 `true/false` 及非法值）、`midcourse.enter_on_handover`（缺省 `true`、显式 `true/false` 及非法值）、`[geofence]` 下 `enabled`（默认 `true`）与 `max_height_m`（默认 `250.0` m，正数、零、负数、非数及未知键拒绝）与 `[px4_terminal]` 下 `status_validity_ms`、`start_timeout_ms`、`status_timeout_ms`、`stop_timeout_ms`（默认值 `200`/`200`/`1000`/`4000` ms、正整数、零、负数及非法值），以及未知配置项严格拒绝加载；
  覆盖四款 `pod_model`（`aisheng-d75`、`aisheng-d65`、`zhongke_d80`、`jielian_a2416a`）到 `plane::common::SeekerType` 映射、`[deployment].seeker_config_dir` 两轴 `<pod_model>.ini` 含 `[seeker]` 节校验（捷联 `jielian_a2416a` 不读取）、`[midcourse].algorithm_config_file` 显式配置时含 `[midcourse_algorithm]` 节校验、主配置拒绝 `[midcourse_algorithm]` 节、`target_history_size` 边界 `5` 和 `30` 及越界值，以及 `tree_update_rate_hz` 到 `update_dt_s` 换算。所有重载失败均保留原有效配置，切换预置不残留旧飞控连接或转发地址。
- `fleetctl` 单测：验证默认清单路径、`--config` 覆盖及完整运行包唯一配置来源（板端旧配置损坏或为空不影响部署；包内 `profile` 无效在停机前拒绝部署；包内 `safe_height_m = 20` 覆盖板端 `30`，
  预置全覆盖、包外遗留文件删除、`logs/` 与 `logs/core/` 保留；SITL 端口及启用的 UDP 状态转发目的端口唯一、不冲突且远端实际监听，串口转发不检查远端 UDP）。
- `radar_target_filter`（`tools/gcs_sim/tests`）：验证无速度/方位角航迹、JSON 容错、空扫描、`coasting` 忽略、`confirmed` 过滤、严格递增时间戳、多友机全局匹配、`50 米`门限、NED 状态外推、过期状态失败关闭，以及友机未出现在雷达帧时仍转发靶机。
- 中末制导与姿态单测：`midcourse_controller` 使用真实 ARM64 `libmidcourse_alg.so`、`lib/midcourse_algorithm.ini` 与 `config/seekers/*.ini` 验证两轴首拍 `initSeekerFromIni`（捷联跳过）、任务前历史隔离、累计 `N` 帧后按 `update_dt_s` 调 `initFromIni`、增量更新、速度/姿态双模式、会话重置、错误路径与目标超时边界；
  `midcourse_controller_log` 用可控单调时间与门面替身验证 `1 Hz` 成对日志的 `500`／`1000` ms 边界、首拍/失败立即输出、会话重启与逐 tick 调用计数；
  末制导单测验证连接代次、`200 ms` 状态有效期、禁交班持续控制与进入沿提示、同 tick 交班、`50 ms` `Start` 重试、`200 ms` 启动确认、`1000 ms` 状态超时及清理前缓存 `NotStarted` 不确认本次 `Stop`；`anti_uav_reattack` 验证首轮 `handover_ready` 可重攻打击失败转二次 `following` 尾追（最多 1 次）、中制导或不可重攻故障不重攻、回合间清理失败终止、`midcourse_px4_terminal` 退出先重发 `3` 次 `Stop` 确认 `NotStarted` 再切 `Hold` 及超时禁止强切 `Hold`、清理前已为 `NotStarted` 走短窗口、`E2eController`（含激活失锁复核）与 `OnboardTerminalController` 在武装二次尾追时的 Offboard 速度保活衔接；`attitude_conversion` 验证四元数归一化与姿态转换。
  板端按 `logs/plane.log` 时间顺序核对 `initSeekerFromIni`、`initFromIni`（含算法库 `[配置]` 指纹与参数摘要）、有效控制输出、飞控进入/保持 Offboard 及首次增量更新，失败保留原始错误字符串。

在开发宿主机运行 Python 单测；ARM64 二进制单测须在 ARM64 主机或部署到板端后执行，`ctest --test-dir /tmp/onboard_build` 仅适用于原生 ARM64 构建环境。

```bash
python3 tests/unit/test_fleetctl.py
```

**日志级别与刷新验证**（日志刷盘语义与非断电持久化边界见 [`ARCHITECTURE.md#71-基本规范`](ARCHITECTURE.md#71-基本规范)）：

```bash
ctest --test-dir /tmp/onboard_build -R '^(logging_flush|logging_level|config_simulation|task_scheduler_takeover|midcourse_controller_log)$' --output-on-failure
```

- `logging_level` 与 `config_simulation`：覆盖 `logging.level` 默认值、全部合法值与非法输入，`logging.flush_interval_ms`
  默认值 `1000`、正整数、零、负数与非法输入；动态日志级别测试覆盖直接保存与临时文件原子替换两种 `plane.ini` 更新方式，
  验证 `info → debug → info` 切换、文件删除/不可读/非法值保留当前级别及相同级别不重复切换。
- `logging_flush`、`task_scheduler_takeover` 与 `midcourse_controller_log`：真实文件验证前台与 `--no-console` 下单条 `[info]`
  按周期可读、`[warn]`/`[error]` 立即刷盘、退出保留末尾日志、无效 `LogOptions` 不启刷新线程、重初始化回收旧线程；
  验证 Task、Command、自检成功/失败/中止摘要立即刷新；确认刷新周期不改变算法调用与控制频率。
- 板端负载基准与联调：将 `logging_flush_test` 放入 uav1 独立临时目录，在相同日志内容、`50 Hz` 速率、条数和终端输出模式下，
  对比单次刷盘基线阶段与定时刷新阶段各 `60 秒`（`--console` 对应前台模式，省略对应无终端 sink 模式），记录单核 `100%`
  口径的进程 CPU 平均占用、刷新次数和消息数，**单核 CPU 平均占用增量不超过 `1` 个百分点**；随后全量部署到 `/home/firefly/plane`，
  验证 `logs/plane.log` 可见延迟、关键摘要及清单 SITL 主机、包内端口的实际连接和遥测（归档 `report.json` 与 `console.log`）：

```bash
log_benchmark_dir=$(mktemp -d /tmp/plane-log-flush.XXXXXX)
LD_LIBRARY_PATH=/home/firefly/plane/lib ./logging_flush_test --benchmark \
  --duration-seconds 60 --rate-hz 50 --console --log-dir "$log_benchmark_dir" \
  > "$log_benchmark_dir/report.json"
```

### 4.2 航线执行超时回归

复用 3.1 节已配置的 ARM64 `/tmp/onboard_build` 目录编译测试目标：

```bash
cmake --build /tmp/onboard_build --target mission_node_timeout_test -j8
ctest --test-dir /tmp/onboard_build -R '^mission_node_timeout$' --output-on-failure
```

使用模拟飞控与测试时间源验证：

- `Route` 在正常进入 `Mission` 模式后，等待首次进度、飞行时间超过普通节点超时和长时间运行时均保持 `RUNNING`，直到任务进度完成；`Waypoint` 仍遵守普通节点超时。
- 长航线支持中止和重新启动，飞控分发失败返回 `FAILURE`。
- 航点/航线前置拦截未连接、未解锁或未起飞状态；`StartMission` 后超过 `[behavior_tree].mission_start_timeout_ms`（默认 `3000 毫秒`）
  仍未进入 `Mission` 模式且任务未完成时立即失败，并在详情中附带实际 `flight_mode` 与本次下发后的飞控告警级 `STATUSTEXT` 原文；
  未进入 `Mission` 前不误报「单航点/航线飞行中」。
- 进入 `Mission` 后发生飞控异常退出 `Mission`（如 `ReturnToLaunch`、`Land`、`Offboard` 或持续超过 `1500 毫秒`的未完成 `Hold`）、
  飞控断连/重连、上锁、离地状态丢失或航点总数异常变化时立即失败。
- 航线进度每 `5 × tree_update_rate_hz` 次 tick 打印一次：未进入 `Mission` 前提示等待进入 `Mission` 模式，进入后首条进度回调到达前提示等待，
  收到后记录当前航点（飞向第 10 个航点显示 `10/100`，飞向最后一个航点显示 `100/100`），完成时记录节点结果；
  频率为 `20 Hz` 时第 `99` 次 tick 无进度日志、第 `100` 次打印，节点实例独立计数且中止重入从头计数。
- 板端实际执行航点或航线时，每次 `MissionProgress` 回调均记录 MAVSDK 原始 `current` 和 `total`。

### 4.3 航线起飞与高度调整

```bash
cmake --build /tmp/onboard_build --target route_preflight_test -j8
ctest --test-dir /tmp/onboard_build -R '^route_preflight$' --output-on-failure
```

使用模拟飞控验证：

- 未解锁且未起飞、已解锁但未起飞、已经起飞三种状态生成正确的航线前置节点；
- 高度调整要求首航点相对高度 `> 0`（`<= 0` 立即失败），只使用首航点和当前状态的相对高度，不混用海拔高度；
- 高度调整向飞控下发当前位置、目标相对高度的临时非穿越航点，不使用 Offboard；临时航点完成、达到高度容差并退出 `Mission` 后才开始正式航线；
- 高度调整使用 `behavior_tree.node_timeout_ms`，常规中止和超时时切换 `Hold`，人工接管中止时保留飞手选定的模式；
  若超过 `behavior_tree.mission_start_timeout_ms` 未进入 `Mission`、异常切入 `ReturnToLaunch`/`Land` 等其他模式、飞控断连或上锁，
  均立即失败且不下发 `Hold`；临时航点结束切回 `Hold` 后若超过 `2000 毫秒`高度仍未达目标容差则判定失败；
- 起飞节点使用指定高度或默认安全高度下发起飞指令，观测到 `Takeoff` 后等待 `Hold` 和 `InAir` 才判定完成；
- 起飞运行日志每 `5 × tree_update_rate_hz` 次 tick 输出本机状态缓存中的相对高度 `geoPos.height` 和海拔 `geoPos.altitude`，
  固定保留 `1 位小数`（高度为零显示实际数值，飞控未连接或高度无效显示「位置遥测不可用」）；完成日志记录两项高度，运行及结果日志均省略 tick 次数。

## 5. 吊舱控制验收

吊舱控制规格、厂商指令映射与 SITL 仿真边界见 [`SPEC.md#61-相机与吊舱控制`](SPEC.md#61-相机与吊舱控制)、[`POD_PROTOCOLS.md#3-型号映射`](POD_PROTOCOLS.md#3-型号映射) 和 [`POD_PROTOCOLS.md#5-sitl-验证边界`](POD_PROTOCOLS.md#5-sitl-验证边界)。

运行 `ctest --test-dir /tmp/onboard_build --output-on-failure` 检查吊舱编解码、任务角度最新值、人工机械指令接管、自动锁定及人工操作优先级、
断流停转、北向报文、默认上报频率和配置回退。TCP 与 UDP transport 测试须确认 socket 使用 `pod_local_ip` 作为源地址并由系统分配临时源端口；
TCP 另须验证流式拆包/粘包/坏帧重同步、对端断开后的自动重连与流缓存重置。缺失或非法 `pod_local_ip` 使相机模块提示吊舱控制无法使用；
有效但不属于本机的地址绑定失败并周期重试；以上场景中相机模块初始化和主程序启动均须成功，`PodState.connected=false` 且
`fields["控制提示"]` 包含失败原因。状态帧转发测试对艾晟／捷联 `104` 字节帧和中科 `32` 字节帧均验证：通过型号校验的帧按序逐字节转发、
校验和错误帧不转发、关闭配置不创建输出；回环 UDP 核对一帧一数据报，PTY 串口核对 raw `8N1`、完整字节序列、部分写入和重连；
输出断开、发送失败和队列溢出时丢弃旧帧、限频告警并恢复新帧转发，不改变吊舱控制、遥测连接状态和 `PodState`。

板端默认使用 `rocket_aisheng_d75`，其他型号按 `--aircraft-model` 切换 `rocket_aisheng_d65`、`rocket_jielian_a2416a` 或 `rocket_zhongke_d80`，
按 `interfaces.tsv` 核对飞控 UDP 与吊舱控制（艾晟与捷联为 `control_tcp`，中科为 `control_udp`）端口。部署到 `uav1` 前确认同一网口同时存在
`192.168.1.100/24` 和 `192.168.1.120/24`（真机导引头网段板卡辅助 IP 要求见 [`README.md`](../README.md#部署独立运行目录)）；启动后确认吊舱使用 `.120`，Zenoh 监听 `.100:7447`，并收到 `fcLinkState=connected`
的实际位置遥测。艾晟 SITL 须在仿真主机同时抓取 TCP `8001` 和 UDP `9000` 载荷，确认提取的每个有效 `104` 字节帧逐字节送达 `9000`，
并用 `px4-listener dyt_aisheng_telemetry` 采集 uORB，按 `device_timestamp` 匹配 `9000` 候选帧，将除 PX4 本地 `timestamp`
外的全部协议字段与独立解码结果比对（待机值符合网关状态，下发机械角后观察到非零角速度、`伺服状态="随动"` 及最终角度到位）。

```bash
/tmp/onboard_build/gcs_sim --connect tcp/192.168.1.100:7447 --plane-id uav1 --no-radar-udp --control-settle-ms 700 --listen-seconds 4 --pod-angles 10,15
```

再分别执行 `--pod-zero-pitch`、`--pod-zero-yaw`、`--pod-rate 8,-5,1500` 和 `--pod-rate-timeout -8,5,1500`，
以 `PodState` 实测角度和角速度确认到位、另一轴保持及超时停止，并用 `gcs_sim` 日志核对 `plane.ini` 配置的发布频率（随包默认 `5 Hz`）；
捷联反馈显示 `seekerType="Strapdown"` 并省略机械框架角。点选锁定、自动锁定、取消锁定、目标检测和电锁控制每次单独启动 `gcs_sim`，
收到 `Ack` 后须等待对应抓包或 `PodState` 状态再执行下一动作：

```bash
/tmp/onboard_build/gcs_sim --connect tcp/192.168.1.100:7447 --plane-id uav1 --no-radar-udp \
  --control-settle-ms 700 --listen-seconds 4 --pod-lock-click-target 0.5,0.5
/tmp/onboard_build/gcs_sim --connect tcp/192.168.1.100:7447 --plane-id uav1 --no-radar-udp \
  --control-settle-ms 700 --listen-seconds 4 --pod-auto-lock-target
/tmp/onboard_build/gcs_sim --connect tcp/192.168.1.100:7447 --plane-id uav1 --no-radar-udp \
  --control-settle-ms 700 --listen-seconds 4 --pod-unlock-target
/tmp/onboard_build/gcs_sim --connect tcp/192.168.1.100:7447 --plane-id uav1 --no-radar-udp \
  --control-settle-ms 700 --listen-seconds 4 --pod-enable-detection
/tmp/onboard_build/gcs_sim --connect tcp/192.168.1.100:7447 --plane-id uav1 --no-radar-udp \
  --control-settle-ms 700 --listen-seconds 4 --pod-disable-detection
/tmp/onboard_build/gcs_sim --connect tcp/192.168.1.100:7447 --plane-id uav1 --no-radar-udp \
  --control-settle-ms 700 --listen-seconds 4 --pod-enable-electric-lock
/tmp/onboard_build/gcs_sim --connect tcp/192.168.1.100:7447 --plane-id uav1 --no-radar-udp \
  --control-settle-ms 700 --listen-seconds 4 --pod-disable-electric-lock
/tmp/onboard_build/gcs_sim --connect tcp/192.168.1.100:7447 --plane-id uav1 --no-radar-udp \
  --control-settle-ms 700 --listen-seconds 4 --pod-switch-to-tele-lens
/tmp/onboard_build/gcs_sim --connect tcp/192.168.1.100:7447 --plane-id uav1 --no-radar-udp \
  --control-settle-ms 700 --listen-seconds 4 --pod-switch-to-wide-lens
```

四款型号分别以 `sitl_aisheng-d75.ini`（TCP `8001`）、`sitl_aisheng-d65.ini`（TCP `8001`）、`sitl_jielian_a2416a.ini`（TCP `8001`）和 `sitl_zhongke_d80.ini`（UDP `8880`）
全量部署，过滤源地址 `192.168.1.120` 保存单指令时间窗 pcap 与十六进制证据（排除中科 UDP 的 `0x00` 心跳，艾晟与捷联 TCP 模式均无 `0x00` 心跳；
逐帧校验帧长、命令字、参数、时间戳、校验和及离散帧节拍间隔，每轮确认飞控连接、有效位置遥测、`.120` 源地址及 `PodState.connected=true`）：

- **艾晟**：SITL 默认以长焦模式启动，机载建连后收到首份长焦遥测即自动发送单帧 `0x53` 切至短焦（广角，不触发 `0x9E` 解锁），`PodState.fields["活动镜头"]` 变为 `"广角"`；下发 `--pod-switch-to-tele-lens` 与 `--pod-switch-to-wide-lens` 分别收到单帧 `0x53` 并确认 `活动镜头` 切换至 `"长焦"` / `"广角"`，重复下发同焦段指令不发 `0x53`。离散控制帧后相邻间隔 `≥50 ms`、`0xB1` 速度帧后相邻间隔 `≥65 ms`（转动后松手双零按 `≥65 ms` 间隔连发 3 帧 `0xB1(0,0)` 使伺服可靠切回 `自稳` 停车，`0xB1` 按 `0.1 °/s` 步进编码并限幅于 `[-100, +100]`）；电锁态点选或指定角度先收到单帧 `0x9E`，遥测进入 `自稳`/`随动`、退出 `正在自检` 且距 `0x9E` 满 `≥250 ms` 稳定期后收到单帧 `0xB7(960,540)` 或 `0x90`；
  自动锁定依次收到单帧 `0x3F` 和单帧 `0x5F`（间隔 `≥50 ms`，电锁态中间插发 `0x9E` 并等待解锁稳定期）；取消锁定依次收到单帧 `0xF5` 和单帧 `0x8E`
  （间隔 `≥50 ms`）；检测开关（`0x3F`/`0xF3`）和电锁开关（`0xE9`/`0x9E`）各收到单帧，仅开启检测时 `自主识别已启用=true` 且 `自动锁定已启用=false`。
- **捷联**：点选和检测开关各收到单帧（`0xB7`/`0x3F`/`0xF3`）；未开启自主识别（`frame[27]=0`）时自动锁定依次收到单帧 `0x3F` 和单帧 `0x5F`（间隔 `≥250 ms`），已开启自主识别（`frame[27]=1`）时跳过 `0x3F` 仅发单帧 `0x5F`；
  取消锁定依次收到单帧 `0xF5` 和单帧 `0x8E`（间隔 `≥250 ms`）；电锁指令不出现 `0xE9/0x9E` 控制帧，`PodState.fields["控制提示"]`
  说明不支持电锁，`PodState.fields` 输出 `自主识别已启用` 与 `目标类型`（无 `自动锁定已启用` 和 `导引头模式`）。单测另覆盖捷联短暂失锁抖动（`< 1000 ms`）零重发、持续未跟踪满 `1000 ms` 仅补发单帧 `0x5F`（绝不发 `0x3F`）、`frame[27]` 掉零重发 `0x3F → 0x5F` 以及断流重连时若仍保持有效跟踪不打断锁定。
- **中科**：点选、取消、检测开关和电锁开关各收到 `1` 帧 `16` 字节控制帧；自动锁定依次收到 `1` 帧 `0x07` 和 `1` 帧 `0x0F`，中心点坐标为 `(0,0)`。
- **自动锁定捕获与退锁接管**：三款型号自动锁定后均等待仿真目标实际捕获（艾晟核对 `PodState.fields["自动锁定已启用"]`
  与 `PodState.fields["导引头模式"]`，捷联核对 `自主识别已启用=true` 与 `跟踪有效=true`，中科核对 `跟踪有效=true`）；再次自动锁定后下发中心点选，
  艾晟先收单帧 `0xF5` 再间隔 `≥50 ms` 收单帧点选，捷联先收单帧 `0xF5` 再间隔 `≥250 ms` 收单帧点选，中科先收 `1` 帧 `0x0E` 再收 `1` 帧 `0x0D`，且自动模式不恢复。
  单测覆盖自动模式下机械控制、关检测和开电锁先退出自动模式，连续 `SetRate` 只退一次，开检测和关电锁不退出。
- **`PodState` 调试日志**：板端临时将 `logging.level` 设为 `debug`，确认“已上报 `PodState`”日志完整 `payload` 中 `connected=true`
  时包含当前型号实测键值且频率与 `camera.pod_state_report_hz` 一致，取证后恢复 `info`。

## 6. 飞控与指令验收

以下场景需要仿真飞控或实机环境（基础指令规格见 [`SPEC.md#42-基础指令`](SPEC.md#42-基础指令)）：

| 场景 | 通过标准 |
| --- | --- |
| UDP 连接 | 能发现 PX4，状态变为 connected，断开和恢复可识别 |
| 飞控状态文本 | 飞控连接后产生 `STATUSTEXT`，在 `logs/plane.log` 中检查 `[info]` 的 `飞控 STATUSTEXT` 日志，`type` 和 `text` 与飞控消息一致，原文不翻译；不同类型的消息均输出 |
| 仿真 GCS 预检 | 场景 02 SITL 中启动 plane 后，PX4 不再报告 `Preflight Fail: No connection to the GCS`；日志包含 `GroundStation` 身份，随后 Arm 可被接受 |
| 串口连接 | 使用配置的设备和波特率连接 PX4 |
| Arm/Disarm | 指令成功且以真实 armed 状态判定完成 |
| SelfCheck | 实际解锁后自动恢复上锁，飞机保持在地面，地面端收到可关联的成功或失败结果 |
| Takeoff | 使用指定高度；未指定时使用安全高度；进入 `Takeoff` 后确认在空中（`InAir`）且切换回 `Hold` 模式后完成，默认超时 600 秒 |
| Land/RTL | 以实际离地状态判定完成 |
| Hover | PX4 接受 Hold 指令 |
| Waypoint | 上传单航点并校验进入 `Mission` 模式与 Mission Progress；前置状态不满足、启动超时未进 `Mission` 或运行中异常退模式/断连/上锁/着地时立即失败并向地面站上报 `command_finished(Failed)` 与 `command_dispatch_failed` |
| Route | 未起飞时自动解锁并起飞；开始前调整到首航点相对高度；随后按顺序执行多航点并以 `Mission` 状态和 Mission Progress 判定异常与完成；正常飞行超过普通节点超时仍继续等待完成，新指令仍可替换航线 |
| StopMotor | 仅接受地面站人工指令，不由任务自主触发 |
| Attitude Offboard | 先发送合法姿态／推力设定值再启动 Offboard，按 50 ms 重发；同一 Offboard 会话激活后不自动重发 OffboardStart；停止任务时停止 Offboard 并清空缓存 |

实机执行 StopMotor 和撞击相关测试前必须确认安全区域和测试授权。

### 6.1 人工接管

运行 `ctest --test-dir /tmp/onboard_build -R '^(manual_takeover|rc_smooth_takeover|task_scheduler_takeover|flight_control_async_wait)$' --output-on-failure`
验证 PX4 `custom_mode` 全量解码、模式基线、快速切换、起飞结束的正常 `Hold` 交接、航点完成遥测核对、接管前后模式、任务中止、异步等待即时唤醒，以及接管操作日志和告警的单次记录；其中 `rc_smooth_takeover` 与 `task_scheduler_takeover` 同步覆盖三段式遥控器通道 `7`（`1→0` 下降沿）禁用开关、基线隔离、滞回/去抖、无效帧与 RC 丢控复位、全模式分流、`px4_terminal` 等待与 `Failed` 补发 `Stop`、并发硬接管让位及 `StopMotor`/`Disarm` 急停打断。

将机载程序部署到 `uav1` 的 `/home/firefly/plane`，连接 `192.168.1.56` 的 PX4 SITL 后，先核对启动日志确认标准 MAVLink
`CURRENT_MODE (436)` 流已自动开启并激活（`CURRENT_MODE 遥测速率已设置: current_mode_rate_hz=20` 与
`飞控 CURRENT_MODE 模式通道已激活`），再依次完成正常业务模式识别与人工接管低延迟实测。实体遥控器的三档映射在台架上复验。

| 场景 | 通过标准 |
| --- | --- |
| 正常飞行模式识别（`Takeoff`、`Mission`、`Hover`、`RTL`、`Land`） | 在 `CURRENT_MODE (436)` 激活状态下，逐项执行起飞、航点/航线、悬停、返航与降落：日志准确记录 `value=Takeoff`、`value=Mission`、`value=Hold`、`value=ReturnToLaunch`、`value=Land`，各指令正常结束（`status=Completed`），全程不误触发 `manual_takeover`（含 `Takeoff → Hold` 与 `ReturnToLaunch → Land` 自动交接）。 |
| 飞前 `Position`，随后由程序接手 | 正常起飞并进入预期自动模式。启动和重连时的首个模式不触发接管。 |
| 正常 `Hold` | 起飞完成后的 `Takeoff → Hold` 直接按正常交接处理，不受遥测晚到影响；`Hover`、临时高度航点与正式航点正常结束均不记录接管操作日志或发送接管告警。起飞尾段短暂覆盖 Offboard 后仍可正常交接。 |
| `Mission` 或 `Offboard`（含 `E2e`）中切入 `Loiter`、`Stabilized`、`Position`、`Altctl`、`Manual`、`RTL` | 逐个独立验证切入模式，检查在 `CURRENT_MODE (436)` 下模式切换能以低延迟（百毫秒内）触发接管，PX4 实际模式保持飞手/飞控选定模式且不被机载重发 `OffboardStart` 抢回。接管操作日志和 `manual_takeover` 告警均包含前后模式 `previous`、`value`、停止自动控制操作，以及被中止的 `taskId` 或 `commandId`，二者内容一致。航线未完成时进入 `Loiter`，在核对窗口结束前暂停下发，随后中止。接管后的出站抓包没有旧飞控指令、Offboard 设定值或切换 `Hold` 的清理报文。 |
| `Hold` 核对期间快速切换 | `Mission → Hold → Mission` 核对超时后仍按首次 `Mission → Hold` 判定，日志与告警保留 `previous=Mission value=Hold`。另行验证 `Mission → Hold → Stabilized` 时立即接管，记录 `previous=Hold value=Stabilized`。 |
| 快速拨动 `Loiter → Stabilized → Position` | 第一次符合接管条件即中止。同一次执行只产生一条接管操作日志和一条 `manual_takeover` 告警，Task 上报 `Aborted`。旧报文重传只回 `Ack`，清理完成后新的 Task 或 Command 可以执行。 |
| 地面站界面 | 提示条显示飞机、实际模式和被中止的 Task 或 Command。重复收包或轮询时，界面只提示一次。 |

### 6.2 起飞前自检

`self_check_node` 覆盖解锁和上锁遥测、飞控拒绝、超时、重连与安全清理。`task_scheduler_takeover` 覆盖忙碌、优先中止和结果单次上报。`agent_info` 使用 Zenoh 回环验证单播、自检指令去重和结果关联。

部署到 `uav1` 的 `/home/firefly/plane` 后，先确认连接到 `192.168.1.56` 的 PX4 SITL 并收到实际遥测。
将仿真飞机设置为地面上锁状态和 `Posctl` 模式。若 PX4 配置要求摇杆输入，用模拟摇杆提供零油门输入，并确认 PX4 预检通过。从同一 Zenoh 网络运行以下命令：

```bash
/tmp/onboard_build/gcs_sim --connect tcp/192.168.1.100:7447 --plane-id uav1 --no-radar-udp --control-settle-ms 1000 --command-type SelfCheck
```

核对 `SelfCheckResult` 中的 `senderId`、`commandId`、`success` 和 `detail`。通过时核对 PX4 实际遥测的 `armed`
顺序为 `false → true → false`，自检全程保持在地面。用不支持的飞行模式验证失败原因，确认机载未下发解锁。

## 7. 任务与通信验收

| 场景 | 通过标准 |
| --- | --- |
| 单一控制内容 | 任意时刻只有一个 Task 或 Command 执行 |
| 最新内容替换 | 新 Task/Command 按调度优先级中止并替换当前执行，自检只在空闲时启动 |
| 任务中止 | 只有匹配 taskId 的 Stop 生效，后续节点不再执行 |
| 控制报文 | 不同发送方的合法 TaskInfo 和 Command 均进入任务调度 |
| 接收确认 | 收到合法 TaskInfo 或 Command 后向 sendToStation 返回对应 messageId 的 Ack |
| 状态广播 | 按配置周期广播本机最新 VehicleState |
| 离地状态 | uav1 连接清单指定的 SITL，订阅 `sendToAll`，确认 `VehicleState.inair` 是布尔值，随地面、起飞、降落呈 `false → true → false`；`gcs_sim` 的飞机状态日志输出 `inair`，同时核对 `fcLinkState=connected` |
| 友机状态 | 按 planeId 更新和查询其他无人机最新状态，位置更新不打印日志 |
| 友机上下线 | Zenoh 存活标记出现时打印一次上线，撤销或失联时打印一次下线，恢复后重新打印上线 |
| 任务状态 | 地面站能获得状态、行为树和当前节点；无任务时为 None |
| GCS 链路 | 首个 `station/liveliness/{stationId}` 上线后变为 connected；多站在线时任一站下线仍保持 connected，最后一站下线后变为 disconnected；业务报文不改变链路状态 |
| 队列上限 | 接收队列满时丢弃最旧消息，进程保持可用 |
| 确认重试 | 可靠消息超时后按配置重试，超过次数产生明确错误 |

## 8. 中末制导验收

反无任务业务边界、并发生命周期、日志规范、导引头角度约定与末制导协议见 [`SPEC.md#5-反无人机任务`](SPEC.md#5-反无人机任务)、[`ARCHITECTURE.md#6-生命周期与并发`](ARCHITECTURE.md#6-生命周期与并发)、[`ARCHITECTURE.md#71-基本规范`](ARCHITECTURE.md#71-基本规范)、[`POD_PROTOCOLS.md#2-公共指令和坐标`](POD_PROTOCOLS.md#2-公共指令和坐标) 和 [`onboard-px4-terminal-guidance.md`](../../common/docs/onboard-px4-terminal-guidance.md)。

板端先使用已部署的真实 ARM64 算法库运行单测（模拟飞控测试不向飞控发令，不能替代实际飞行任务验收）：

```bash
LD_LIBRARY_PATH=/home/firefly/plane/lib ./config_simulation_test
LD_LIBRARY_PATH=/home/firefly/plane/lib ./midcourse_controller_test
LD_LIBRARY_PATH=/home/firefly/plane/lib ./midcourse_controller_log_test
```

自动化与板端联调必须逐项通过以下量化核对清单：

- [ ] **运行包与配置就位**：`ldd output/plane/plane` 包含 `libmidcourse_alg.so` 且可由 `$ORIGIN/lib` 解析，不包含 `Pluma`；`output/plane/lib/midcourse_algorithm.ini`（其中 `enable_internal_terminal_confirmation = false`）与从 `../common/config/seekers/` 收集的 `output/plane/config/seekers/{aisheng-d75,aisheng-d65,zhongke_d80,jielian_a2416a}.ini` 随包就位；主配置 `config/plane.ini` 不含 `[midcourse_algorithm]` 节，未知 `pod_model` 拒绝启动中制导；飞控参数缓存未就绪不阻塞中制导初始化。
- [ ] **前置等待与目标锁定**：`AntiUav` 按飞行状态展开前置节点；指定 `trackId` 锁定该目标，未指定时只允许唯一候选且不得跨目标自动跳换。任务启动后零帧或只有已超时帧时停留在 `WaitTarget`（要求本次任务首帧在 `5 秒`内到达且最新接收时间未超时），超时失败且日志中不得出现 `"中制导会话启动"`、算法调用或 Offboard 设定值。
- [ ] **历史累计与超时边界**：未随 `TaskInfo(Start)` 下发的任务前缓存及重复、乱序、其他航迹数据不计入本次 `N` 帧（`[midcourse].target_history_size`，范围 `5～30`）且不刷新计时；本次任务从 `TaskInfo(Start)` 随带的有效 `targetHistory`（最多 `20` 帧）及任务启动后新到达数据（含 `Arm`/`Takeoff` 期间数据，该阶段不受目标更新超时限制）累计 `N` 帧时间戳严格递增数据后，以 `update_dt_s = 1.0 / tree_update_rate_hz` 调用 `initFromIni`（收齐前禁调 `initFromIni` 或启动 Offboard；预置历史已满 `N` 帧或进入 `Midcourse` 时已收齐且未超时则首拍立即初始化，不足 `N` 帧时继续补齐剩余帧），第 `N+1` 帧产生首次增量 `updateTarget`，每个 `50 ms` tick 先调用 `update` 再调用 `updateTarget`。
  持续有数据但满 `30 秒`仍不足 `N` 帧时初始化超时失败；`3 秒`预测宽限期结束后至 `target_timeout_ms` 前保持算法控制，未更新时长恰好等于 `target_timeout_ms` 时继续，严格超过 `target_timeout_ms` 后下一次 `50 ms` tick 失败且失败拍不再调用算法或下发控制；慢 `initFromIni` 或慢 `update` 耗时跨过 `target_timeout_ms` 时当拍拦截后续算法调用与控制下发。
  超时、Task Stop、新控制内容和异常退出均停止 Offboard、清空设定值并重置会话，超时取消目标需求并上报一次关联原 `taskId` 的 `Failed`（中文日志含 `trackId`、未更新时长、实际阈值及从未收到/目标更新中断说明），恢复目标更新不得重启旧任务。
- [ ] **GCS 友机过滤**：GCS 从 Zenoh 获取防守机状态，仅过滤 `50 米`内实际匹配到的雷达航迹；雷达帧无友机航迹时仍转发靶机，防守机状态缺失或过期时暂停整帧。
- [ ] **飞控设定值下发**：`Velocity` 与 `VelocityAcceleration` 均使 SITL 实际进入 Offboard 并记录 `"Offboard 速度启动"`，发往 SITL 的 `SET_POSITION_TARGET_LOCAL_NED` 掩码为三轴速度有效、位置与加速度字段无效、航向使用弧度（缺省航向回退本机当前航向）；`Attitude` 校验归一化的 body→NED 四元数，且归一化推力标量 `thrust_normalized` 位于 `[0, 1]`。机载不得调用 `notifyHandoverConfirmed()`。
- [ ] **导引头与算法参数错误路径**：两轴型号使用非法 `[seeker]` 参数触发 `initSeekerFromIni` 失败时，会话首拍即失败、不等待 `N` 帧历史（捷联型号不读取导引头 INI 且不调 `initSeekerFromIni`）；非法算法参数触发 `initFromIni` 失败时在收齐 `N` 帧调用初始化拍失败。两者均保留算法原始错误并清空 Offboard 设定值，`gcs_sim` 收到一次关联原 `taskId` 的 `TaskState { status="Failed", currentBehaviorTree="AntiUav", currentNode="Midcourse" }`。
- [ ] **算法日志格式、精度与降频边沿**：`[info]` 按调用顺序完整记录两轴 `initSeekerFromIni`（`ini_path`、`seeker_type`、返回值、原始 `error`）、`initFromIni`（全部 `N` 帧 `history`、`ned_ref`、`ini_path`、`update_dt_s`、`trackId`、`seeker_type`、返回值、原始 `error`，以及算法库输出的 `[配置]` 指纹与参数摘要）和每次 `updateTarget`（`measurement`、返回值、原始 `error`），三者每次调用必记。
  `update` 输入记录完整 `vehicle`（含实际 `yaw_rad`；两轴平台式为实际 body→NED 四元数，捷联式为 `quat_body_to_ned=nullopt`），输出记录 `Velocity`/`VelocityAcceleration` 的 `mode=Velocity`、`accel_feedforward_m_s2=[...]` 或 `nullopt`、期望航向或缺省航向 `yaw={mode=None}`，或 `Attitude` 的 `mode=Attitude`、四元数与 `thrust_normalized`，以及 `eta_seconds`、`following`、`terminal_confirmed`、`handover_ready`、返回值和原始 `error`；`update` 成对日志按 `1 Hz` 及 **4 个立即输出边沿**（会话首次调用、`1 Hz` 周期到达、调用失败、会话首次满足 `midcourse.handover_signal`）记录。
  `updateGimbal` 输入记录 `vehicle` 与 `gimbal_state`，输出记录返回值、`mode`、`az_rad/el_rad`、`pod_angles`（`AngleTrack` 为 `{yaw_deg=... pitch_deg=...}`，`Hold` 或失败为 `nullopt`）与原始 `error`，成对日志按 `1 Hz` 及 **5 个边沿**（会话首次调用、`1 Hz` 周期到达、云台模式变化、有效跟踪丢目标恢复首拍、调用失败或输出非法［`[warn]` `1 Hz` 限频］）记录。
  可控时间验证首拍立即记录、`500 ms` 不增加日志、`1000 ms` 增加 `1` 对日志（逐 tick 控制调用计数不变），`stop`/`begin` 后重新首拍记录；失败时不将出参标为有效值，高频日志不附加会话号/调用号/更新号；所有地理点含 `latitude`/`longitude`/`height`/`altitude`，人工日志摘要中的速度、加速度、角度、角速度与 `eta_seconds` 固定 `2` 位小数，四元数固定 `4` 位小数，`thrust_normalized` 固定 `3` 位小数，舍入为零的负数显示正零。
  每条满足当前配置信号为 `true` 的已记录 `update` 输出日志后，须紧接单独输出一行 `中制导已具备交接: handover_signal=<handover_ready|following>`（未记录该 `update` 输出时不额外输出；配置信号为 `false`［即使另一未选信号为 `true`］或 `update` 失败时不触发）。
- [ ] **两轴云台闭环、自动锁定与 `MidcourseState` 上报**：两轴型号留在中制导且未人工机械接管时，`tracking_valid=false`（或遥测未就绪）逐拍调用 `updateGimbal`（反馈 `yaw/pitch` 度制与算法 `az/el` 弧度制直接换算，不换轴不反号；`AngleTrack` 只留最新角度且任务 `SetAngles` 走专用通道不发 `0xF5`/`0x0E` 退锁定，`Hold` 或调用异常清除待发角度、记 `[warn]` 且不中断飞行中制导）；`tracking_valid=true` 时暂停 `updateGimbal`、清除待发角度并拦截在途任务角度而不误报人工接管，丢目标后立即恢复；
  人工 `SetRate`/单轴归零/`SetAngles` 锁存本会话接管（含暂停期接管后丢目标不再恢复，人工 `SetAngles` 仍先退自动锁定，非机械指令不接管，新会话恢复算法控制，人工接管后满足 `handover_signal` 仍触发任务自动锁定）。首次满足 `handover_signal` 立即请求 `AutoLockTarget`（同会话持续为 `true` 或 `true → false → true` 不重复声明；未确认时每 `250 ms` 重试、满 `1 秒`后按 `1 Hz` 告警、按型号确认后停发、失效后恢复、人工优先操作取消期望且不使 `AntiUav` 失败）。
  每次有效 `update` 并下发控制后调 `getTelemetry()` 刷新携带当前任务 `taskId` 的 `MidcourseState` 快照（失败 `1 Hz` 告警不中断控制），按 `camera.pod_state_report_hz` 上报至 `sendToStation`（`agent_info` 覆盖 JSON 往返、非有限数清洗、非法输入拒绝与无吊舱配置上报），并在交班、失败、中止、人工接管或停止后立即清空停发。
- [ ] **同拍交班 7 步严格顺序与禁止交班模式**：中制导启动时若 PX4 末制导状态缺失、过期或非 `NotStarted`（如上一任务残留 `Striking`），输出一次 `[warn]` 并继续 Offboard 控制。完整交班条件要求满足当前配置的 `handover_signal` 且收到当前连接代次 `200 ms` 有效期内的 `ready=true/state=NotStarted`。
  `midcourse.enter_on_handover=false` 时条件满足后仍持续逐拍中制导控制与云台闭环，不释放设定值发布权、不发 `Start`、不进 `TerminalGuidance`（连续满足仅输出一次禁止交班提示，退出后再次满足重新输出）；设为 `true`（默认）时交班前须观察到 `updateGimbal AngleTrack` 与 `SetAngles` 控制帧及实测角度到位，并在交班 tick 严格按 **7 步顺序** 执行：
  ①有效 `update` 输出 `<handover_signal>=true` → ②输出 `中制导已具备交接: handover_signal=<handover_ready|following>` → ③请求自动锁定（若本会话首次满足，即使当拍后续目标检查或设定值下发失败也已发出） → ④下发本周期最后一帧中制导设定值 → ⑤读取有效 PX4 末制导状态 → ⑥停止任务云台控制、清空 `MidcourseState` 并停止 MAVSDK 定时重发 → ⑦发送首个 `Start`（交班拍及之后不再出现 `updateGimbal`，PX4 保持 Offboard，机载与末制导不并发发布设定值）。
- [ ] **末制导运行监控与退出清理顺序**：PX4 状态负载为 `3` 字节 `[ready,ready_msg,state]`（仅接受 `0=NotStarted`、`1=Striking`、`2=Failed`）；`Start` 每 `50 ms` 重发，`200 ms` 内进入 `Striking` 后停发（超时判败）；`Striking` 期间若超过 `1000 ms` 未收到新状态、飞控上报 `Failed` 或从 `Striking` 退回 `NotStarted`，均立即判定任务失败；
  首次状态或 `ready/ready_msg/state` 任一字段变化时翻译 `ready_msg` 低四位记录日志，位 `2`（高度条件位）为 `0` 和 `1` 时均附带当前连接最新 `geoPos.height`（无有效位置遥测记 `"不可用"`，机载不复算高度条件）；核对 PX4 `DYT_TG_STAT_HZ` 默认 `20 Hz`（范围 `10～50 Hz`），状态桥仅在新 uORB 样本到达时发送，停发 uORB 后机载必须触发状态更新超时。
  Task Stop、任务替换、异常或断连退出时严格按序执行：① `Stop` 每 `50 ms` 重发，直至满 `200 ms` 或收到首次 `Stop` 后新发布的 `NotStarted`（清理前缓存的 `NotStarted` 不得提前结束重试，清理前已为 `NotStarted` 且无中间状态变化时须发满 `200 ms` 覆盖在途 `Start`；断连重连不复用旧连接缓存） → ② 仅本会话曾触发任务自动锁定时发送 `UnlockTarget`（未触发、独立 Command 或自检禁发） → ③ 执行 Offboard 清理并切 `Hold`（人工接管执行相同的 `Stop`、导引头清理与设定值清理，但保留飞控实际模式）。

真实末制导算法不可用时，在 `192.168.1.56` 的 PX4 SITL 控制台每次停止上一模拟实例后分别执行：

```bash
dyt_tg_sim start -m striking
dyt_tg_sim start -m failed
dyt_tg_sim start -m start_timeout
dyt_tg_sim start -m status_timeout
```

`striking` 验证进入打击后持续运行并由 Task Stop 清理，`failed` 验证飞控失败，`start_timeout` 验证 `200 ms` 启动超时，
`status_timeout` 验证 `1000 ms` 状态更新超时；模拟模块进入 `Striking` 后以 `100 Hz` 接管交班前最后一帧姿态设定值，
不发送模式切换命令，也不进入实机启动配置。板端验收只有在用户确认 SITL 已启动后才允许发送控制；网络、权限或仿真环境缺失时必须明确报告阻塞。
报告保存在 `/tmp/onboard_logs/fleet/<run_id>/midcourse-report.json`，并保留各阶段 GCS 和机载原始日志。

### 8.1 端到端（E2E）分支验收

当 `[anti-uav].guidance_mode` 为 `e2e` 或 `midcourse_e2e` 时，通过板端 ARM64 单元测试 `e2e_controller_test`、`config_simulation_test`、`pod_driver_test` 及板端/SITL 部署验证以下通过标准：

| 场景 | 通过标准 |
| --- | --- |
| 分支选择与导引头防错配 | `[anti-uav].guidance_mode` 接受 `midcourse_px4_terminal`、`midcourse_e2e`、`midcourse_onboard_terminal` 或 `e2e`；启动 E2E 会话或后台预热时校验 `e2e.config_file` 的 `seeker` 与本机 `pod_model` 一致，不匹配立即拒绝启动 |
| 中制导预热与平滑交班（`midcourse_e2e`） | `Midcourse` 首拍即在后台启动 E2E `60 Hz` 静默预热（不下发 `BodyRateThrust` 也不抢占云台）；未光学锁定时保持中制导不提前交班；同时满足中制导配置信号、`tracking_valid = true` 与预热满 `e2e.warmup_duration_ms` 后在同一 `Offboard` 会话内零跳变切入 `E2e` 下发 `BodyRateThrust`（不发 `TUNNEL Start/Stop`，不调用 `clear_offboard` 退 `Hold`），退出清理正常切 `Hold`、执行 `UnlockTarget` 并落盘 `.e2elog` |
| 单帧启动与 60 Hz 独占追击 | 收到至少 1 帧有效目标（含 `TaskInfo.targetHistory` 预置首帧）后无需等待 20 帧即可进入 `E2e`，`Warmup` 阶段 `cmd_type = None`（`valid = false`）正常推进无误判，预热完成后切入 `Active` 并以 `60 Hz` 独占直发 `BodyRateThrust`（无后台 `20 Hz` 重发穿插） |
| 单源运动遥测时标与 `Handover` 交权 | 未收到真实飞控运动遥测时标（`receive_time_s <= 0`）拒绝启动；运行期仅由飞控遥测回调单源推入 `OwnState`，遥测断流、高度包线越界（`EnvelopeHold`）或 `PassAbortLatched` 改平完成触发算法 `E2eFlightCmdType::Handover` 时立即释放云台并切回 `Hold` |
| 水平距离 `< auto_track_distance_m` 自动跟踪 | 有效锁定靶机与本机水平大地线距离 `>= e2e.auto_track_distance_m`（默认 `200.0` m）时不触发自动锁定；首次严格小于该阈值时立即触发一次 `AutoLockTarget`，距离重新拉大不取消锁定，任务结束统一触发 `UnlockTarget` |
| 双轴待命、可逆让权与失锁重捕 | 两轴导引头（如 `aisheng-d75`）未有效跟踪时下发 `caged_pitch_deg` 待命角与凝视重捕角；`tracking_valid = true` 时暂停角度下发并清空待发队列（可逆让权）；中途失锁确认后自动恢复凝视引导，仅在人工机械接管、`PassAbortLatched` 或会话结束时永久释放任务云台通道 |
| 双模式独立超时与 `midcourse_e2e` 失锁悬停退出 | 全程 `e2e` 仅受 `e2e.timeout_ms`（默认 `300000` ms）约束，不受 `terminal_timeout_ms` 与 `optical_loss_timeout_ms` 误截断；`midcourse_e2e` 进入 `E2e` 后受 `e2e.terminal_timeout_ms`（默认 `60000` ms）约束，且导引头短暂失锁重锁清零计时、连续失锁满 `e2e.optical_loss_timeout_ms`（默认 `2000` ms）立即停止 Offboard 切回 `Hold` 悬停、释放云台、执行 `UnlockTarget`、刷盘非空 `<log_dir>/e2e/*.e2elog` 并上报 `TaskStatus::Failed`（不发送末制导 `TUNNEL Stop`） |

## 9. 不支持任务类型拒绝验证

下发不支持或未实现的任务类型时，机载启动校验必须立即明确返回不可用，不启动截短的任务树，也不误报完成。

## 10. 目标和安全验收

| 场景 | 通过标准 |
| --- | --- |
| GCS 目标 | 按 trackId 保存最新值，每个目标最多保留 `midcourse.target_history_size` 条历史 |
| 目标逐帧日志 | 每个被接受目标立即输出 `trackId`、`timestamp_ms`、`history_size`、`revision` 和完整 `geoPos`；重复或乱序帧明确告警 |
| 所需目标缺失 | AntiUav 创建满 2 秒且所需航迹连续 2 秒无有效更新后，每 2 秒输出提示，包含真实接收时间、时区偏移、timestamp_ms 和未更新时长 |
| 目标提示边界 | 错误航迹、重复或乱序数据不续期；从未收到明确标注；恢复后重新计时；停止、替换、接管、失败及完成后不再提示 |
| 历史就绪判断 | 匹配航迹从 `TaskInfo(Start)` 随带的有效 `targetHistory`（最多 20 帧）与任务启动后新帧（含 Arm／Takeoff 期间数据）累计满 `midcourse.target_history_size` 帧即初始化中制导；未随任务下发的任务前旧缓存不参与初始化，不累计日志条数，也不跨航迹累计 |
| 动态安全高度 | SystemParam 更新后，后续默认起飞使用新值 |
| 实机低电压 | 飞控连接正常且首次低于阈值时发送一次告警 |
| 电压恢复 | 电压恢复后解除锁存，再次低电压可重新告警 |
| 仿真低电压 | 仿真飞机不发送低电压告警 |

## 11. 测试报告

交付时至少记录：

```text
构建：通过/失败/未执行，命令与结果
自动化测试：逐项状态
硬件与联调测试：逐项状态、环境和设备
未执行项：原因和风险
失败项：日志位置、现象和初步定位
```

## 12. Alert 诊断上报验证

诊断信息上报规格见 [`SPEC.md#75-诊断信息上报`](SPEC.md#75-诊断信息上报)。构建后运行相关自动化测试：

```bash
ctest --test-dir /tmp/onboard_build -R '^(flight_control_diagnostics|alert_queue|task_scheduler_takeover|mission_node_timeout|route_preflight|self_check_node|midcourse_controller|agent_info)$' --output-on-failure
```

| 场景 | 通过标准 |
| --- | --- |
| 飞控文本 | `Debug` 不转发；`Info` 及以上保留原始级别和完整文本。同级同文 5 秒内只报一次，不同级别或文本立即上报，重连后可重新上报。 |
| 启动与队列 | 通信启动前可缓存 Alert，启动后按入队顺序发送；最多保留 256 条，溢出淘汰最旧消息且记录本地日志。停止后拒绝入队，并发发布不死锁。 |
| 指令与任务生命周期 | 开始先于结束；正常完成、启动失败、执行失败、超时、停止、替换及接管均有正确 ID、类型、状态与原因。自然结束和中止竞争、重复接管及迟到结果不重复产生终态。 |
| 任务内飞控动作 | Arm、Takeoff、自检、航线上传/启动等实际低频调用前有开始信息；SDK 拒绝或前置条件失败有具体原因。正常接管阻止旧执行不产生重复错误。 |
| 失败详情 | 派发失败保留原始错误，节点超时保留节点和超时信息，明确的完成条件失败及中制导失败传入结束详情。 |
| 状态基线与变化 | 每次连接首份有效模式、armed 和 inair 按当前状态上报，随后仅变化时上报；断开、恢复可见，旧连接回调不污染新状态。 |
| Offboard 降噪 | 连续运行不逐帧上报设定值；连续失败只报首次和原因变化，接口恢复成功后报一次。启动、重启和停止属于低频操作。 |

板端联调使用本次完整运行包部署到 uav1，连接 `tests/fleet.ini` 中的 SITL 主机，端口以包内预置为准。
通过实际 Zenoh 订阅（可用 `gcs_sim` 作为接收端解码打印）核对 `Alert` 的 `type` 和 `detail`，不能以机载本地日志替代上报证据。
验证实际飞控连接及有效遥测后，逐项检查独立指令、任务开始/结束、任务内动作、飞控文本和状态变化；
飞控拒绝、断连与 Offboard 故障通过受控仿真或自动化故障注入验证，未触发的场景必须明确标记未执行；
同时确认 `TaskState`、`SelfCheckResult`、`manual_takeover` 和低电压告警行为不退化。

## 13. AgentInfo 信息接口验证

`agent_info` CTest 使用关闭组播和 gossip 的 TCP 回环会话，验证启动上报、多个地面站标记上线和重连、重复标记去重、
已有标记的 history 发现，以及 `AgentInfo` 查询；回环测试同时验证首站上线、多站部分下线、末站下线和重连时的 GCS 链路状态、
业务报文不续期，以及不同发送方的控制报文分发和 `Ack`（不连接飞控）。

部署并在一号机验证：

```bash
python3 tools/fleetctl.py test-agent-info --count 1
```

`gcs_sim` 在板端独立进程中运行；测试地面站之间显式建立回环 TCP 连接，等待查询所需的身份信息和连接就绪后再执行查询：

1. 先在板端运行 ARM64 `agent_info_test`，在关闭组播和 gossip 的回环网络中验证首站上线、多站部分下线、末站下线、重连、history 恢复和无存活标记业务报文隔离。
2. 地面站已订阅时启动机载，收到一次 `AgentInfo`，观察期间没有周期重复；多站并发窗口允许现场其他地面站上线触发额外补报，但每条内容必须一致。
3. 实际机载进程接入两套测试地面站并验证聚合状态。现场没有其他地面站时，第一站上线后连接、第二站上线不重复变化、部分下线保持连接、末站下线后断开；现场有其他地面站参与时，连接和断开状态必须严格交替，并在报告中记录其 `agentId` 和完整转换序列。
4. 无地面站存活标记的独立会话发送唯一 `GcsTarget`，机载日志必须记录对应 `trackId`，但不得产生新的链路连接变化；测试地面站重连后再次收到机载 `AgentInfo`。
5. 按 ID 查询机载与地面站，验证 `agentType`、地址及 `isSim`。独立查询期间机载上报计数为零。
6. 不存在的 Agent 返回无响应或超时，非法查询类型明确失败。
7. 板端二进制校验和依赖自检成功，机载保持运行，SITL 环境中验证飞控连接和遥测。

不重启 SITL，除链路状态隔离验证所需的业务报文外不下发任务或飞控动作，不连接或处理视频流。证据保存到 `/tmp/onboard_logs/fleet/<run_id>/agent-info-report.json` 及对应原始日志。

## 14. 机载传统末制导（`midcourse_onboard_terminal`）验证

- **自动化单测**：在 ARM64 板端运行 `test_terminal_algorithm`、`pod_driver_test`、`onboard_terminal_controller_test`、`config_simulation_test`、`midcourse_controller_test`、`e2e_controller_test` 与宿主机 `python3 -m unittest tests/unit/test_fleetctl.py`，核对：
  1. 艾晟 D65/D75 104 字节帧 `frame[22..25]` 惯性视线角速度解码（陀螺仪字节置 `0` 仍正确解码），以及捷联（`jielian_a2416a`）与艾晟平台（`aisheng-d65`/`aisheng-d75`）后台 `Standby` → `ready` → 交班激活 → `50 Hz` `set_acceleration_ned` 闭环；
  2. 艾晟平台在朝天安装（`gimbal_mount_pitch_deg = 90°`）+ 非零 `omega_body_rad_s` 与 `body_rate_valid = false` 下均按惯性视线角速度输出精确 NED 加速度且不受机体角速度干扰；
  3. 捷联短暂失帧超过 `0.1 s`（未达 `seeker_timeout_s`）按 `slew_rate` 向零滑行且恢复锁定后平滑回升；`TargetLost`、`SeekerTimeout`、`onboard_terminal.timeout_ms` 超时、捷联 `body_rate_valid = false`、未 `ready` 激活、`seeker_type` 不匹配及非艾晟两轴型号拒收等异常路径均正确切 `Hold` 并判失败；
  4. `midcourse_onboard_terminal` 模式 `WaitTarget → Midcourse → OnboardTerminal` 全流程交班不断开 Offboard、不发送飞控 `TUNNEL Start/Stop`，且既有 `midcourse_px4_terminal`、`midcourse_e2e`、`e2e` 三条打击路径零回归。
- **板端部署与依赖检查**：全量部署至 `uav1`（`/home/firefly/plane`）后核对 `lib/libterminal_alg.so`、`lib/terminal_strapdown.ini` 与 `lib/terminal_two_axis_gimbal.ini` 随包到位、`ldd ./plane` 直连 `libterminal_alg.so` 且无 `not found`、`./plane --deps-check` 输出 `terminal_alg_status=Ok`，切换 `guidance_mode = midcourse_onboard_terminal`（D75 预置自动命中 `lib/terminal_two_axis_gimbal.ini`）时核对飞控建连后 `ATTITUDE` 遥测请求频率按 `[flight_control].high_rate_attitude_hz` 提升（默认 `attitude_rate_hz=100`）及 D75 SITL 闭环表现。

## 15. Offboard 退出高速受控缓减速验证

- **自动化单测**：在 ARM64 板端运行 `smooth_brake_test`、`config_simulation_test`、`emergency_priority_and_hold_test` 与 `task_scheduler_takeover_test`，核对低速平飞直通（0 ms 不触发）、高速水平与非对称垂向双边钳位斜坡（强风阻不反推加速、顺风大惯性 `v_lead_cap` 误差封顶）、`smooth_hover_settle_ms` 去抖、最大时长超时兜底、11 项 `[flight_control].smooth_hover_*` 配置校验，以及 `StopMotor`/`Disarm` 触发 `cancel_cleanup()` 无锁打断。
- **板端 + SITL 实飞全矩阵**：覆盖高速 `Route`/`Waypoint` 下发 `Hover` 或被任务替换时直接 `Mission → Hold`（不切入 `Offboard`、不触发机载缓减速）、全部 4 种 `AntiUav` 制导分支（`midcourse_px4_terminal` 含 3 s 平滑无 `ALTCTL` 退场、`e2e`、`midcourse_e2e`、`midcourse_onboard_terminal`）退出 `Offboard` 时的低速直通与高速受控缓减速，以及缓减速期间人工接管（保留飞手模式不发 `Hold`）与 `StopMotor` 急停打断。
