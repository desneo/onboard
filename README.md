# plane

> 本文面向项目使用者，说明项目背景、当前实现、构建运行方法和配置。目标需求见
> [`docs/SPEC.md`](docs/SPEC.md)，实现约束见
> [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md)，测试方法见
> [`docs/TESTING.md`](docs/TESTING.md)，机载与 PX4 的末制导接口见
> [`../common/docs/onboard-px4-terminal-guidance.md`](../common/docs/onboard-px4-terminal-guidance.md)。

## 项目背景

`plane` 是运行在无人机机载计算平台上的 C++17 应用，面向基于 PX4 的反无人机任务。程序连接飞控、地面站、其他无人机和相机控制接口，在单进程内完成状态管理、任务仲裁和行为树执行。本版本不启动图像处理、视觉插件和视频推流。

支持 Ubuntu 22.04 的 x86_64 与 ARM64，首要硬件平台为 RK3588。

## 核心功能场景

以下场景描述项目的目标用途；实际完成情况以“当前能力”和“当前已知限制”为准。

### 任务范围

本版本完全移除本地视觉处理。`AntiUav` 任务执行中制导，并按配置决定满足交班条件后持续中制导或进入末制导；
任务持续运行，直到目标雷达信息超时、任务失败、收到 Task Stop、新控制内容、人工接管或进程退出。
进入 Midcourse 前先由 `WaitTarget` 检查本次任务的首帧雷达信息，随包超时值为 5000 ms；
任务启动后完全没有有效更新时停留在该门控并失败，不创建中制导会话。任务前缓存不参与本次算法初始化。
从反无任务启动起累计 `midcourse.target_history_size` 指定数量的目标航迹有效数据，Arm／Takeoff 期间收到的数据有效；
进入 Midcourse 时数据已收齐且最新帧未超时，就立即初始化并使用 Offboard；若起飞阶段已进入 Offboard，则继续使用该模式；
启动前不以飞控末制导状态作为门槛，状态缺失、过期或不是 `NotStarted` 时记录 `[warn]` 后继续中制导；
首帧和任意后续有效帧之间超过阈值时停止 Offboard 并上报 `Failed`。中制导运行期间，
平台式导引头在尚未进入末制导且未人工接管时，按导引头有效跟踪状态在每个有效 tick 执行或暂停角度跟踪；
有效输出首次满足 `midcourse.handover_signal`（默认 `handover_ready`，可选 `following`）为 `true` 时立即请求导引头自动锁定，随后下发本 tick 最后一帧中制导设定值，
再检查飞控末制导状态；
只有同时满足配置信号为 `true` 且飞控状态属于当前连接、仍在有效期内并为 `ready=true/state=NotStarted` 时才构成完整交班条件。
随包及缺省 `terminal_guidance.enter_on_handover=true`，满足完整交班条件后机载停止中制导
设定值重发、下发 `Start`，随后由 `TerminalGuidance` 节点跟踪打击状态；设为 `false` 时机载记录提示并继续中制导。

### 单机飞行控制

地面站可以下发解锁、上锁、起飞、降落、返航、航点飞行、航线飞行、悬停和停桨等独立指令。航点和航线既可作为独立指令，也可作为复杂任务中的执行步骤。
机载支持 `SelfCheck` 起飞前自检，确认实际解锁后恢复上锁，并逐机回报执行结果。可用 `gcs_sim` 发令和查看结果。

### 最新控制内容优先

系统不维护任务或指令等待队列，任意时刻只执行一个 Task 或 Command。收到新的控制内容时，中止当前执行并立即切换到最新内容。
自检仅在空闲时启动，自检期间人工接管、显式上锁和停桨指令可以中止它。

人工接管优先于所有自动任务和指令。执行中，PX4 切入 `Position`、`Stabilized` 或非预期的 `Loiter` 时，机载立即停止旧执行的控制下发并通知地面站；起飞结束时飞控自动切回 `Hold` 属于正常交接，由 `Takeoff` 节点判定完成，不触发接管。飞手随后拨回原档位，旧执行也不会恢复。

### 相机／吊舱控制

机载通过 TCP 接入 D75 平台式导引头（艾晟 `aisheng-d75`，安装直径 75 mm），通过 UDP 接入中科 D80 和捷联 A2416A 吊舱。
TCP/UDP socket 均绑定预置中的 `pod_local_ip`，使吊舱流量使用板卡上与组网地址分离的本地源地址。艾晟和中科支持双轴连续转动、
单轴归零和指定机械角；三款型号均支持点选锁定、自动锁定、取消锁定和目标检测开关。自动锁定会先开启
目标检测再要求导引头自动选择视频目标，取消锁定会退出自动模式并停止当前跟踪；后续人工点选和机械控制
优先于自动模式。艾晟和中科支持电锁控制，固定光轴的捷联明确拒绝机械与电锁指令。机载按配置频率向
`sendToStation` 发布 `PodState`，`fields`
提供中文展示键和值。视频流地址随 `AgentInfo` 发布。厂商接口来源、命令映射和 SITL 支持边界见
[`docs/POD_PROTOCOLS.md`](docs/POD_PROTOCOLS.md)。

### 地面站与机间通信

系统通过 Zenoh 与地面站及其他无人机交换业务消息，支持向地面站、指定无人机和其他节点发送消息，并周期上报本机状态与当前任务状态。

## 当前能力

- 通过 UDP 或串口连接 PX4，采集位置、姿态、速度、电压和飞行模式。
- 执行解锁、上锁、起飞、降落、返航、悬停、停桨、航点和航线指令。
- 基于 Zenoh 接收地面站任务、指令、系统参数和目标信息。
- 周期广播本机状态，接收并缓存其他无人机的最新状态；位置更新不逐条打印，通过 Zenoh liveliness 仅记录上下线。
- 调度器按控制优先级仲裁单个 Task 或 Command，执行引擎通过 BehaviorTree 执行。
- 中制导控制器使用 common 公共类型直接调用 `libmidcourse_alg.so` 中的聚合门面 `MidcourseAlgorithm`。
- 机载按部署预置的 `pod_model` 确定中制导算法 `MidcourseSeekerType`：`jielian_a2416a` 为
  `Strapdown`，`aisheng-d75` 和 `zhongke_d80` 为 `TwoAxisGimbal`。两轴型号在 `[deployment].seeker_config_dir`
  （随包 `config/seekers`）下按 `<pod_model>.ini` 维护独立导引头参数文件的 `[seeker]` 节，并在中制导会话首拍通过
  `MidcourseAlgorithm::initSeekerFromIni` 加载（由算法库内部解析并换算为 rad 与 rad/s），用于交班候选规划和角度跟踪；
  捷联型号不读取导引头 INI 文件，使用算法默认捷联式配置。在留在中制导期间，只要未人工接管且导引头未处于有效跟踪状态，
  机载在每个有效 tick 的 `update` 后将实际吊舱角度和角速度由度制转换为弧度制，并调用 `updateGimbal()` 生成角度指令；
  任务编排按 `midcourse.handover_signal`（默认 `handover_ready`，可选 `following`）在有效输出首次满足时请求导引头自动锁定，
  并与飞控末制导准备状态共同完成交班，正式进入末制导时停止任务云台角度控制。
- 中制导算法与平台共享配置存放在随包打包的 `lib/midcourse_algorithm.ini`（`[midcourse_algorithm]` 节），由 `[midcourse].algorithm_config_file` 指定路径，收齐本次任务 N 帧严格递增雷达历史后通过 `MidcourseAlgorithm::initFromIni` 加载并以行为树 tick 周期传入 `update_dt_s`。
- 飞控连接建立后后台读取并缓存 `MPC_XY_VEL_MAX`、`MPC_Z_VEL_MAX_UP`、`MPC_Z_VEL_MAX_DN`、`MPC_ACC_HOR_MAX` 四项 PX4 系统参数并输出中文诊断日志，断连失效、重连重读。
- 配套 `gcs_sim` 监听 UDP 7790，将雷达 confirmed 航迹与 Zenoh 友机状态匹配，过滤友机后发布靶机。
- 中制导默认使用 `Velocity` 档，且 `Velocity` 与 `VelocityAcceleration` 均下发纯 NED 速度与航向（不含加速度前馈），也支持 Attitude Offboard 的姿态与推力设定值。
- 通过标准 MAVLink `TUNNEL` 接收飞控末制导 `ready/ready_msg/state`，并幂等下发 `Start/Stop`；应用负载只包含必要字段。
- `TerminalGuidance` 将 `Striking` 保持为任务执行中，将 `Failed` 映射为失败；末制导不提供成功终态，
  任务由 Task Stop、新控制内容、人工接管、异常或进程退出结束；
  启动确认、状态更新和清理均有明确超时。
- 本版本已停用图像采集、检测/MOT 和视频推流。
- 监测实机低电压并向地面站告警。
- 通过 `Alert` 上报飞控 `Info` 及以上的 `status_text`、低频飞控动作及失败、任务和指令开始/结束，
  以及连接、模式、解锁和离地状态变化；重复文本及周期 Offboard 发送异常按规则降噪。
- 已删除检测节点及原有视觉任务流程，相关任务启动时返回不可用。

当前已知限制：

- 末制导算法由飞控实现；机载只负责交班编排、命令下发和状态跟踪，不实现目标锁定判定或末段控制算法。
- 吊舱控制链路支持 TCP、UDP 和串口（`serial:///绝对设备路径:<波特率>`）；TCP/UDP 接入时，RK3588 须由系统网络预先在对应网口上配置 `pod_local_ip`。
- 友机状态参与 GCS 雷达航迹过滤，但尚未参与编队、避碰或其他协同决策。

## 目录概览

```text
src/                  机载程序源码
config/plane.ini      默认运行配置
config/seekers/       两轴导引头静态参数
config/profiles/      机群部署预置
tests/                测试代码及环境清单
scripts/              机载启停和自启部署脚本
tools/                打包和辅助程序
cmake/                CMake 依赖配置
docs/                 需求、架构和测试说明
```

完整目录职责见 [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md)。

## 外部依赖

- 公共数据模型与插件接口：`../common/common_include`
- 中制导 AArch64 动态库：`../algorithm/midcourse_alg/build/libmidcourse_alg.so`
- 中制导算法与平台共享配置文件：`../algorithm/midcourse_alg/config/midcourse_algorithm.ini`
- 预编译第三方库：`../../../3rdparty/common`
- 历史视觉插件和模型本版本不参与打包或运行。

中制导以 imported target 直接链接 `libmidcourse_alg.so`，运行包按其 SONAME 分发，并将共享配置一并打包到 `lib/midcourse_algorithm.ini`。
算法库与机载需使用同一版本的 `common_include/algorithm/midcourse_alg.h`；公共结构体变更后需重建算法库。
如通过 `PLANE_MIDCOURSE_ALG_LIBRARY` 或 `PLANE_MIDCOURSE_ALG_CONFIG` 指定路径，运行包使用对应路径下的算法库或配置文件。最终程序不得依赖
`libpluma`。主要依赖还包括 MAVSDK、Zenoh、
BehaviorTree.CPP、Standalone Asio、eventpp、GeographicLib、spdlog、fmt、nlohmann-json 和 magic_enum。

依赖缺失时应补充对应本地库，项目不会在线下载依赖。

## 构建与打包

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_CXX_COMPILER=/usr/bin/aarch64-linux-gnu-g++ \
  -DPLANE_MIDCOURSE_ALG_LIBRARY=../algorithm/midcourse_alg/build/libmidcourse_alg.so
cmake --build build -j
```

部署构建直接生成 ARM64 的独立运行目录 `build/plane/`，包含主程序、`lib/` 下的中制导库与 `lib/midcourse_algorithm.ini` 及运行库、`config/` 下的主配置与 `config/seekers/*.ini`、`config/zenoh.json5` 和全部预置；本版本不暂存图像插件、
模型、检测配置、Pluma 或 RKNN 库。

已有构建目录也可以手动重新打包：

```bash
./tools/package.sh build
```

打包脚本会收集 `/lib`、`/usr/lib` 之外的项目/三方动态库。系统库仍需由目标机提供。

## 运行与停止

### 部署独立运行目录

`build/plane/` 包含本说明、主程序、配置、启停与自启部署脚本和项目动态库。本版本启动不需要模型或图像插件。在目录根部执行：

```bash
cd /path/to/plane

# 确认目标机架构正确、关键文件齐全，并检查随包动态库解析。
uname -m
test -x plane && test -f config/plane.ini && test -d lib
! ldd ./plane | grep 'not found'
./plane --deps-check
```

每次部署均以本次完整运行包为唯一来源。部署前在包内 `config/plane.ini` 选择预置，
`[deployment].profile` 必须是非空的包内相对路径，并引用实际随包的预置文件。
`fleetctl` 在停止板端程序前检查运行包，从包内配置生成部署目录，再将程序、`lib/`（动态库与 `lib/midcourse_algorithm.ini`）、脚本、
主配置、`config/seekers/` 导引头参数、Zenoh 原生配置和全部预置全量同步到板端。已存在的预置覆盖更新，包外遗留部署文件删除，
只保护运行目录的 `logs/`，其中历史日志和 `logs/core/` 保留。
部署不读取、合并或继承板端已有配置。整目录回退备份独立保存，不参与本次配置生成。

### 安装开机自启服务

在 Ubuntu 22.04 板卡上，从独立运行目录执行以下命令。先用 `stopplane.sh` 停止已有的手动进程，再用部署账号安装服务。

```bash
cd /home/firefly/plane
./stopplane.sh
sudo ./install-plane-service.sh install
systemctl status plane.service
tail -F logs/plane.log
```

安装脚本先执行 `timedatectl set-timezone Asia/Shanghai`，将板端时区设为 UTC+8 北京时间，再启动 `plane.service` 并启用开机自启。时区设置失败时会提示修复命令并继续安装；卸载服务不恢复时区。服务以调用 `sudo` 的部署账号运行，直接以 root 执行安装脚本时使用运行目录的属主账号。服务最早在系统开机满 10 秒时启动。后台运行时应用日志写入 `logs/plane.log`，启动脚本和第三方库的标准输出、错误可用 `sudo journalctl -u plane.service -f` 查看。

使用 `./runplane.sh --service [plane_dir]` 启动后台服务，使用 `./stopplane.sh` 停止。主动停止会取消已排队的自动重启，保留下次开机自启。服务模式的优雅停机超时为 10 秒，手动模式可通过 `./stopplane.sh [超时秒数]` 指定。
启动脚本会检查当前时区名称是否为 `Asia/Shanghai`。不是该时区或无法读取时，脚本输出警告和 `sudo timedatectl set-timezone Asia/Shanghai`，但不阻止程序启动。

异常退出后等待 5 秒重启。60 秒内最多启动 5 次，超过限额进入 `failed`。排除故障后执行 `sudo systemctl reset-failed plane.service`，再执行 `./runplane.sh --service`。

安装脚本通过 `sysctl.d` 设置板卡的全局 `kernel.core_pattern`，内核直接写入运行目录下的 `logs/core/core.<进程名>.<PID>.<Unix 时间戳>`。core 全部保留，由部署人员清理。板卡上其他可生成 core 的进程也使用该路由，写入需要目标目录权限。遇到外部 core 处理器或会覆盖该规则的配置时，安装脚本会报告冲突。

更新服务时，先停止现有服务，部署运行包后重新执行安装命令。执行 `sudo ./install-plane-service.sh uninstall` 可停止并卸载服务，移除它管理的全局 core 规则。当前路由仍由该规则管理时，卸载恢复安装前的路由。卸载保留配置、日志和历史 core，包括已有的 `logs/cores/` 文件。

### 手动运行

服务正在运行、启动或等待重启时，先执行 `./stopplane.sh`，再在终端启动前台进程。

```bash
./runplane.sh
```

前台运行时，应用日志同时输出到终端和日志文件。按 `Ctrl+C` 退出，再用 `./runplane.sh --service` 恢复后台服务。
查看启动用法可执行 `./runplane.sh --help`。启动脚本会自动为 `plane` 和已有的 `stopplane.sh` 补齐执行权限。
若上传工具丢失了启动脚本自身的执行权限，可使用 `bash ./runplane.sh` 启动。

无人值守后台启动及状态检查：

```bash
mkdir -p logs
nohup ./runplane.sh >logs/plane.stdout.log 2>&1 &
pgrep -a -x plane
tail -f logs/plane.log
```

主日志固定写入 `logs/plane.log`，重启后追加；单文件达到 50 MB 后按
`plane.1.log`、`plane.2.log` 至 `plane.5.log` 轮转（序号越小越新，超过 5 份淘汰最旧文件）。
全局日志级别由 `[logging].level` 配置，默认 `info`，支持 `trace`、`debug`、`info`、`warn`、
`error`、`critical` 和 `off`。程序运行中保存 `config/plane.ini` 后自动应用新级别，日志文件和
前台控制台同步生效；非法配置保留当前级别。其他配置仍须重启程序生效。
普通 `[info]` 日志按 `[logging].flush_interval_ms` 批量刷新，默认 1000 ms，必须为正整数；
即使没有后续日志，周期刷新也会使已有内容可被 `tail -f` 读取。
`[warn]`、`[error]` 以及任务、指令和自检的成功、失败、中止结束摘要立即刷新。
前台和 `--no-console` 模式使用相同的文件刷新策略，正常退出前刷新剩余日志。
刷新使用 `fflush` 将内容交给系统文件缓存，不承诺断电后日志仍完整保留。
项目人工编写的运行日志和业务描述均使用中文；日志级别保留 spdlog 的 `[info]`、`[warn]`、
`[error]` 等原始英文标识，线程 ID 直接显示为数字方括号（如 `[701742]`）。API、协议、类型、枚举、
配置键、函数参数名、结构体及其字段名和第三方库
原始错误等代码标识保留原文。飞控连接后的 PX4 参数诊断缓存日志使用 `MPC_XY_VEL_MAX`、`MPC_Z_VEL_MAX_UP`、
`MPC_Z_VEL_MAX_DN`、`MPC_ACC_HOR_MAX` 原名。中制导会话首拍（等待 N 帧雷达历史前）对两轴型号调用
`MidcourseAlgorithm::initSeekerFromIni` 加载导引头 `[seeker]` 配置；收齐本次任务 N 帧严格递增雷达历史后，
以行为树 tick 周期 `update_dt_s = 1.0 / tree_update_rate_hz` 调用 `MidcourseAlgorithm::initFromIni` 完成初始化，
同时记录初始化历史帧数、首次目标增量更新以及 Offboard 启动。
中制导算法的 `MidcourseAlgorithm::initSeekerFromIni`（仅两轴型号）、`MidcourseAlgorithm::initFromIni`
与 `MidcourseAlgorithm::updateTarget` 每次调用均按调用顺序以 `[info]` 输出完整入参（其中 `initSeekerFromIni` 记录
`ini_path` 与 `seeker_type`，`initFromIni` 记录全部历史量测 `history`、`ned_ref`、`ini_path`、`update_dt_s`、
`trackId` 与 `seeker_type`，`updateTarget` 记录原始目标量测 `measurement`）、返回值和原始 `error`；
算法库自身同时输出 `[配置]` 指纹与参数摘要。
`MidcourseAlgorithm::update` 的完整输入输出按 1 Hz 成对记录，会话首次调用和调用失败时立即记录，
输入包含实际航向的本机状态；平台式导引头还包含由本机实际滚转、俯仰和偏航生成的 body→NED 四元数，
捷联式的 `quat_body_to_ned=nullopt`。算法调用及控制下发仍按每个 BT tick 执行。
`update` 还记录有效的速度加速度指令或姿态四元数与推力，以及 `eta_seconds`、`following` 和
`terminal_confirmed`、`handover_ready`；`yaw_rad` 为空时显示 `nullopt`，调用失败时显示无有效输出。
本项目中制导适配层日志摘要中的速度、加速度、角度、角速度和 `eta_seconds` 固定显示 2 位小数，四元数固定显示
4 位小数，`thrust_body` 固定显示 3 位小数；显示时舍入，舍入为零时不保留负号。
位置和算法字段保持公共接口原名，协议 JSON、原始数据和业务计算不进行显示舍入。
成功向 `sendToStation` 发布的 `PodState` 以 `[debug]` 记录完整 `payload`，包含 `fields`
的实际键值；日志频率与 `camera.pod_state_report_hz` 一致，默认 `info` 级别不输出。
平台式中制导在每个有效 `update` 后调用 `updateGimbal()`：吊舱实际偏航／俯仰角及角速度由
deg／deg/s 转换为 rad／rad/s 输入算法，`AngleTrack` 的 `az_rad/el_rad` 直接转换为右偏航为正、上俯仰为正的
`yaw_deg/pitch_deg` 下发，`Hold` 不产生新机械指令。调用失败或输出非法时仅限频记录 `[warn]` 并继续飞行中制导。
人工 `SetRate`、单轴归零或 `SetAngles` 会接管本次会话的角度控制；新会话恢复算法控制，后续交班自动锁定仍可接管。
`updateGimbal` 的完整输入输出按 1 Hz 成对记录，会话首次调用、模式变化和失败时立即记录；重复失败告警限频。
机载不调用 `notifyHandoverConfirmed()`；有效算法输出首次满足 `midcourse.handover_signal`（默认 `handover_ready`，可选 `following`）为 `true` 时，
任务编排先请求自动锁定，再下发本 tick 中制导设定值并读取飞控末制导状态；每次记录的 `update` 输出满足配置信号时紧随输出 `中制导已具备交接: handover_signal=<值>`；正式交班进入末制导时停止 `updateGimbal()`。
自动锁定确认失败只限频告警，不直接切换飞控模式或使任务失败；只有同时取得当前连接内有效的飞控末制导准备状态时才构成完整交班条件。
`terminal_guidance.enter_on_handover=false` 时，条件每次由不满足变为满足均记录一次提示，中制导继续逐 tick
调用算法和下发控制，不释放设定值发布权、不发送 `Start`、不进入 `TerminalGuidance`；设为 `true` 时才执行交班。
末制导只在连接／订阅建立、`ready/ready_msg/state` 首次到达或变化、交班、首次 `Start`、进入 `Striking/Failed`、
启动或状态超时及 `Stop/NotStarted` 清理时记录关键日志；普通停止记录 Hold，人工接管保留飞控实际模式。
`ready` 是交班判断的唯一依据，`ready_msg` 低四位只翻译为目标识别、飞机解锁、高度条件和遥控器打击开关
诊断。高度条件无论满足与否均附带当前连接最新 `geoPos.height`；位置遥测不可用时明确记录“不可用”，
机载不按高度值复算飞控判断。
周期状态和命令重试不逐帧记录，非法报文日志限频。
每个被接受的 GCS 目标都立即打印，包含 `trackId`、`timestamp_ms`、`history_size`、`revision` 和完整
`geoPos`；非法、重复或乱序目标分别记录忽略原因和原始字段。
`AntiUav` 从任务创建成功起监测所需目标，覆盖 Arm／Takeoff、WaitTarget、Midcourse 和 TerminalGuidance：任务开始满 2 秒后，
连续 2 秒无有效更新则每 2 秒提示一次，包含本机上次接收时间及其时区偏移、原始 `timestamp_ms`
和未更新时长。从未收到时显示“从未收到”和 `timestamp_ms=<无>`。收到有效更新后重新计时，
任务结束后停止提示；无任务或独立 Command 不提示。提示间隔固定，无需配置。
多机部署同样使用此目录，不再为每次启动创建日期目录。
飞控 `STATUSTEXT` 按 `[info]` 输出，格式为 `飞控 STATUSTEXT：type=<类型> text=<飞控原文>`，保留 MAVSDK 的 `type` 和 `text`。
`plane.stdout.log` 单独记录标准输出和错误输出，包含重复的程序日志以及第三方库、插件和启动脚本输出；
它不参与主日志轮转，后台启动时覆盖。

停止程序（默认等待 10 秒优雅退出）：

```bash
./stopplane.sh
```

若启动失败，查看终端输出、`logs/plane.log` 或手动后台运行时的 `logs/plane.stdout.log`，并运行 `ldd ./plane` 检查运行库。

### 从源码树运行

从源码树启动：

```bash
./scripts/runplane.sh
```

或指定独立运行目录：

```bash
./scripts/runplane.sh /path/to/plane_dir
```

启动脚本会补齐执行权限后运行 `plane`，不再检查图像模型或调用 `rknn-inspect`。

停止程序：

```bash
./scripts/stopplane.sh
```

打包后启停与自启部署脚本均位于独立运行目录根部。

直接运行及依赖检查：

```bash
cd build/plane
./plane
./plane --deps-check
```

程序从当前工作目录读取 `config/plane.ini`，因此直接运行时应位于独立运行目录。

## 配置说明

配置项按模块放在 `[section]` 下，采用 `key = value` 格式。默认配置见 [`config/plane.ini`](config/plane.ini)。

### 机群部署预置

`config/plane.ini` 的 `[deployment].profile` 必填且不能为空；部署时必须以包内相对路径引用随包预置。
默认使用场景 02 的 D75 平台式导引头（艾晟 `aisheng-d75`，安装直径 75 mm）仿真预置；只运行一架飞机时，也使用仅包含该飞机的预置。

```ini
[deployment]
profile = config/profiles/sitl_aisheng-d75.ini
seeker_config_dir = config/seekers
```

预置使用飞机 ID 作为飞机节名，`board_ip` 和 `fc_url` 必填。UDP 飞控可填写 `udpout://192.168.1.56:14580`，串口可填写 `serial:///dev/ttyS0:57600`。使用 TCP 或 UDP 吊舱时均须填写 `pod_local_ip`，并由 Ubuntu 网络配置在对应网口预先配置该地址。以下为默认预置中的地面站和一号机。

```ini
[groundstation]
# 地面站 Zenoh TCP 监听所在的 IPv4 地址
ip = 192.168.1.41

[uav1]
# 用于飞机身份识别、Zenoh 监听及地面站和机间通信的板卡 IPv4 地址
board_ip = 192.168.1.100
# 用于吊舱 TCP 通信的板卡本地源 IPv4 地址
pod_local_ip = 192.168.1.120
# 飞控连接地址
fc_url = udpout://192.168.1.56:14580
# 吊舱型号
pod_model = aisheng-d75
# 吊舱视频流地址
pod_video_url = rtsp://192.168.1.56:8554/aisheng_d75
# 吊舱控制和遥测 TCP 远端地址
pod_control_url = tcp://192.168.1.56:8001
# 是否转发收到且校验通过的导引头状态原始帧
pod_status_forward_enabled = true
# 状态原始帧转发目的端点，支持 UDP 或串口
pod_status_forward_url = udp://192.168.1.56:9000
```

启动时，程序用已启用的非回环网卡 IPv4 地址匹配 `board_ip`。预置须有唯一匹配，飞机 ID 和板卡 IP 在文件内也须唯一。配置无法读取、必填项无效或匹配失败时，程序退出并记录原因。
命中的节提供本机身份、飞控连接和吊舱配置，`pod_video_url` 随 `AgentInfo` 上报。
`pod_model`、`pod_video_url` 和 `pod_control_url` 均可留空。`pod_control_url` 支持 `tcp://`、`udp://` 和 `serial:///绝对设备路径:<波特率>`；配置 TCP 或 UDP 吊舱时，`pod_local_ip`
缺失、不是有效单播 IPv4 或无法绑定只会禁用吊舱控制并通过日志和 `PodState` 提示，不会阻止
飞控、Zenoh 和其他业务模块启动。TCP/UDP socket 均绑定 `pod_local_ip` 和系统分配的临时端口，串口吊舱无需 `pod_local_ip`。

`[deployment].seeker_config_dir` 指定两轴导引头静态参数目录，随包值为 `config/seekers`。
该目录下按型号存放独立的 `config/seekers/aisheng-d75.ini` 与 `config/seekers/zhongke_d80.ini`，
文件内统一使用 `[seeker]` 节配置 `mount_yaw_deg`、`mount_pitch_deg`、`az_min_deg`、`az_max_deg`、`el_min_deg`、
`el_max_deg`、`az_rate_max_deg_s`、`el_rate_max_deg_s`、`state_timeout_s` 九项度数/秒制参数。
两轴型号（`aisheng-d75`、`zhongke_d80`）在启动加载配置时自动解析 `<seeker_config_dir>/<pod_model>.ini`
并校验文件可读且包含 `[seeker]` 节，在中制导会话首拍由 `MidcourseAlgorithm::initSeekerFromIni` 解析并换算为弧度与 rad/s；
捷联 `jielian_a2416a` 使用固定光轴，不要求也不读取导引头 INI 文件。

`pod_status_forward_enabled` 缺省为 `false`。启用时 `pod_status_forward_url` 必填，
支持 `udp://<IPv4>:<端口>` 和 `serial:///绝对设备路径:<波特率>`。机载只转发型号驱动
校验通过的厂商原始状态帧：UDP 一帧对应一个数据报，串口按原字节连续写入且不加
额外分隔符。输出不可用或拥塞时丢弃旧状态帧并周期重试，不影响吊舱控制、`PodState`
和飞控链路。

程序在本机 `board_ip` 的 TCP `7447` 端口监听，主动连接 `groundstation.ip` 和按 IPv4 数值升序排列的所有其他飞机。
连接和监听端点由预置统一生成。`groundstation.ip` 可省略或留空，填写时须为单播 IPv4，且与所有板卡 IP 不同。
同一机群的 `board_ip` 应是节点之间可达的地址。地面站使用现有的 `tcp/0.0.0.0:7447` 监听。

随包预置文件按 `sitl_<pod_model>.ini` 命名，可选 `jielian_a2416a`、`two_axis`、`aisheng-d75` 和 `zhongke_d80`。
艾晟、捷联和中科 SITL 预置将 uav1～uav4 的有效原始状态帧分别转发到仿真主机
`9000`～`9003` 端口；`real_test.ini` 和尚未接入 `PodDriver` 的 `sitl_two_axis.ini` 关闭转发。
这些端口由 PX4 SITL 的型号桥接模块监听，桥接模块校验并解析厂商原始帧后发布相应
uORB 遥测主题；艾晟和捷联的 104 字节帧发布为 `dyt_aisheng_telemetry`。联动验收既要确认
转发前后 UDP 载荷逐字节一致，也要将 uORB 全部协议字段与同一原始帧的独立解码结果比较。
仿真预置的地面站为 `192.168.1.41`，`real_test.ini` 的地面站为 `192.168.1.200`。
部署客户机群时，将对应 INI 放入本次运行包的 `config/profiles/` 并修改包内主配置的 `profile`。
飞机身份、飞控连接和吊舱配置仅从命中的预置节读取；主配置保留安全高度、频率、超时和算法等通用参数。
`profile` 缺失、留空或预置无法读取时，程序在启动飞控和 Zenoh 前退出。

### 系统与通信

| 配置 | 说明 |
| --- | --- |
| `system.safe_height_m` | 未指定起飞高度时使用的安全高度 |
| `system.log_dir` | 日志目录 |
| `logging.level` | 全局日志级别，默认 `info`；支持 `trace`、`debug`、`info`、`warn`、`error`、`critical`、`off`，运行中修改后自动生效 |
| `logging.flush_interval_ms` | 普通日志批量刷新周期，默认 1000 ms，必须为正整数；警告、错误和任务／指令／自检结束摘要立即刷新 |
| `camera.pod_state_report_hz` | `PodState` 上报频率，必填正整数，随包配置为 5 Hz |
| `system.state_report_period_ms` | 状态上报周期 |
| `communication.zenoh_config_file` | Zenoh 原生配置文件，默认 `config/zenoh.json5` |
| `communication.ack_timeout_ms` / `ack_max_retries` | 可靠消息确认超时和重试次数 |
| `communication.rx_queue_max` | 通信接收队列容量，满时丢弃最旧消息 |
| `communication.debug_log` | 是否记录 Zenoh 消息目标端点 |

Zenoh 使用 peer 模式。机群预置通过 TCP 单播建链，组播发现和 gossip 由 Zenoh 原生配置控制，默认开启。
`config/zenoh.json5` 将 `transport/unicast/open_timeout` 设为 `2000` 毫秒，限制每次主动建链的等待时间；
连接失败后仍按默认策略重试。该值不改变基于 `station/liveliness` 的地面站链路状态或业务消息确认超时。
从运行目录根部启动时加载此文件；清空 `zenoh_config_file` 则使用 Zenoh 库的默认配置。
SITL 测试统一使用 `tests/fleet.ini` 的 `simulator.host`（当前为 `192.168.1.56`）。
测试部署使用包内预置的 SITL UDP 端口，主机统一为清单中的仿真主机；启动前核对对应端口实际监听，
启动后验证实际飞控连接和遥测。串口连接按包内预置执行。

### 飞控与任务

| 配置 | 说明 |
| --- | --- |
| `flight_control.heartbeat_timeout_ms` | MAVSDK 心跳超时 |
| `flight_control.telemetry_rate_hz` | 飞控核心运动遥测（`position`、`velocity_ned`、`attitude_euler`）请求频率，正整数，默认 30 Hz |
| `flight_control.route_speed_m_s` | 航点、航线以及航线开始前临时高度航点的速度 |
| `behavior_tree.tree_update_rate_hz` | 行为树刷新频率，必填正整数，随包配置为 20 Hz |
| `behavior_tree.node_timeout_ms` | 普通行为树节点的统一超时（默认 600000 ms），包括起飞和航线前高度调整。Route 正式航线阶段持续等待飞控任务进度完成 |
| `behavior_tree.height_adjust_tolerance_m` | 航线开始前调整相对高度的到达容差 |
| `deployment.seeker_config_dir` | 两轴导引头静态参数目录，随包值为 `config/seekers`；两轴型号启动时自动解析 `<seeker_config_dir>/<pod_model>.ini` 并校验文件可读且含 `[seeker]` 节，捷联型号不读取 |
| `midcourse.target_history_size` | 每航迹目标历史缓存帧数，同时为 Midcourse 初始化所需的本次任务有效帧数。必填，范围 5～30，随包配置为 20 |
| `midcourse.init_timeout_ms` | 进入 Midcourse 后等待本次任务累计满 `target_history_size` 帧严格递增雷达数据的最长时间，默认 30000 ms |
| `midcourse.target_timeout_ms` | 当前目标连续无有效更新的超时，整个 Midcourse 阶段适用。必填正整数，随包配置为 5000 ms |
| `midcourse.handover_signal` | 中制导满足判断（自动锁定触发、交接提示及交班条件）使用的算法输出信号。支持 `handover_ready` 或 `following`，缺省为 `handover_ready`（随包配置为 `following`）。非热加载，修改后需重启 |
| `midcourse.algorithm_config_file` | 中制导算法与平台共享 INI 路径，缺省及随包值为 `lib/midcourse_algorithm.ini`；启动加载时校验包含 `[midcourse_algorithm]` 节，中制导初始化时传给 `MidcourseAlgorithm::initFromIni` |
| `terminal_guidance.enter_on_handover` | 完整交班条件满足后是否进入末制导。随包及缺省值为 `true`，执行交班；设为 `false` 时继续中制导。非热加载，修改后需重启 |
| `terminal_guidance.status_validity_ms` | 交班前飞控末制导状态允许的最大接收间隔，默认 200 ms |
| `terminal_guidance.start_timeout_ms` | 首次下发 `Start` 后等待 `Striking` 的最长时间，默认 200 ms |
| `terminal_guidance.status_timeout_ms` | `Striking` 期间允许的最大状态接收间隔，默认 1000 ms |
| `terminal_guidance.stop_timeout_ms` | 清理时重发 `Stop` 的最长时间，默认 200 ms |

`config/plane.ini` 不包含 `[midcourse_algorithm]` 节，机载不维护算法与平台参数的字段映射，也不以飞控参数缓存覆盖算法速度或加速度限值。
中制导算法与平台共享配置来自 `../algorithm/midcourse_alg/config/midcourse_algorithm.ini`（含 `[midcourse_algorithm]` 节），
在构建打包阶段随 `libmidcourse_alg.so` 一并打包到运行目录 `lib/midcourse_algorithm.ini`，包含平台速度与指令加速度限幅、
平台质量与推力标定、`control_output_mode`（`Velocity`、`VelocityAcceleration` 或 `Attitude`）、`target_invalid_grace_s`、
捕获窗与交班几何、代价搜索、重规划、交班点平滑、轨迹跟踪、初始高度恢复、跟随段、`enable_internal_terminal_confirmation`（固定为 `false`）
及 `handover_ready` 判据等全部算法参数。本次任务收齐 N 帧严格递增雷达历史后，`MidcourseController` 以行为树 tick 周期
`update_dt_s = 1.0 / tree_update_rate_hz` 调用 `MidcourseAlgorithm::initFromIni(history, ned_ref, ini_path, update_dt_s, error)`，
调用传入的 `update_dt_s` 覆盖算法 INI 中同名周期；原始目标量测时间戳随历史和增量帧传入算法。

D75 静态参数在 `config/seekers/aisheng-d75.ini` 的 `[seeker]` 节配置为 `mount_yaw_deg=0.0`、`mount_pitch_deg=90.0`，
方位限位 `[-60.0, 60.0] deg`，俯仰限位 `[-80.0, 30.0] deg`，两轴最大角速度均为
`60.0 deg/s`，`state_timeout_s=0.1`。中科 D80 在 `config/seekers/zhongke_d80.ini` 的 `[seeker]` 节配置为
`mount_yaw_deg=0.0`、`mount_pitch_deg=90.0`（零位光轴朝模型 FLU `+Z`，在算法 FRD 坐标下对应向上 `90°`），
方位限位 `[-90.0, 90.0] deg`，俯仰限位 `[-90.0, 30.0] deg`，两轴最大角速度均为 `20.0 deg/s`，`state_timeout_s=0.1`。
中制导会话首拍（等待 N 帧雷达历史前），`MidcourseController` 按 `pod_model` 确定 `MidcourseSeekerType`
（`jielian_a2416a` 为 `Strapdown`，`aisheng-d75` 与 `zhongke_d80` 为 `TwoAxisGimbal`）；
两轴型号调用 `MidcourseAlgorithm::initSeekerFromIni(ini_path, seeker_type, error)` 加载 `[seeker]` 配置
（由算法库内部换算为弧度与 rad/s）以约束交班候选和角度跟踪，并以 `state_timeout_s` 判定实际吊舱反馈是否仍可用于控制；
捷联型号不调用 `initSeekerFromIni`（算法默认捷联式），也不调用 `updateGimbal()`。未知或未配置的
`pod_model` 不得启动中制导。

末制导命令按 50 ms 重发；交班状态有效期、启动确认、运行状态更新和停止清理的超时由
`[terminal_guidance]` 配置，随包值分别为 200、200、1000 和 200 ms。PX4 侧打击状态上报频率由
`DYT_TG_STAT_HZ` 配置，默认 20 Hz；这是本功能唯一新增的 PX4 参数，不修改现有 PX4 参数。

UDP 飞控端口默认使用场景 02 的 API/Offboard 链路 `14580`～`14589`；`14280`～`14289` 仅作为
旧 onboard payload 配置的兼容端口。连接到上述任一 SITL 端口时，程序将本机视为仿真飞机，
并禁用低电压告警。仿真连接以 MAVSDK `GroundStation` 身份持续发送 GCS 心跳，满足 PX4 的
GCS 预检；串口和其他 UDP 连接仍以 `CompanionComputer` 身份接入真实飞控。

### 安全

| 配置 | 说明 |
| --- | --- |
| `safety.alert_voltage_threshold_v` | 实机低电压告警阈值 |

除 `logging.level` 外，配置文件修改后重启程序生效；`logging.level` 保存后由程序自动热加载，
`SystemParam` 消息可在运行中更新安全高度。

## AgentInfo 上报与查询

机载和地面站通过 `sendToAll` 发布 `AgentInfo`。节点启动、发现其他节点上线或重连时上报，
重复上线通知按存活标记去重。各节点在同一 Zenoh 网络中使用唯一的 `agentId`。
字段、枚举和通信地址见 [`model/message.h`](../common/common_include/model/message.h) 与[跨端流程](../common/docs/groundstation-onboard-flow.md)。
机载以 `station/liveliness/{stationId}` 作为地面站链路状态的唯一依据：任一地面站存活标记上线时为已连接，
最后一个标记下线时为已断开。`TaskInfo`、`Command`、`SystemParam`、`GcsTarget` 和 `PodCommand` 等业务报文不改变该状态。

机载的 `agentType = "Vehicle"`，`isSim` 沿用飞控仿真判定。`gcs_sim` 上报 `agentType = "GroundStation"` 和
`isSim = true`，默认 `agentId = "gcs-sim"`。多实例联调时分别用 `--sender-id` 设置唯一 ID，通信 IP 由 `--board-ip` 指定。
机载 `CommunicationApi::queryAgent` 通过 `queryToAgent/{agentId}/AgentInfo` 查询，两种角色使用相同地址格式。

使用配套工具查询机载或地面站。

```bash
./build/gcs_sim --query AgentInfo --agent-id uav1 --no-radar-udp --listen-seconds 1
```

`--agent-id` 默认取 `--plane-id`。可用 `--connect tcp/<host>:<port>` 指定 Zenoh 端点，
`--query-timeout-ms 2000` 设置超时。独立查询追加 `--no-presence`，跳过本工具的上线标记、上报和查询响应。
查询失败、类型不支持或没有响应时，工具返回非零退出码。

自动化控制场景可追加 `--control-settle-ms <ms>`：工具在建立 Zenoh 上行订阅与地面站
存活标记后，先等待指定时长使路由匹配完成，再发送 Task 或 Command。默认不等待；该参数
只影响控制报文的发送时机，不增加重发或改变 Ack 语义。

## 雷达入口与中制导联调

`gcs_sim` 默认监听 `0.0.0.0:7790`。雷达对外只有 `type=radar_tracks`、`schema_version=1` 一种
UDP JSON 报文，每个扫描周期对应一个完整数据报；`tracks` 可以为空，也可以同时包含 `confirmed`
和 `coasting`。空扫描和保持航迹会被正常接收，但只有 `confirmed` 航迹参与友机过滤并发布为
`GcsTarget`，载荷包含 `trackId`、`geoPos` 和 `timestamp_ms`。防守飞机坐标从 Zenoh `VehicleState`
获取。GCS 使用扫描时间外推友机位置，对 50 米内的 confirmed 雷达航迹做全局一对一匹配并过滤；友机没有出现在某次
雷达扫描中不会阻塞靶机，但友机状态缺失或过期时整帧暂停转发。

运行时每 5 秒至多输出一次雷达接收统计，分别记录 UDP 数据报、有效 `radar_tracks` 扫描、
无靶机输出扫描和已发布靶机数量，用于区分网络未到达、空/保持扫描和 confirmed 靶机发布。

按包内预置启动 `192.168.1.56` 的 PX4 SITL（默认一号机为 `14580` 端口）后，可执行：

```bash
python3 tools/fleetctl.py test-midcourse --count 1 --target-track-id <track_id>
```

工具部署到 `uav1`，监听 `192.168.1.100:7790`。以下 N 表示 `midcourse.target_history_size` 的配置值。
机载程序从启动起持续缓存每个航迹最近 N 帧，但每个反无任务建立独立的初始化数据集，不使用任务启动前缓存。
测试从反无任务启动后持续发送目标航迹 N 帧有效且时间戳严格递增的数据，确认 Arm／Takeoff 期间数据参与累计，
进入 Midcourse 时数据就绪便立即初始化和使用 Offboard，再发送第 N+1 帧验证
增量更新、持续运行和 Task Stop 清理。目标 ID 留空时，机载只在当前候选唯一时自动锁定。

对已启动的场景 02 执行完整自动交班验收时，使用：

```bash
python3 tools/fleetctl.py test-midcourse --count 1 --sitl-auto-target
```

工具在仿真主机启动场景自带的 `radar_manager.py`、唯一 `xiaobianfu` 靶机和 PX4
`dyt_tg_sim start -m striking`，确保部署副本中 `terminal_guidance.enter_on_handover=true`，并按当前 `midcourse.handover_signal` 校验交班证据。随后实际下发 `AntiUav`，并按日志和 GCS 收到的真实 `PodState` 核对
`<handover_signal>=true → 中制导已具备交接 → AutoLockTarget → 本 tick 中制导设定值 → PX4 状态检查 → Start → Striking`，
确认任务持续运行后下发 Task Stop，再核对 `Stop → UnlockTarget → 自动锁定关闭确认` 的完整顺序。报告和原始证据保存在
`logs/fleet/<run_id>/`。

由用户通过地面站下发任务并联合验收时，执行：

```bash
python3 tools/fleetctl.py test-midcourse --count 1 --manual-task
```

人工发令模式将完整运行包部署到 `192.168.1.100:/home/firefly/plane`，检查飞控连接、实际遥测和通信，
启动只观测的 GCS 并采集证据。该 GCS 使用 `--no-radar-udp`，不会代替现有地面站转发雷达；工具保持现有
SITL 和用户雷达链路，只接收用户实际下发的任务及目标更新，
不自动发送 Task、Command 或 Task Stop。出现“环境已就绪，可以开始下发反无任务。”后，
用户保持当前目标雷达更新并下发任务；按实际 `taskId` 和目标航迹检查 Offboard 持续控制与 1 Hz 日志。
平台式预置还须核对交班前持续出现的 `updateGimbal AngleTrack`、实际吊舱角度变化和对应 `SetAngles` 控制帧。
首次满足 `midcourse.handover_signal`（默认 `handover_ready`，可选 `following`）后，机载请求导引头自动锁定并持续重试至状态确认；
本 tick 中制导设定值仍先于
末制导 `Start` 下发，飞控上报的 `ready=true/state=NotStarted` 与当前配置信号共同构成完整交班条件，正式交班进入末制导时停止 `updateGimbal`。
随包及缺省 `terminal_guidance.enter_on_handover=true` 时，工具采集交班、`Start`、`Striking` 及清理日志；若设为 `false` 并重启，则核对交班被配置阻止的提示和持续中制导。
正常阶段通过后再按提示暂停该目标更新，验证超时失败及清理上报。报告位于
`logs/fleet/<run_id>/midcourse-report.json`。

`WaitTarget` 在 Midcourse 前等待本次任务首帧，并要求最新帧未超过目标更新阈值；零帧或只有陈旧数据时
不得创建中制导会话。进入 Midcourse 后，每帧被本次任务接受的目标更新都会重新开始计时，严格超过阈值后在下一次 BT tick 失败。
重复、乱序和其他目标的数据既不计入本次 N 帧，也不刷新计时。超时失败后数据恢复不会恢复旧任务。
`midcourse.init_timeout_ms` 的历史收集上限和算法 `target_invalid_grace_s` 的预测宽限期各自生效，
目标更新超时可以提前结束初始化等待；Arm／Takeoff 阶段不受此超时限制。

真实末制导算法不可用时，在 `192.168.1.56` 的 PX4 SITL 控制台启动 `dyt_tg_sim` 完成联调：

```bash
dyt_tg_sim start -m striking
dyt_tg_sim start -m failed
dyt_tg_sim start -m start_timeout
dyt_tg_sim start -m status_timeout
```

模拟模块使用正式 uORB 和 MAVLink 接口，不在机载侧伪造状态。四种场景分别验证持续打击、飞控打击失败、
启动确认超时和运行状态更新超时；模拟模块只进入 SITL 构建，不在实机启动配置中运行。

## 测试

构建检查、自动化脚本、硬件环境和人工验收步骤见 [`docs/TESTING.md`](docs/TESTING.md)。
