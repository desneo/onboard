# plane

`plane` 是面向 PX4 飞控的 C++17 机载飞行控制与反无人机自主制导协同程序，运行于 Ubuntu 22.04（支持 `x86_64` 与 `ARM64`，首要硬件平台为 RK3588）。程序在单进程内集成飞控遥测与指令控制（MAVSDK）、吊舱/导引头控制与原始状态帧转发、行为树任务仲裁、两阶段中末制导交班编排与并行的端到端（`E2e`）`60 Hz` 闭环制导，以及基于 Zenoh 的地面站与机间通信。

## 文档导航

> （以下相对路径基于源码仓库；独立运行包部署请直接参考本文运行与配置章节）

| 文档 | 职责范围 |
| --- | --- |
| [`docs/SPEC.md`](docs/SPEC.md) | 产品需求、系统边界、机群配置校验、任务与控制目标行为 |
| [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) | 模块架构、工程目录、生命周期与并发、编码日志与依赖交付规范 |
| [`docs/TESTING.md`](docs/TESTING.md) | 测试环境、自动化脚本、多机 SITL 仿真与板端联调验收标准 |
| [`docs/POD_PROTOCOLS.md`](docs/POD_PROTOCOLS.md) | 吊舱/导引头厂商协议来源、指令映射与仿真支持边界 |
| [`../common/docs/groundstation-onboard-flow.md`](../common/docs/groundstation-onboard-flow.md) | 地面站与机载跨端业务触发条件、报文格式与回执契约 |
| [`../common/docs/onboard-px4-terminal-guidance.md`](../common/docs/onboard-px4-terminal-guidance.md) | 机载与 PX4 末制导 uORB、MAVLink `TUNNEL` 负载与状态机 |

## 目录概览

```text
src/                  机载主程序与业务模块源码
config/plane.ini      主运行配置
config/profiles/      机群部署预置（按本机 IPv4 匹配飞机身份与链路）
config/zenoh.json5    Zenoh 传输层原生配置
scripts/              独立运行包启停与 systemd 自启安装脚本
tools/                运行包组装脚本、fleetctl 集群工具与 gcs_sim 联调工具
tests/                单元测试与测试环境清单（tests/fleet.ini）
cmake/                CMake 离线第三方库与算法库依赖定位
docs/                 需求规格、架构规范、测试方法与吊舱协议文档
```

详细工程目录与模块职责见 [`docs/ARCHITECTURE.md#4-工程目录`](docs/ARCHITECTURE.md#4-工程目录)。

## 外部依赖

项目全部使用本地离线依赖，构建过程不会在线下载；依赖缺失时请按以下相对工程根目录的默认路径补充，或通过对应 CMake 缓存变量指定路径：

- 公共数据模型与算法门面头文件：`../common/common_include`（CMake 变量 `PLANE_COMMON_INCLUDE_DIR`）
- 公共导引头硬件参数目录：`../common/config/seekers`（CMake 变量 `PLANE_COMMON_SEEKERS_DIR`，构建打包时自动复制全部 `*.ini` 至 `output/plane/config/seekers/`）
- 中制导算法动态库：`../algorithm/midcourse_alg/build/libmidcourse_alg.so`（CMake 变量 `PLANE_MIDCOURSE_ALG_LIBRARY`，可提供预编译产物或从同级 `../algorithm/midcourse_alg` 仓库交叉构建）
- 中制导算法与平台共享配置：`../algorithm/midcourse_alg/config/midcourse_algorithm.ini`（CMake 变量 `PLANE_MIDCOURSE_ALG_CONFIG`）
- 机载末制导算法动态库与分档共享配置目录：`../algorithm/terminal_alg/build/libterminal_alg.so` 与 `../algorithm/terminal_alg/config`（CMake 变量 `PLANE_TERMINAL_ALG_LIBRARY`、`PLANE_TERMINAL_ALG_CONFIG_DIR`，打包分发 `terminal_strapdown.ini` 与 `terminal_two_axis_gimbal.ini` 至 `output/plane/lib/`）
- 端到端反无算法动态库：`../algorithm/e2e_alg/build/libe2e_alg.so`（CMake 变量 `PLANE_E2E_ALG_LIBRARY`，可提供预编译产物或从同级 `../algorithm/e2e_alg` 仓库交叉构建）
- 端到端反无算法配置与模型目录：`../algorithm/e2e_alg/config` 与 `../algorithm/e2e_alg/models`（CMake 变量 `PLANE_E2E_ALG_CONFIG_DIR`、`PLANE_E2E_ALG_MODELS_DIR`，构建打包时自动分发至 `output/plane/config/e2e/{config,models}/`）
- 预编译第三方库根目录：`../../../3rdparty/common`（CMake 变量 `PLANE_3RDPARTY_DIR`，按目标架构自动匹配 `arm64/ubuntu22.04` 或 `x64/ubuntu22.04`，包含 MAVSDK、Zenoh `zenohc`/`zenohcxx`、BehaviorTree.CPP、Standalone Asio、eventpp、GeographicLib、spdlog、fmt、nlohmann-json、magic_enum）

通过 `PLANE_MIDCOURSE_ALG_LIBRARY` 或 `PLANE_MIDCOURSE_ALG_CONFIG` 覆盖路径时，打包脚本会同步收集指定路径下的算法动态库与配置文件。算法库与机载程序须使用同一版本的 `common_include/algorithm/midcourse_alg.h`，公共接口变更后须先重新构建算法库。SONAME 分发与依赖链接红线见 [`docs/ARCHITECTURE.md#72-依赖规范`](docs/ARCHITECTURE.md#72-依赖规范)。

## 构建与打包

```bash
# 1. 前置交叉构建中制导算法动态库（ARM64；若已提供匹配的预编译 .so 可跳过）
cmake -S ../algorithm/midcourse_alg -B ../algorithm/midcourse_alg/build \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_TOOLCHAIN_FILE=../algorithm/midcourse_alg/cmake/toolchains/aarch64-linux-gnu.cmake \
  -DMIDCOURSE_BUILD_PYTHON=OFF
cmake --build ../algorithm/midcourse_alg/build -j8

# 2. 前置交叉构建机载末制导算法动态库（ARM64；若已提供匹配的预编译 .so 可跳过）
cmake -S ../algorithm/terminal_alg -B ../algorithm/terminal_alg/build \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_TOOLCHAIN_FILE="$(realpath ../algorithm/terminal_alg/cmake/toolchains/aarch64-linux-gnu.cmake)" \
  -DTERMINAL_COMMON_INCLUDE="$(realpath ../common/common_include)" \
  -DTERMINAL_BUILD_PYTHON=OFF \
  -DBUILD_TESTING=OFF
cmake --build ../algorithm/terminal_alg/build -j8

# 3. 前置交叉构建端到端反无算法动态库（ARM64；若已提供匹配的预编译 .so 可跳过）
cmake -S ../algorithm/e2e_alg -B ../algorithm/e2e_alg/build \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_TOOLCHAIN_FILE=../algorithm/e2e_alg/cmake/toolchains/aarch64-linux-gnu.cmake \
  -DE2E_ALG_BUILD_PYTHON=OFF
cmake --build ../algorithm/e2e_alg/build --target e2e_alg -j8

# 4. 交叉构建机载程序并自动组装 output/plane/ 独立运行包（ARM64）
cmake -S . -B /tmp/onboard_build -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_CXX_COMPILER=/usr/bin/aarch64-linux-gnu-g++
cmake --build /tmp/onboard_build -j8

# 对已有构建目录手动重新组装独立运行包
./tools/package.sh
```

构建完成后自动生成可整体拷贝分发的 ARM64 独立运行目录 `output/plane/`（主程序 `RPATH` 设为 `$ORIGIN/lib`），包内组成如下：

- 根目录：`plane` 主程序、`README.md`、`runplane.sh`、`stopplane.sh`、`install-plane-service.sh`
- `config/`：`plane.ini`、`zenoh.json5`、`profiles/*.ini`、`seekers/*.ini`、`e2e/{config,models}/*`
- `lib/`：`libmidcourse_alg.so`、`libterminal_alg.so`、`libe2e_alg.so*`（按实际 SONAME 分发，含 `libe2e_alg.so` 链接）、`midcourse_algorithm.ini`、`terminal_strapdown.ini`、`terminal_two_axis_gimbal.ini` 以及 `/lib`、`/usr/lib` 之外的项目与第三方运行动态库（系统基础运行库由目标板 Ubuntu 22.04 提供）

## 运行与停止

### 部署独立运行目录

将 `output/plane/` 完整同步到目标机（例如 `/home/firefly/plane`）后，可在目录根部校验架构与动态库完整性：

```bash
cd /home/firefly/plane
uname -m
test -x plane && test -f config/plane.ini && test -d lib
! ldd ./plane | grep 'not found'
./plane --deps-check
```

每次部署均以本次完整运行包为唯一来源：部署前在包内 `config/plane.ini` 设置非空的包内相对路径 `[deployment].profile`；同步时全量覆盖程序、`lib/`、脚本与 `config/` 并清理包外遗留部署文件，仅保护运行目录下的 `logs/`（保留历史日志与 `logs/core/`），不读取、合并或继承板端旧配置（整目录回退备份独立存放）。交付与同步细则见 [`docs/ARCHITECTURE.md#8-验证与交付`](docs/ARCHITECTURE.md#8-验证与交付)。

- **板卡网卡与真实导引头网段准备（自动部署前必查）**：TCP/UDP 吊舱强制绑定 `pod_local_ip`。使用 `real_test.ini` 连接 `192.168.8.2` 真实导引头时（例如 `uav1` 绑定 `192.168.8.120`、`uav4` 绑定 `192.168.8.123`），必须先确认目标板卡 `eth0` 已持久化配置对应 `192.168.8.x/24` 辅助 IPv4 地址（否则 `TcpPodTransport` 绑定本地地址会失败）；未配置时通过 NetworkManager 持久化添加并激活（以 `uav4` 的 `192.168.8.123/24` 为例，保留既有 `192.168.1.x` 地址）：

```bash
# 查看当前活动以太网连接名与地址
nmcli -t -f NAME,DEVICE con show --active
ip -br addr show dev eth0

# 持久化追加导引头网段辅助 IP（请将连接名替换为实际值）
sudo nmcli con mod "Wired connection 1" +ipv4.addresses 192.168.8.123/24
sudo nmcli con up "Wired connection 1"
```

### 安装开机自启服务

在 Ubuntu 22.04 板卡的独立运行目录中先停止已有手动进程，再安装 `plane.service`：

```bash
cd /home/firefly/plane
./stopplane.sh
sudo ./install-plane-service.sh install
systemctl status plane.service
tail -F logs/plane.log
```

- **运行账号与权限检查**：安装与卸载均须通过 `sudo` 执行。服务默认以调用 `sudo` 的非 root 部署账号运行，直接以 `root` 执行时取当前运行目录属主账号；若最终账号 `UID=0` 则拒绝安装，并校验该账号对运行目录、`plane`、`config/plane.ini` 及 `logs/core`（自动设为 `0700`）的访问权限。
- **时区与飞控 GPS 校时（`chrony`）**：安装脚本自动执行 `timedatectl set-timezone Asia/Shanghai`（UTC+8 北京时间），设置失败时提示修复命令并继续安装，卸载服务不恢复时区；`runplane.sh` 每次启动时均检查当前时区是否为 `Asia/Shanghai`，不符时输出警告与 `sudo timedatectl set-timezone Asia/Shanghai` 修复提示，但不阻断程序启动。`runplane.sh` 统一维护 `plane_chrony_configure` / `plane_chrony_restore`（单一事实来源，供 `install-plane-service.sh` 与 `tools/fleetctl.py` 实机部署共用）：若板卡已安装 `chrony`（`tests/fleet.ini` 自动补装 `chrony`，SITL 部署保留原 NTP 不覆写），配置纯本机飞控 GPS `SOCK` refclock（`/run/chrony/plane-gps.sock`，显式 `include` 禁用外部 NTP，`poll 1 filter 10`、`makestep 0.5 3` 与 `rtcsync`）、有界等待授予部署账号组写权限并在 `plane.service` 中加入 `Wants/After=chrony.service`；安装失败回滚或 `uninstall` 自动恢复原 `chrony.conf` 备份并清理受管配置。
- **启动延迟、故障重启与限流**：开机自启时等待系统运行满 `10` 秒后再以 `./plane --no-console` 启动主程序（异常恢复重启无需重复等待开机延迟）。进程异常退出后等待 `5` 秒自动重启；`60` 秒内最多启动 `5` 次，超限后进入 `failed` 状态，排障后依次执行 `sudo systemctl reset-failed plane.service` 与 `./runplane.sh --service` 恢复。
- **服务启停与日志查看**：使用 `./runplane.sh --service [plane_dir]` 启动后台服务，`./stopplane.sh` 停止服务（服务优雅停机超时 `10` 秒，主动停止会取消已排队的自动重启并保留下次开机自启）。应用日志写入 `logs/plane.log`，脚本与第三方库标准输出/错误通过 `sudo journalctl -u plane.service -f` 查看。
- **Core 转储路由与服务卸载**：安装脚本通过 `/etc/sysctl.d/99-zz-plane-core.conf` 设置全局 `kernel.core_pattern`（总字节数须 `≤127`），将崩溃转储直接写入 `<运行目录>/logs/core/core.<进程名>.<PID>.<Unix 时间戳>`（板卡上具备该目录写权限的其他进程共用该路由，文件长期保留由运维清理）；若系统已配置 `|` 管道处理器、已被外部篡改或存在 `/etc/sysctl.conf` 及更高优先级 `sysctl.d` 覆盖冲突，安装脚本报错退出。升级服务前先执行 `./stopplane.sh`，同步新包后重新运行 `sudo ./install-plane-service.sh install`。执行 `sudo ./install-plane-service.sh uninstall` 停止并卸载服务，移除受管的 core 规则并在当前路由未被外部修改时恢复原值，同时完整保留 `config/`、`logs/` 与历史 `logs/core/` 文件。

### 手动运行与源码树运行

服务正在运行或等待重启时，先执行 `./stopplane.sh`，再按需在前台或无人值守后台启动：

```bash
# 终端前台运行（日志同时输出到终端和 logs/plane.log，Ctrl+C 退出）
./runplane.sh

# 无人值守后台运行
mkdir -p logs
nohup ./runplane.sh >logs/plane.stdout.log 2>&1 &
pgrep -a -x plane

# 停止运行（手动模式可指定优雅停机等待秒数，默认 10 秒）
./stopplane.sh 10
```

- **权限补齐与防重入**：`runplane.sh` 启动前自动为 `plane` 和 `stopplane.sh` 补齐执行权限（上传丢失 `runplane.sh` 自身权限时可用 `bash ./runplane.sh` 启动），并通过 `logs/.plane.lock` 文件锁与进程检查防止同一节点并发启动。`stopplane.sh [超时秒数]` 先发送 `SIGINT` 等待优雅退出，超时后依次发送 `SIGTERM` 和 `SIGKILL`。
- **日志轮转、刷新与热加载**：主日志写入 `logs/plane.log`（重启追加），单文件达到 `50 MB` 后按 `plane.1.log`～`plane.5.log` 轮转（最多保留 5 份历史文件）。运行中修改并保存 `config/plane.ini` 的 `[logging].level` 后自动热加载（文件与前台终端同步生效，非法值保留原级别；其余配置须重启生效）。普通日志按 `[logging].flush_interval_ms` 周期刷新，`[warn]`、`[error]` 及任务/指令/自检结束摘要立即刷新。后台重定向的 `logs/plane.stdout.log` 记录标准输出与错误（含脚本和第三方库输出），每次后台启动时覆盖且不参与轮转。
- **源码树与二进制直接运行**：源码树下可执行 `./scripts/runplane.sh [plane_dir]`（未传目录时默认进入 `output/plane`）与 `./scripts/stopplane.sh [超时秒数]`。直接运行二进制时须位于独立运行目录（`cd output/plane && ./plane`）：`plane` 固定从当前工作目录读取 `config/plane.ini`，默认通过 `$ORIGIN/lib`（或环境变量 `LD_LIBRARY_PATH`）解析动态库，支持 `--no-console`（关闭控制台日志）与 `--deps-check`（运行库依赖检查）。

运行日志格式、小数位与限频规范见 [`docs/ARCHITECTURE.md#71-基本规范`](docs/ARCHITECTURE.md#71-基本规范)，反无任务状态机见 [`docs/SPEC.md#5-反无人机任务`](docs/SPEC.md#5-反无人机任务)。

## 配置说明

### 主配置（`config/plane.ini`）

> 当前随包生效配置值以 [`config/plane.ini`](config/plane.ini) 为唯一事实来源，下表仅记录必填约束、代码缺省值与配置语义。

| 配置项 | 必填 / 代码默认值 | 说明 |
| --- | --- | --- |
| `deployment.profile` | 必填（非空相对路径） | 机群部署预置 INI 路径，缺失、留空或不可读时启动失败 |
| `deployment.seeker_config_dir` | 两轴必填 / 默认空 | 两轴导引头参数目录，自动加载 `<dir>/<pod_model>.ini`；捷联型号不读取 |
| `system.safe_height_m` | `0.0` | 未指定起飞高度时的安全高度（m），运行期可由 `SystemParam` 更新 |
| `system.log_dir` | `logs` | 运行日志与 `core/` 转储子目录的根目录 |
| `system.state_report_period_ms` | `1000` | 本机 `VehicleState` 状态周期广播间隔（ms） |
| `logging.level` | `info` | 全局日志级别（`trace`/`debug`/`info`/`warn`/`error`/`critical`/`off`），**唯一支持运行期热加载** |
| `logging.flush_interval_ms` | `1000` | 普通日志批量刷新周期（ms，正整数）；警告、错误与结束摘要立即刷新 |
| `communication.zenoh_config_file` | 默认空（用库默认） | Zenoh 原生配置文件路径；留空时使用 Zenoh 库默认参数 |
| `communication.debug_log` | `false` | 是否记录每条 Zenoh 消息发送的目标端点 |
| `communication.ack_timeout_ms` | `500` | 可靠消息等待 `Ack` 的单次超时（ms） |
| `communication.ack_max_retries` | `3` | 可靠消息未收到 `Ack` 时的最大重发次数 |
| `communication.rx_queue_max` | `1024` | 通信接收队列容量上限，满时丢弃最旧消息 |
| `camera.pod_state_report_hz` | 必填（正整数） | `PodState` 与中制导阶段 `MidcourseState` 的上报频率（Hz） |
| `flight_control.heartbeat_timeout_ms` | `5000` | 飞控 MAVSDK 心跳超时（ms） |
| `flight_control.telemetry_rate_hz` | `30` | 飞控核心运动遥测（`position`、`velocity_ned`、`attitude_euler`）基础请求频率（Hz，正整数） |
| `flight_control.high_rate_attitude_hz` | `100` | 高响应机载制导分支（`e2e`、`midcourse_e2e`、`midcourse_onboard_terminal`）建连时的 `ATTITUDE` 遥测请求频率（Hz，正整数；实际取 `max(telemetry_rate_hz, high_rate_attitude_hz)`，重启生效） |
| `flight_control.route_speed_m_s` | `5.0` | 航点、航线及航线开始前临时高度调整的飞行速度（m/s） |
| `flight_control.smooth_hover_enter_xy_speed_m_s` | `8.0` | 退出 `Offboard` 触发受控缓减速的水平速度进入阈值（m/s，有限正数） |
| `flight_control.smooth_hover_enter_z_speed_m_s` | `2.5` | 退出 `Offboard` 触发受控缓减速的垂向速度进入阈值（m/s，有限正数） |
| `flight_control.smooth_hover_enter_tilt_deg` | `18.0` | 退出 `Offboard` 触发受控缓减速的姿态倾角进入阈值（deg，`(0, 90)`） |
| `flight_control.smooth_hover_exit_xy_speed_m_s` | `5.0` | 缓减速达标切 `Hold` 的水平速度退出阈值（m/s，须 `< enter_xy`） |
| `flight_control.smooth_hover_exit_z_speed_m_s` | `1.0` | 缓减速达标切 `Hold` 的垂向速度退出阈值（m/s，须 `< enter_z`） |
| `flight_control.smooth_hover_exit_tilt_deg` | `12.0` | 缓减速达标切 `Hold` 的姿态倾角退出阈值（deg，须 `< enter_tilt`） |
| `flight_control.smooth_hover_settle_ms` | `100` | 缓减速满足退出阈值后的连续稳定去抖时长（ms，非负整数） |
| `flight_control.smooth_hover_decel_xy_m_s2` | `5.5` | 高速受控缓减速的水平最大减速度（m/s²，有限正数） |
| `flight_control.smooth_hover_decel_descent_m_s2` | `4.0` | 高速受控缓减速的下降/俯冲刹车最大减速度（m/s²，有限正数；NED `vd > 0` 时向上加推力拉起兜底防拍地） |
| `flight_control.smooth_hover_decel_climb_m_s2` | `2.0` | 高速受控缓减速的爬升刹车最大减速度（m/s²，有限正数；NED `vd < 0` 时向下温和收油门保姿态稳定） |
| `flight_control.smooth_hover_max_duration_ms` | `10000` | 高速受控缓减速最长保护时长（ms，正整数），超时告警并切 `Hold` |
| `flight_control.rc_smooth_takeover_enabled` | `false` | 是否启用遥控器通道安全平滑接管（`true` 或 `false`，默认关闭，重启生效）；启用时建连按 `20 Hz` 请求 `RC_CHANNELS` 并记录开关切换调试日志 |
| `flight_control.rc_smooth_takeover_channel` | `7` | 遥控器安全平滑接管 MAVLink `RC_CHANNELS` 通道号（`1`～`18`，复用飞手三段式通道 `7` 打击开关） |
| `flight_control.rc_smooth_takeover_high_us` | `1700` | 遥控器平滑接管通道逻辑 `1` 判定下限（μs，`[800, 2200]`） |
| `flight_control.rc_smooth_takeover_low_us` | `1300` | 遥控器平滑接管通道逻辑 `0` 判定上限（μs，`[800, 2200]`，须 `< high_us`） |
| `flight_control.rc_smooth_takeover_debounce_ms` | `60` | 遥控器平滑接管通道状态跃迁去抖稳定时长（ms，非负整数） |
| `flight_control.gps_time_sync_enabled` | `true` | 是否启用实机飞控 GPS 时间同步至板卡 `chrony`（`true` 或 `false`，SITL 仿真强制禁用，仅地面上锁空闲态投递，重启生效） |
| `flight_control.gps_time_sync_sock_path` | `/run/chrony/plane-gps.sock` | `chronyd` 监听的 `SOCK` refclock 绝对路径（长度须 `< 108` 字节） |
| `flight_control.gps_time_sync_rate_hz` | `5` | 实机飞控 `SYSTEM_TIME` 校时流请求频率（Hz，`1`～`10` 整数；配套 `GPS_RAW_INT` 按 `1 Hz` 校验 3D Fix） |
| `behavior_tree.tree_update_rate_hz` | 必填（正整数） | 行为树刷新频率（Hz），同时决定中制导调用周期 `update_dt_s = 1 / tree_update_rate_hz` |
| `behavior_tree.node_timeout_ms` | `600000` | 普通行为树节点统一超时（ms，含起飞与航线前调高；正式 `Route` 等待飞控任务完成） |
| `behavior_tree.mission_start_timeout_ms` | `3000` | 下发 `StartMission` 后等待飞控实际进入 `Mission` 模式的确认超时（ms，正整数） |
| `behavior_tree.height_adjust_tolerance_m` | `1.0` | 航线开始前相对高度调整的到达容差（m） |
| `safety.alert_voltage_threshold_v` | `21.0` | 实机电池低电压告警阈值（V；命中 SITL 端口时自动禁用） |
| `geofence.enabled` | `true` | 是否启用机载地理围栏安全限制（`true` 或 `false`，重启生效） |
| `geofence.max_height_m` | `250.0` | 相对起飞点高度上限（m，有限正数，重启生效）；超限时中止受限任务/指令切 `Hold` 并放行返回安全空域的控制 |
| `anti-uav.guidance_mode` | `midcourse_px4_terminal` | 反无任务制导分支（支持 `midcourse_px4_terminal`、`midcourse_e2e`、`midcourse_onboard_terminal` 或 `e2e`，重启生效） |
| `midcourse.target_history_size` | 必填（`5`～`30`） | 单航迹缓存帧数及两阶段 `AntiUav` 中制导初始化所需的严格递增有效雷达帧数 |
| `midcourse.init_timeout_ms` | `30000` | 进入中制导节点后等待集齐 `target_history_size` 帧雷达历史的超时（ms） |
| `midcourse.target_timeout_ms` | 必填（正整数） | `WaitTarget` 首帧门控及中制导阶段当前目标连续无有效更新的失败超时（ms） |
| `midcourse.handover_signal` | `handover_ready` | 触发导引头自动锁定、交接提示及交班判定的算法信号（`handover_ready` 迎头或 `following` 尾追） |
| `midcourse.reattack_following_on_failure` | `false` | 首轮迎头（`handover_ready`）交班进入末制导后发生可重攻打击失败时，是否自动切回中制导并以 `following` 执行二次尾追（最多 1 次） |
| `midcourse.enter_on_handover` | `true` | 满足完整交班条件后是否进入末制导（适用于所有含中制导的两阶段分支：`true` 交班；`false` 仅提示并继续中制导） |
| `midcourse.algorithm_config_file` | `lib/midcourse_algorithm.ini` | 中制导算法与平台共享 INI 路径（显式配置时启动期校验非空且含 `[midcourse_algorithm]` 节） |
| `px4_terminal.status_validity_ms` | `200` | 交班前飞控末制导状态允许的最大接收间隔（ms，正整数） |
| `px4_terminal.start_timeout_ms` | `200` | 首次下发 `Start` 后等待飞控进入 `Striking` 的确认超时（ms，正整数） |
| `px4_terminal.status_timeout_ms` | `1000` | `Striking` 期间允许的最大状态接收间隔（ms，正整数） |
| `px4_terminal.stop_timeout_ms` | `4000` | 退出清理时重发 `3` 次 `Stop` 后等待飞控复位至 `NotStarted` 的最大等待时间（ms，正整数；覆盖飞控 `3 s` 内部平滑，清理前已为 `NotStarted` 走 `200 ms` 短窗口） |
| `onboard_terminal.config_dir` | `lib` | 机载末制导算法（`libterminal_alg.so`）分档 INI 目录，按本机 `pod_model` 自动选取 `terminal_strapdown.ini` 或 `terminal_two_axis_gimbal.ini` |
| `onboard_terminal.control_rate_hz` | `50` | 机载末制导独立控制循环频率（Hz，范围 `1`～`500`） |
| `onboard_terminal.timeout_ms` | `60000` | `midcourse_onboard_terminal` 模式进入 `OnboardTerminal` 后的最长允许运行时间（ms，正整数），超时切回 `Hold` 并判任务失败 |
| `e2e.config_file` | `config/e2e/config/e2e.ini` | 端到端制导算法唯一顶层装配 INI 路径（`guidance_mode` 为 `e2e` 或 `midcourse_e2e`，或显式配置时启动期校验可读且包含 `[e2e]` 节） |
| `e2e.auto_track_distance_m` | `200.0` | 靶机与本机水平大地线距离小于该阈值（m，有限正数）时开启导引头自动跟踪（`AutoLockTarget`） |
| `e2e.timeout_ms` | `300000` | 全程 `e2e` 模式进入 `E2e` 后的最长允许运行时间（ms，正整数），超时切回 `Hold` 并判任务失败 |
| `e2e.terminal_timeout_ms` | `60000` | `midcourse_e2e` 模式进入 `E2e` 末端冲刺节点后的最长允许运行时间（ms，正整数），超时切回 `Hold` 并判任务失败 |
| `e2e.optical_loss_timeout_ms` | `2000` | `midcourse_e2e` 模式进入 `E2e` 末端节点后导引头连续丢失目标的最大允许时长（ms，正整数），超时立即结束任务并切回 `Hold` 悬停 |
| `e2e.warmup_duration_ms` | `2000` | `E2e` 切入 `Active` 闭环追击前的 `Warmup` 悬停预热时长（ms，正整数） |
| `e2e.v_max_m_s` | `40.0` | `E2e` 闭环追击最大速度上限（m/s，合法范围 `18.0`～`65.0`） |
| `e2e.gaze_assist_enable` | `true` | 两轴吊舱是否启用 `E2e` 凝视辅助指向（光学锁定期间暂停让权，失锁确认后自动恢复重捕） |
| `e2e.caged_pitch_deg` | `-52.0` | 两轴吊舱 `E2e` `Warmup` 阶段待命固定俯仰角（deg，合法范围 `-90.0`～`90.0`） |

### 机群部署预置（`config/profiles/*.ini`）

| 节 / 字段 | 约束与默认值 | 说明 |
| --- | --- | --- |
| `[groundstation].ip` | 可选（逗号分隔单播 IPv4） | 地面站 Zenoh 地址列表（互不重复且不得与 `board_ip` 重复，`[groundstation]` 节不接受其他键）；非空时按配置顺序主动连接各 `tcp/<ip>:7447`，地面站监听 `tcp/0.0.0.0:7447` |
| `[<plane_id>].board_ip` | 必填（文件内唯一） | 板卡非回环网卡 IPv4，用于匹配 `plane_id`、监听 `tcp/<board_ip>:7447` 并按 IPv4 升序与其他飞机互连 |
| `[<plane_id>].fc_url` | 必填 | 飞控链路地址，支持 `udp://`、`udpin://`、`udpout://<host>:<port>` 或 `serial:///绝对路径:<波特率>` |
| `[<plane_id>].pod_local_ip` | TCP/UDP 吊舱必填 | 吊舱 socket 绑定的板卡本地单播源 IPv4（需由系统网络预先配置在对应网口；串口吊舱免填） |
| `[<plane_id>].pod_model` | 可选（默认空） | 吊舱型号标识（`aisheng-d75`、`aisheng-d65`、`jielian_a2416a`、`zhongke_d80`、`two_axis`） |
| `[<plane_id>].pod_control_url` | 可选（默认空） | 吊舱控制与遥测地址，支持 `tcp://<host>:<port>`、`udp://<host>:<port>` 或 `serial:///绝对路径:<波特率>` |
| `[<plane_id>].pod_video_url` | 可选（默认空） | 吊舱 RTSP 视频流地址，随 `AgentInfo.videoUrl` 对外发布 |
| `[<plane_id>].pod_status_forward_enabled` | 可选（默认 `false`） | 是否转发驱动校验通过的导引头原始状态帧（仅接受 `true` 或 `false`） |
| `[<plane_id>].pod_status_forward_url` | 启用转发时必填 | 状态帧转发端点，支持 `udp://<单播IPv4>:<端口>` 或 `serial:///绝对路径:<波特率>`（拥塞时丢旧帧重试） |

随包提供 7 份机群预置（除 `real_swarm.ini` 的 `board_ip` 为 `192.168.1.101`～`192.168.1.104` 外，其余预置 `uav1`～`uav4` 的 `board_ip` 统一为 `192.168.1.100`～`192.168.1.103`，SITL 预置 `pod_local_ip` 为 `192.168.1.120`～`192.168.1.123`，SITL 视频流统一使用端口 `8554` 并按 `_{1..4}` 区分各机）：

| 随包预置文件 | 地面站 IP | 飞控链路（`uav1`～`uav4`） | 吊舱型号与控制/视频端点 | 原始状态帧转发 |
| --- | --- | --- | --- | --- |
| `sitl_aisheng-d75.ini` | `192.168.1.40, 192.168.1.41` | `udpout://192.168.1.56:14580~14583` | 艾晟 D75（`aisheng-d75`，安装直径 `75 mm`），`tcp://...:8001~8004`，RTSP `:8554/aisheng_d75_1~4` | 开启（`104` 字节帧 → `udp://192.168.1.56:9000~9003`） |
| `sitl_aisheng-d65.ini` | `192.168.1.40, 192.168.1.41` | `udpout://192.168.1.56:14580~14583` | 艾晟 D65（`aisheng-d65`，`ASD-2-065-DD0`），`tcp://...:8001~8004`，RTSP `:8554/aisheng_d65_1~4` | 开启（`104` 字节帧 → `udp://192.168.1.56:9000~9003`） |
| `sitl_jielian_a2416a.ini` | `192.168.1.40, 192.168.1.41` | `udpout://192.168.1.56:14580~14583` | 捷联固定光轴（`jielian_a2416a`），`tcp://...:8001~8004`，RTSP `:8554/jielian_a2416a_1~4` | 开启（`104` 字节帧 → `udp://192.168.1.56:9000~9003`） |
| `sitl_zhongke_d80.ini` | `192.168.1.40, 192.168.1.41` | `udpout://192.168.1.56:14580~14583` | 中科两轴（`zhongke_d80`），`udp://...:8880~8883`，RTSP `:8554/zhongke_d80_1~4` | 开启（`32` 字节帧 → `udp://192.168.1.56:9000~9003`） |
| `sitl_two_axis.ini` | `192.168.1.40, 192.168.1.41` | `udpout://192.168.1.56:14580~14583` | 通用两轴（`two_axis`），`udp://...:8770~8773`，RTSP `:8554/two_axis_pod_1~4` | 关闭（`false`） |
| `real_test.ini` | `192.168.1.200, 192.168.1.220` | `uav3` 为 `serial:///dev/ttyS1:115200`，其余为 `serial:///dev/ttyS7:115200` | `uav1` 艾晟 D75（`aisheng-d75`，`192.168.8.120` → `tcp://192.168.8.2:8001`）；`uav3` 艾晟 D65（`aisheng-d65`，`192.168.8.122` → `tcp://192.168.8.2:8001`）；`uav4` 捷联（`jielian_a2416a`，`192.168.8.123` → `tcp://192.168.8.2:8001`），RTSP `:554/H264Stream` | 关闭（`false`） |
| `real_swarm.ini` | `192.168.1.200, 192.168.1.220` | `serial:///dev/ttyS1:230400` | 4 机 RK3576 均配艾晟 D65（`aisheng-d65`，`192.168.8.101~104` → `tcp://192.168.8.21~24:8001`，RTSP `rtsp://192.168.8.21~24:554/H264Stream`） | 关闭（`false`） |

### 导引头静态硬件参数（真源 `../common/config/seekers/*.ini`，随包 `config/seekers/<pod_model>.ini`）

两轴平台式型号（`aisheng-d75`、`aisheng-d65`、`zhongke_d80`）在 `[seeker]` 节维护全部 9 项必填参数，供中制导算法 `initSeekerFromIni` 与机载两轴吊舱驱动共同读取；四款型号均在 `[optics]` 节维护全视场角参数（`aisheng-d75` 与 `aisheng-d65` 广角 `38.0°×22.0°` / 长焦 `12.7°×7.0°`，`zhongke_d80` `7.03°×3.95°`，`jielian_a2416a` `37.0°×21.0°`）。捷联 `jielian_a2416a` 为固定光轴（`[seeker]` 节留空），并在 `[mount]` 节通过 `mount_pitch_deg` 维护相对机体 FLU 坐标系的安装俯仰角（范围 `[0, 90]` 度，`0°` 水平朝前 `+X`，`90°` 竖直朝上 `+Z`），供 `e2e_alg` 与 `fleetctl` 联动 SITL 启动保持一致。

| `[seeker]` 参数 | `aisheng-d75.ini` | `aisheng-d65.ini` | `zhongke_d80.ini` | 说明 |
| --- | --- | --- | --- | --- |
| `mount_yaw_deg` | `0.0` | `0.0` | `0.0` | 零位相对机体的安装方位角（deg） |
| `mount_pitch_deg` | `90.0` | `90.0` | `90.0` | 零位相对机体的安装俯仰角（deg；模型零位光轴朝 FLU `+Z`，对应算法 FRD 向上 `90°`） |
| `az_min_deg` | `-60.0` | `-110.0` | `-90.0` | 方位机械角下限（deg） |
| `az_max_deg` | `60.0` | `110.0` | `90.0` | 方位机械角上限（deg） |
| `el_min_deg` | `-80.0` | `-85.0` | `-90.0` | 俯仰机械角下限（deg） |
| `el_max_deg` | `30.0` | `25.0` | `30.0` | 俯仰机械角上限（deg） |
| `az_rate_max_deg_s` | `60.0` | `60.0` | `20.0` | 方位轴最大角速度（deg/s） |
| `el_rate_max_deg_s` | `60.0` | `60.0` | `20.0` | 俯仰轴最大角速度（deg/s） |
| `state_timeout_s` | `0.1` | `0.1` | `0.1` | 吊舱状态反馈可用于算法角度控制的时效上限（s） |

### 算法配置、Zenoh 配置与排障红线

| 随包配置文件 | 关键参数与作用 |
| --- | --- |
| `lib/midcourse_algorithm.ini` | `[midcourse_algorithm]` 节集中维护平台速度/指令加速度限幅、质量与最大推力标定、`control_output_mode`（`Velocity`/`VelocityAcceleration`/`Attitude`，随包 `Velocity`）、航向抑制门限（`yaw_v_min_m_s`/`yaw_v_exit_m_s`/`yaw_deadband_deg`）、`target_invalid_grace_s`、捕获窗与交班几何、代价搜索、重规划、交班点平滑、轨迹跟踪、初始高度恢复、跟随段（含 `follow_pos_deadband_m`）、`handover_ready` 判据，以及固定为 `false` 的 `enable_internal_terminal_confirmation`（调用周期 `update_dt_s` 由机载按行为树频率传入覆盖） |
| `lib/terminal_strapdown.ini` / `lib/terminal_two_axis_gimbal.ini` | `[terminal_algorithm]` 节按导引头类型分档维护 `seeker_type`、安装角（捷联 `strapdown_mount_pitch_deg/yaw_deg`、两轴平台 `gimbal_mount_pitch_deg/yaw_deg`，朝天安装均为 `90.0`）、PNG/APN 导航比、加速度与变化率限幅、`vc_mode` 与状态机 `ready`/超时门限（由 `TerminalAlgorithm::initFromIni` 直接读取，不读取 `config/seekers/*.ini`） |
| `config/e2e/config/*.ini` | 端到端制导四维正交装配入口（`policy` × `aircraft` × `seeker` × `safety`，默认入口 `e2e.ini`，随包全量同步自 `../algorithm/e2e_alg/{config,models}`）；所选入口的 `[e2e].seeker` 须与本机部署预置 `pod_model` 一致（原生读取 `config/seekers/<model>.ini`），具体策略权重与子模块参数以算法仓为准 |
| `config/zenoh.json5` | 保留 Zenoh `peer` 模式与 gossip，关闭 UDP 组播发现（`scouting.multicast.enabled = false`），设置 `transport.unicast.open_timeout = 2000`（ms）限制单次 TCP 主动建链等待时间（失败后按默认策略重试，不改变 `station/liveliness` 链路状态与业务 `Ack` 超时） |

脱机配置与排障红线：

1. `config/plane.ini` 严禁写入未知配置节或未知配置项（含 `[midcourse_algorithm]`、`[terminal_algorithm]` 等外部算法节与未定义键名，存在即启动失败），且机载不以飞控 `MPC_*` 参数缓存覆盖算法限值。
2. `pod_model` 留空、未知或设为 `two_axis` 时无法映射算法导引头类型，禁止启动 `AntiUav` 中制导任务（仅支持 `aisheng-d75`、`aisheng-d65`、`zhongke_d80`、`jielian_a2416a`）。
3. 本机已启用非回环网卡 IPv4 无法在 `profile` 中唯一命中 `board_ip` 时程序启动即退出；`pod_local_ip` 缺失、非法或绑定失败仅禁用吊舱控制并通过日志与 `PodState` 提示，不阻断飞控和 Zenoh 启动。
4. UDP 飞控端口位于 `14580`～`14589`（或兼容段 `14280`～`14289`）时判定 `isSim=true`，自动禁用低电压告警并以 MAVSDK `GroundStation` 身份发送 GCS 心跳（串口及其他 UDP 端口为 `CompanionComputer` 实机身份）。
5. PX4 侧末制导状态上报频率由飞控参数 `DYT_TG_STAT_HZ`（默认 `20 Hz`）控制。

配置校验契约见 [`docs/SPEC.md#21-机群部署与配置校验`](docs/SPEC.md#21-机群部署与配置校验)，模块初始化与并发边界见 [`docs/ARCHITECTURE.md#6-生命周期与并发`](docs/ARCHITECTURE.md#6-生命周期与并发)，吊舱指令与遥测协议见 [`docs/POD_PROTOCOLS.md`](docs/POD_PROTOCOLS.md)。

## 常用运行与联调命令

> 以下 `tools/fleetctl.py` 自动化命令在开发宿主机源码仓库执行；ARM64 交叉构建生成的 `/tmp/onboard_build/gcs_sim` 在 ARM64 板端运行（在 `x86_64` 宿主机直连板端联调时需使用宿主机架构编译的 `gcs_sim`）。本文所有 `docs/*` 与 `../common/docs/*` 链接均基于源码仓库目录，不随独立运行包分发。

### `gcs_sim` 查询、控制与雷达入口联调

`/tmp/onboard_build/gcs_sim` 默认以 `agentId="gcs-sim"`（`agentType="GroundStation"`, `isSim=true`）运行，并默认监听 UDP `0.0.0.0:7790` 接收 `radar_tracks` 扫描报文、过滤友机后发布 `GcsTarget`（每 `5` 秒至多输出一次接收与发布统计）：

```bash
# 独立查询目标节点 AgentInfo（跳过自身存活声明与雷达监听，失败返回非零退出码）
/tmp/onboard_build/gcs_sim --connect tcp/192.168.1.100:7447 --query AgentInfo --agent-id uav1 \
  --query-timeout-ms 2000 --no-presence --no-radar-udp --listen-seconds 1

# 指定唯一地面站身份与路由收敛等待时间，顺序下发解锁、起飞与反无任务
/tmp/onboard_build/gcs_sim --connect tcp/192.168.1.100:7447 --sender-id gcs-debug --board-ip 192.168.1.41 \
  --plane-id uav1 --control-settle-ms 300 --arm --takeoff --takeoff-height 20 --anti-uav
```

关键 CLI 参数速查：

- `--plane-id <id>`：目标飞机标识（默认 `uav1`）。
- `--sender-id <id>` / `--board-ip <ip>`：地面站 `agentId`（默认 `gcs-sim`，多实例联调须唯一）及上报通信 IP。
- `--connect tcp/<host>:7447`：显式指定 Zenoh 远端连接端点（多个端点以逗号分隔）。
- `--query AgentInfo` / `--agent-id <id>` / `--query-timeout-ms <ms>`：原生查询指定节点的 `AgentInfo`（`--agent-id` 默认取 `--plane-id`，即 `uav1`；超时默认 `2000` ms；失败、类型不支持或无响应时返回非零退出码）。
- `--no-presence`：跳过自身存活标记、`AgentInfo` 上报与查询响应，适用于独立单次查询或只读观测。
- `--control-settle-ms <ms>`：建立订阅与存活标记后等待路由收敛再发送控制报文（默认 `0`，不改变重发或 `Ack` 语义）。
- `--no-radar-udp`：关闭默认的 `0.0.0.0:7790` 雷达 UDP 监听入口。
- `--task-target-history-repeat <n>`：下发 `--anti-uav` 时在 `TaskInfo.targetHistory` 中预置 `n`（`0`～`20`）帧合成目标历史。
- `--radar-cache-frames <n>` / `--radar-cache-timeout-ms <ms>`：启用雷达 UDP 并下发 `--anti-uav` 时，先本地缓存满 `n`（`1`～`20`）帧经友机过滤的 `confirmed` 航迹（开战前不转发），满帧后随 `TaskInfo.targetHistory` 原子下发并持续转发后续实时 `GcsTarget`（等待超时默认 `30000` ms）。
- `--listen-seconds <s>`：指令或任务发送后的额外监听秒数（`0` 表示持续运行）。

### 中末制导自动化验收

按 `tests/fleet.ini` 在仿真主机 `192.168.1.56` 启动 PX4 SITL 后，可通过 `fleetctl.py` 部署到 `uav1`（`192.168.1.100:/home/firefly/plane`）执行验收（报告默认输出至 `/tmp/onboard_logs/fleet/<run_id>/`，可通过全局选项 `--log-dir <路径>` 覆盖）：

```bash
# 指定目标航迹验证中制导初始化、增量更新与停止清理
python3 tools/fleetctl.py test-midcourse --count 1 --target-track-id <track_id>

# 场景 02 自动靶机 + PX4 原生末制导（strike_mode_tyfw）全链路交班与清理验收
python3 tools/fleetctl.py test-midcourse --count 1 --sitl-auto-target

# 人工发令联合验收（旁路观测 GCS 自动启用 --no-radar-udp，不接管用户雷达与发令）
python3 tools/fleetctl.py test-midcourse --count 1 --manual-task
```

完整测试场景与验收标准见 [`docs/TESTING.md`](docs/TESTING.md) 与 [`docs/TESTING.md#8-中末制导验收`](docs/TESTING.md#8-中末制导验收)，跨端报文与末制导协议见 [`../common/docs/groundstation-onboard-flow.md`](../common/docs/groundstation-onboard-flow.md) 与 [`../common/docs/onboard-px4-terminal-guidance.md`](../common/docs/onboard-px4-terminal-guidance.md)。
