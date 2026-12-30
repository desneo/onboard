---
name: tyfw_px4-usb-param-config
description: >-
  通过 USB 串口（支持 WSL2 经 Windows COM 口直连）只读排查 PX4 飞控端口占用、
  备份全量参数，并在用户确认后安全修改保存参数、重启飞控及做闭环验证。
  当用户要求根据接线图/拓扑图配置飞控参数、检查飞控串口（如 TELEM3/GPS2）是否被占用、
  或通过 USB 调试微空 H743v2 等 PX4 飞控时使用。
---

# PX4 飞控 USB 串口排查与参数配置

本技能用于安全、可复现地查询与配置通过 USB 连接的 PX4 飞控（尤其是微空 H743v2 / `MICOAIR_H743_V2`）。
核心原则：**先只读排查并向用户列出端口占用表与拟改清单，获得明确确认后再执行写入与重启，重启后必须回读全量参数 diff 与运行态证据。**

## 环境说明（WSL2 → Windows USB COM 口）

- 在 WSL2 中，USB CDC 飞控默认枚举在 Windows 侧 `COMx`（而非 `/dev/ttyACM*`）；微空 H743v2 典型硬件 ID 为 `USB\VID_1B8C&PID_0036`。
- 使用本技能自带脚本 [scripts/px4_usb_tool.ps1](./scripts/px4_usb_tool.ps1)（基于 Windows .NET `System.IO.Ports.SerialPort` 与内嵌 C# MAVLink v2，无需安装 `pymavlink`/`pyserial`/`usbipd`）。
- 从 WSL2 调用 `powershell.exe` 时：
  1. 先 `cd /mnt/c`（避免 UNC 工作目录告警或异常）；
  2. 脚本路径与输出路径用 `wslpath -w` 转换；
  3. 传 `-NoProfile -NonInteractive -ExecutionPolicy Bypass` 并重定向 `</dev/null`（防止终端卡死）。

## 标准执行流程

### 第 1 步：探测 USB 串口与占用进程（只读）

```bash
SCRIPT_WIN=$(wslpath -w .agents/skills/tyfw_px4-usb-param-config/scripts/px4_usb_tool.ps1)
cd /mnt/c && timeout 15 /mnt/c/Windows/System32/WindowsPowerShell/v1.0/powershell.exe \
  -NoProfile -NonInteractive -ExecutionPolicy Bypass \
  -File "$SCRIPT_WIN" -Mode list </dev/null
```

确认目标 `COMx` 存在且无 `QGroundControl` 等地面站进程独占该串口。

### 第 2 步：只读全量排查端口占用与备份参数

```bash
BEFORE_WIN=$(wslpath -w /tmp/px4_params_before.tsv)
cd /mnt/c && timeout 40 /mnt/c/Windows/System32/WindowsPowerShell/v1.0/powershell.exe \
  -NoProfile -NonInteractive -ExecutionPolicy Bypass \
  -File "$SCRIPT_WIN" -Mode inspect -PortName COM4 -OutFile "$BEFORE_WIN" </dev/null
```

逐项核查并整理成表格汇报用户（禁止凭经验推断）：

1. 读取实机 `/etc/init.d/rc.serial_port` 核实当前固件的逻辑端口编号与 `/dev/ttyS*` 映射；
2. 遍历 `/etc/init.d/rc.serial` 中全部串口消费参数（`*_CFG`、`*_CONFIG`），确认目标端口是否空闲或已被哪个驱动占用；
3. 核查 `dmesg`、`mavlink status`、`serial_probe status` 与实际已生效参数；
4. 向用户明确列出：
   - 端口占用检查表；
   - **拟修改的参数清单（当前值 → 目标值）**；
   - 已满足要求无需修改的参数；
   - 需确认的边界项（流控 `MAV_x_FLOW_CTRL`、协议版本 `MAV_PROTO_VER`、既有其他 MAVLink 端口是否保留）。

**严禁在用户明确确认参数清单前执行写入操作。**

### 第 3 步：写入、保存并重启飞控（用户确认后）

```bash
AFTER_WIN=$(wslpath -w /tmp/px4_params_after.tsv)
cd /mnt/c && timeout 70 /mnt/c/Windows/System32/WindowsPowerShell/v1.0/powershell.exe \
  -NoProfile -NonInteractive -ExecutionPolicy Bypass \
  -File "$SCRIPT_WIN" -Mode apply -PortName COM4 \
  -Params "MAV_1_CONFIG=103,SER_TEL3_BAUD=230400" \
  -OutFile "$AFTER_WIN" </dev/null
```

脚本顺序执行：`param set` → `param save` → `param show` 预校验 → `reboot` → 等待 `COMx` 重新枚举上线 → 导出修改后全量参数快照 → 回读 `mavlink status`、`serial_probe status` 与 `dmesg`。

### 第 4 步：闭环核验

1. 比对修改前后全量参数快照（`px4_params_before.tsv` vs `px4_params_after.tsv`），确认无任何预期外改动；
2. 确认目标参数带有 `x +`（已激活并持久化保存）；
3. 确认 `dmesg` 中无 `Conflicting config` 报错，且 `mavlink status` / `serial_probe status` 运行设备、波特率、模式与预期一致。

## 微空 H743v2 (`MICOAIR_H743_V2`) 反无项目常见参考

> 以下为已实测基线，每次操作仍以第 2 步从实机读取的 `rc.serial_port` 与 `rc.serial` 为准。

- **典型端口编号映射**：
  - `101` = `TELEM1` (`/dev/ttyS0`)、`102` = `TELEM2` (`/dev/ttyS3`)、`103` = `TELEM3` (`/dev/ttyS4`)、`104` = `TELEM4` (`/dev/ttyS7`)
  - `201` = `GPS1` (`/dev/ttyS2`)、`202` = `GPS2` (`/dev/ttyS1`)、`300` = `RC` (`/dev/ttyS5`)、`6` = `UART6` (`/dev/ttyS6`)
- **RK3576 `ttyS1` ↔ 飞控 `TELEM3` (`230400`) 典型配置**：
  - `MAV_1_CONFIG = 103`、`SER_TEL3_BAUD = 230400`
  - 默认附属参数：`MAV_1_MODE = 2`（`Onboard`）、`MAV_1_RATE = 0`（自动半带宽，230400 下为 `11520 B/s`）、`MAV_1_FORWARD = 0`、`MAV_1_FLOW_CTRL = 2`（`Auto`）
  - 未接入 3576 时 `Onboard` 默认流可能使 `tx rate mult < 1.000`，机载 `plane` 建连后会自动停发未用高频流并释放带宽。
- **导引头 → 飞控 `GPS2` (`230400`) 典型配置**：
  - `DYT_PORT_CONFIG = 202`、`DYT_BRAND = 1`（艾晟 `aisheng`）
  - `rc.serial` 通过 `serial_probe start -d ${SERIAL_DEV}` 启动，波特率由 `DYT_BRAND` 决定（艾晟为 `230400 8N1`），不读取 `SER_GPS2_BAUD`。
  - 板级默认脚本 `rc.board_defaults` 默认含 `MSP_OSD_CONFIG = 202`、`DYT_PORT_CONFIG = 103`；若将导引头改配至 `GPS2 (202)`，必须核实 `MSP_OSD_CONFIG = 0` 且 `GPS_2_CONFIG = 0`。
