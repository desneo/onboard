#!/usr/bin/env python3
"""PX4 SITL 与多块机载板的可重复测试编排工具。"""

from __future__ import annotations

import argparse
from collections import Counter
import configparser
import dataclasses
import datetime as dt
import errno
import hashlib
import ipaddress
import json
import math
import os
from pathlib import Path
import re
import selectors
import shlex
import shutil
import stat
import subprocess
import sys
import tempfile
import time
from typing import Callable, Iterable, Sequence
from zoneinfo import ZoneInfo


ROOT = Path(__file__).resolve().parents[1]
BUILD_DIR = Path("/tmp/onboard_build")
LOG_DIR = Path("/tmp/onboard_logs/fleet")
DEFAULT_CONFIG = ROOT / "tests" / "fleet.ini"
PLANE_CONFIG = "config/plane.ini"
PROFILE_DIR = "config/profiles"
SEEKER_DIR = "config/seekers"
COMMON_SEEKER_SOURCE_DIR = ROOT.parent / "common" / "config" / "seekers"
DEFAULT_MIDCOURSE_CONFIG = "lib/midcourse_algorithm.ini"
DEFAULT_TERMINAL_CONFIG_DIR = "lib"
TERMINAL_STRAPDOWN_INI = "terminal_strapdown.ini"
TERMINAL_GIMBAL_INI = "terminal_two_axis_gimbal.ini"
DEFAULT_E2E_CONFIG = "config/e2e/config/e2e.ini"
SITL_REMOTE_PORT_RANGES = ((14580, 14589), (14280, 14289))
SERIAL_BAUD_RATES = frozenset(
    (
        50,
        75,
        110,
        134,
        150,
        200,
        300,
        600,
        1200,
        1800,
        2400,
        4800,
        9600,
        19200,
        38400,
        57600,
        115200,
        230400,
        460800,
        500000,
        576000,
        921600,
        1000000,
        1152000,
        1500000,
        2000000,
        2500000,
        3000000,
        3500000,
        4000000,
    )
)
PEER_LINK_RE = re.compile(r"他机(上线|下线):\s*([^\s]+)")
GCS_TARGET_HISTORY_RE = re.compile(
    r"GCS 目标更新: trackId=([^\s]+) timestamp_ms=\d+ history_size=(\d+)(?=\s|$)"
)
LOG_TIME_RE = re.compile(r"^\[(\d{4}-\d{2}-\d{2} \d{2}:\d{2}:\d{2}\.\d{3})\]")
ANSI_RE = re.compile(r"\x1b\[[0-?]*[ -/]*[@-~]")
URI_RE = re.compile(r"(?:udp(?:out|in)?|tcp)://[^\s\"'<>\[\]{}(),;]+", re.IGNORECASE)
PORT_RE = re.compile(r":(\d+)(?:[/?:#]|$)")


class FleetError(RuntimeError):
    """可向用户直接展示的编排错误。"""


@dataclasses.dataclass(frozen=True)
class RemoteHost:
    host: str
    user: str
    password: str

    @property
    def target(self) -> str:
        return f"{self.user}@{self.host}"


@dataclasses.dataclass(frozen=True)
class Simulator(RemoteHost):
    scenario_dir: str
    start_command: str
    stop_command: str


@dataclasses.dataclass(frozen=True)
class Plane(RemoteHost):
    plane_id: str
    runtime_dir: str


@dataclasses.dataclass(frozen=True)
class FleetConfig:
    simulator: Simulator
    planes: tuple[Plane, ...]
    startup_timeout_s: int
    verify_timeout_s: int
    board_arch: str
    board_os_version: str
    apt_proxy: str
    apt_bootstrap_packages: tuple[str, ...]
    apt_packages: tuple[str, ...]


@dataclasses.dataclass(frozen=True)
class EndpointSet:
    flight_urls: tuple[str, ...]
    all_uris: tuple[str, ...]


@dataclasses.dataclass(frozen=True)
class PlaneConfiguration:
    main: str
    profile_path: str
    profile_text: str
    settings: tuple[tuple[str, str, str], ...]
    jielian_mount_pitch_deg: float | None = None

    def get(self, section: str, key: str, fallback: str = "") -> str:
        for setting_section, setting_key, value in self.settings:
            if (section, key) == (setting_section, setting_key):
                return value
        parser = configparser.ConfigParser(interpolation=None)
        parser.read_string(self.main)
        return parser.get(section, key, fallback=fallback)


@dataclasses.dataclass(frozen=True)
class PlaneDeployment:
    directory: Path
    configuration: PlaneConfiguration


@dataclasses.dataclass
class PlaneResult:
    plane_id: str
    host: str
    process_running: bool = False
    flight_connected: bool = False
    peer_online: dict[str, bool] = dataclasses.field(default_factory=dict)
    errors: list[str] = dataclasses.field(default_factory=list)

def now_shanghai() -> dt.datetime:
    return dt.datetime.now(ZoneInfo("Asia/Shanghai"))


def new_run_id() -> str:
    return now_shanghai().strftime("%Y%m%d-%H%M%S")


def load_config(path: Path) -> FleetConfig:
    parser = configparser.ConfigParser(interpolation=None)
    if not path.is_file():
        raise FleetError(f"环境清单不存在: {path}")
    parser.read(path, encoding="utf-8")

    try:
        fleet = parser["fleet"]
        sim = parser["simulator"]
        runtime_dir = fleet.get("runtime_dir", "/home/firefly/plane")
        simulator = Simulator(
            host=sim["host"].strip(),
            user=sim["user"].strip(),
            password=sim["password"],
            scenario_dir=sim["scenario_dir"].strip(),
            start_command=sim.get("start_command", "./start").strip(),
            stop_command=sim.get("stop_command", "./stop.sh").strip(),
        )
    except (KeyError, ValueError) as exc:
        raise FleetError(f"环境清单缺少 simulator/fleet 字段: {exc}") from exc

    planes: list[Plane] = []
    for section in parser.sections():
        if not section.startswith("plane."):
            continue
        plane_id = section.removeprefix("plane.").strip()
        item = parser[section]
        if not plane_id:
            raise FleetError(f"非法飞机 section: {section}")
        try:
            planes.append(
                Plane(
                    plane_id=plane_id,
                    host=item["host"].strip(),
                    user=item["user"].strip(),
                    password=item["password"],
                    runtime_dir=item.get("runtime_dir", runtime_dir).strip(),
                )
            )
        except KeyError as exc:
            raise FleetError(f"{section} 缺少字段: {exc}") from exc
    if not planes:
        raise FleetError("环境清单未声明任何 plane.<id>")
    if len({plane.plane_id for plane in planes}) != len(planes):
        raise FleetError("环境清单存在重复 plane_id")
    if len({plane.host for plane in planes}) != len(planes):
        raise FleetError("环境清单存在重复板卡地址；当前约束是一架飞机对应一块板")

    return FleetConfig(
        simulator=simulator,
        planes=tuple(planes),
        startup_timeout_s=fleet.getint("startup_timeout_s", 60),
        verify_timeout_s=fleet.getint("verify_timeout_s", 45),
        board_arch=fleet.get("board_arch", "aarch64").strip(),
        board_os_version=fleet.get("board_os_version", "22.04").strip(),
        apt_proxy=fleet.get("apt_proxy", "").strip(),
        apt_bootstrap_packages=tuple(
            item
            for item in re.split(r"[\s,]+", fleet.get("apt_bootstrap_packages", ""))
            if item
        ),
        apt_packages=tuple(
            item for item in re.split(r"[\s,]+", fleet.get("apt_packages", "")) if item
        ),
    )


class RemoteExecutor:
    def __init__(self, state_dir: Path):
        state_dir.mkdir(parents=True, exist_ok=True)
        self.known_hosts = state_dir / "known_hosts"
        self.askpass = state_dir / "askpass.sh"
        self.askpass.write_text('#!/bin/sh\nprintf "%s\\n" "$FLEET_SSH_PASSWORD"\n', encoding="utf-8")
        self.askpass.chmod(stat.S_IRUSR | stat.S_IWUSR | stat.S_IXUSR)

    def _env(self, password: str) -> dict[str, str]:
        env = os.environ.copy()
        env.update(
            {
                "DISPLAY": "fleetctl:0",
                "SSH_ASKPASS": str(self.askpass),
                "SSH_ASKPASS_REQUIRE": "force",
                "FLEET_SSH_PASSWORD": password,
            }
        )
        return env

    def _ssh_options(self) -> list[str]:
        return [
            "-T",
            "-o",
            "BatchMode=no",
            "-o",
            "NumberOfPasswordPrompts=1",
            "-o",
            "StrictHostKeyChecking=accept-new",
            "-o",
            f"UserKnownHostsFile={self.known_hosts}",
            "-o",
            "ConnectTimeout=8",
            "-o",
            "ServerAliveInterval=5",
            "-o",
            "ServerAliveCountMax=3",
        ]

    def run(
        self,
        remote: RemoteHost,
        script: str,
        *,
        timeout: int = 30,
        check: bool = True,
        input_text: str | None = None,
    ) -> subprocess.CompletedProcess[str]:
        command = ["ssh", *self._ssh_options(), remote.target, "bash -lc " + shlex.quote(script)]
        try:
            result = subprocess.run(
                command,
                stdin=subprocess.DEVNULL if input_text is None else None,
                input=input_text,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                encoding="utf-8",
                errors="replace",
                timeout=timeout,
                env=self._env(remote.password),
                check=False,
            )
        except subprocess.TimeoutExpired as exc:
            raise FleetError(f"SSH 命令超时: {remote.target} ({timeout}s)") from exc
        if check and result.returncode != 0:
            detail = sanitize_output(result.stdout).strip()
            raise FleetError(f"SSH 命令失败: {remote.target}, rc={result.returncode}\n{detail}")
        return result

    def run_sudo(
        self,
        remote: RemoteHost,
        script: str,
        *,
        timeout: int = 30,
        check: bool = True,
    ) -> subprocess.CompletedProcess[str]:
        command = "sudo -S -p '' -- bash -lc " + shlex.quote(script)
        return self.run(
            remote,
            command,
            timeout=timeout,
            check=check,
            input_text=remote.password + "\n",
        )

    def stream(
        self,
        remote: RemoteHost,
        script: str,
        *,
        label: str,
        timeout: int,
    ) -> tuple[int, str]:
        command = ["ssh", *self._ssh_options(), remote.target, "bash -lc " + shlex.quote(script)]
        process = subprocess.Popen(
            command,
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            encoding="utf-8",
            errors="replace",
            bufsize=1,
            env=self._env(remote.password),
        )
        assert process.stdout is not None
        selector = selectors.DefaultSelector()
        selector.register(process.stdout, selectors.EVENT_READ)
        output: list[str] = []
        deadline = time.monotonic() + timeout
        try:
            while True:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    process.kill()
                    process.wait(timeout=5)
                    raise FleetError(f"{label} 命令超时 ({timeout}s)，已终止本地 SSH 会话")
                events = selector.select(timeout=min(1.0, remaining))
                for key, _ in events:
                    line = key.fileobj.readline()
                    if line:
                        clean = sanitize_output(line).rstrip()
                        output.append(clean + "\n")
                        print(f"[{label}] {clean}", flush=True)
                if process.poll() is not None:
                    remainder = process.stdout.read()
                    if remainder:
                        for line in sanitize_output(remainder).splitlines():
                            output.append(line + "\n")
                            print(f"[{label}] {line}", flush=True)
                    break
        finally:
            selector.close()
        return process.returncode or 0, "".join(output)

    def rsync_to(
        self, remote: RemoteHost, source: str | Path, destination: str, extra: Sequence[str] = ()
    ) -> None:
        ssh_command = " ".join(shlex.quote(item) for item in ["ssh", *self._ssh_options()])
        command = ["rsync", "-a", *extra, "-e", ssh_command, str(source), f"{remote.target}:{destination}"]
        result = subprocess.run(
            command,
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            encoding="utf-8",
            errors="replace",
            env=self._env(remote.password),
            check=False,
        )
        if result.returncode != 0:
            raise FleetError(
                f"rsync 失败: {remote.target}:{destination}, rc={result.returncode}\n"
                f"{sanitize_output(result.stdout).strip()}"
            )


def sanitize_output(text: str) -> str:
    return ANSI_RE.sub("", text or "")


def parse_plane_ids(raw: str) -> tuple[str, ...]:
    text = raw.strip()
    if not text or text.startswith(",") or text.endswith(",") or ",," in text:
        raise FleetError(f"--planes 格式无效: {raw!r}（示例：uav2 或 uav2,uav4）")
    items = [item.strip() for item in text.split(",")]
    if any(not item or re.search(r"\s", item) for item in items):
        raise FleetError(f"--planes 格式无效: {raw!r}（示例：uav2 或 uav2,uav4）")
    duplicates = [item for item, count in Counter(items).items() if count > 1]
    if duplicates:
        raise FleetError(f"--planes 包含重复飞机 ID: {', '.join(duplicates)}")
    return tuple(items)


def selected_planes(
    config: FleetConfig,
    count: int | None = None,
    *,
    plane_ids: Sequence[str] | None = None,
) -> tuple[Plane, ...]:
    if plane_ids is not None:
        if count is not None:
            raise FleetError("--count 与 --planes 不能同时使用")
        requested = tuple(plane_ids)
        if not requested:
            raise FleetError("--planes 不能为空")
        duplicates = [item for item, total in Counter(requested).items() if total > 1]
        if duplicates:
            raise FleetError(f"--planes 包含重复飞机 ID: {', '.join(duplicates)}")
        by_id = {plane.plane_id: plane for plane in config.planes}
        missing = [plane_id for plane_id in requested if plane_id not in by_id]
        if missing:
            declared = ", ".join(f"{plane.plane_id}({plane.host})" for plane in config.planes)
            raise FleetError(
                f"环境不满足：请求的飞机未在所选测试清单中声明: {', '.join(missing)}。\n"
                f"已声明: {declared}\n本次不会启动 SITL 或机载程序。"
            )
        return tuple(by_id[plane_id] for plane_id in requested)
    if count is None or count <= 0:
        raise FleetError("飞机数量必须大于 0")
    if count > len(config.planes):
        declared = ", ".join(f"{plane.plane_id}({plane.host})" for plane in config.planes)
        raise FleetError(
            f"环境不满足：请求 {count} 架飞机，但所选测试清单仅声明 {len(config.planes)} 块机载板。\n"
            f"已声明: {declared}\n本次不会启动 SITL 或机载程序。"
        )
    return config.planes[:count]


def selected_planes_from_args(config: FleetConfig, args: argparse.Namespace) -> tuple[Plane, ...]:
    raw_planes = getattr(args, "planes", None)
    count = getattr(args, "count", None)
    if raw_planes is not None:
        if count is not None:
            raise FleetError("--count 与 --planes 不能同时使用")
        return selected_planes(config, plane_ids=parse_plane_ids(raw_planes))
    return selected_planes(config, count)


def require_local_commands(commands: Iterable[str]) -> None:
    missing = [command for command in commands if shutil.which(command) is None]
    if missing:
        raise FleetError("代码机缺少命令: " + ", ".join(missing))


def bundle_problems(bundle: Path) -> list[str]:
    required_files = [
        "plane", "runplane.sh", "stopplane.sh", "install-plane-service.sh", PLANE_CONFIG,
        "config/zenoh.json5", DEFAULT_MIDCOURSE_CONFIG,
        f"{DEFAULT_TERMINAL_CONFIG_DIR}/{TERMINAL_STRAPDOWN_INI}",
        f"{DEFAULT_TERMINAL_CONFIG_DIR}/{TERMINAL_GIMBAL_INI}",
        DEFAULT_E2E_CONFIG,
    ]
    required_files.extend(f"{PROFILE_DIR}/{path.name}" for path in sorted((ROOT / PROFILE_DIR).glob("*.ini")))
    common_seekers = sorted(COMMON_SEEKER_SOURCE_DIR.glob("*.ini"))
    if common_seekers:
        required_files.extend(f"{SEEKER_DIR}/{path.name}" for path in common_seekers)
    required_dirs = ["lib", SEEKER_DIR, "config/e2e/config", "config/e2e/models"]
    problems = [name for name in required_files if not (bundle / name).is_file()]
    problems.extend(name + "/" for name in required_dirs if not (bundle / name).is_dir())
    if not common_seekers:
        problems.append(f"公共导引头目录缺少 *.ini（{COMMON_SEEKER_SOURCE_DIR}）")
    if (bundle / "lib").is_dir() and not any(path.is_file() for path in (bundle / "lib").rglob("*")):
        problems.append("lib/（为空）")
    return problems


def check_bundle_dependencies(bundle: Path) -> None:
    try:
        result = subprocess.run(
            [str((bundle / "plane").resolve()), "--deps-check"], cwd=bundle,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=30, check=False,
        )
    except OSError as exc:
        if exc.errno == errno.ENOEXEC:
            print("[build] 运行包与代码机架构不同，依赖自检延后到目标板执行")
            return
        raise FleetError(f"运行包依赖自检无法执行: {exc}") from exc
    except subprocess.TimeoutExpired as exc:
        raise FleetError(f"运行包依赖自检无法执行: {exc}") from exc
    if result.returncode != 0:
        raise FleetError(f"运行包依赖自检失败: {sanitize_output(result.stdout).strip()}")


def ensure_bundle() -> Path:
    bundle = ROOT / "output" / "plane"
    problems = bundle_problems(bundle)
    if not problems:
        check_bundle_dependencies(bundle)
        print(f"[build] 使用现有完整运行包: {bundle}")
        return bundle

    print("[build] 运行包不完整，开始配置、编译并打包: " + ", ".join(problems), flush=True)
    commands = [
        ["cmake", "-S", str(ROOT), "-B", str(BUILD_DIR), "-DCMAKE_BUILD_TYPE=Release",
         "-DCMAKE_CXX_COMPILER=/usr/bin/aarch64-linux-gnu-g++"],
        ["cmake", "--build", str(BUILD_DIR), "-j8"],
    ]
    for command in commands:
        result = subprocess.run(command, cwd=ROOT, check=False)
        if result.returncode != 0:
            raise FleetError(f"编译失败: {shlex.join(command)}")
    problems = bundle_problems(bundle)
    if problems:
        raise FleetError("编译完成后运行包仍不完整: " + ", ".join(problems))
    check_bundle_dependencies(bundle)
    return bundle


def preflight(
    config: FleetConfig, planes: Sequence[Plane], remote: RemoteExecutor, *, include_simulator: bool = True
) -> None:
    require_local_commands(["python3", "ssh", "rsync", "cmake"])
    sim = config.simulator
    try:
        start_program = shlex.split(sim.start_command)[0]
        stop_program = shlex.split(sim.stop_command)[0]
    except (ValueError, IndexError) as exc:
        raise FleetError("SITL 启停命令为空或引号不完整") from exc
    sim_script = (
        f"if [ ! -d {shlex.quote(sim.scenario_dir)} ]; then "
        f"echo '缺少 SITL 目录: {shlex.quote(sim.scenario_dir)}'; exit 11; fi; "
        f"cd {shlex.quote(sim.scenario_dir)}; "
        f"if [ ! -x {shlex.quote(start_program)} ]; then "
        f"echo '启动脚本不存在或不可执行: {shlex.quote(start_program)}'; ls -la; exit 12; fi; "
        f"if [ ! -x {shlex.quote(stop_program)} ]; then "
        f"echo '停止脚本不存在或不可执行: {shlex.quote(stop_program)}'; ls -la; exit 13; fi; "
        "printf 'ok arch=%s dir=%s\\n' \"$(uname -m)\" \"$(pwd)\""
    )
    if include_simulator:
        print(f"[preflight] 检查 SITL 主机 {sim.target}", flush=True)
        print("[preflight] " + remote.run(sim, sim_script).stdout.strip(), flush=True)
    for plane in planes:
        print(f"[preflight] 检查 {plane.plane_id} {plane.target}")
        expected_arch = shlex.quote(config.board_arch)
        expected_os = shlex.quote(config.board_os_version)
        script = (
            "command -v rsync >/dev/null && "
            "command -v apt-get >/dev/null && "
            "command -v sudo >/dev/null && "
            "actual_arch=$(uname -m) && "
            "actual_os=$(. /etc/os-release && printf '%s' \"$VERSION_ID\") && "
            f"if [ \"$actual_arch\" != {expected_arch} ]; then "
            f"echo '环境不满足: 期望架构 {config.board_arch}，实际架构' \"$actual_arch\"; exit 14; fi; "
            f"if [ \"$actual_os\" != {expected_os} ]; then "
            f"echo '环境不满足: 期望 Ubuntu {config.board_os_version}，实际版本' \"$actual_os\"; exit 15; fi; "
            "printf 'ok arch=%s os=%s free_kb=%s\\n' "
            "\"$actual_arch\" \"$actual_os\" \"$(df -Pk /home | awk 'NR==2 {print $4}')\"; "
            f"if [ -x {shlex.quote(plane.runtime_dir + '/plane')} ]; then "
            f"cd {shlex.quote(plane.runtime_dir)} && "
            "for target in ./plane; do "
            "[ -e \"$target\" ] || continue; "
            "ldd \"$target\" 2>/dev/null | awk -v target=\"$target\" '/not found/ {print target \": \" $1 \": not found\"}'; "
            "done; fi"
        )
        print("[preflight] " + remote.run(plane, script).stdout.strip())


def missing_apt_packages(
    plane: Plane, packages: Sequence[str], remote: RemoteExecutor
) -> tuple[str, ...]:
    if not packages:
        return ()
    package_args = " ".join(shlex.quote(package) for package in packages)
    script = (
        f"for package in {package_args}; do "
        "status=$(dpkg-query -W -f='${Status}' \"$package\" 2>/dev/null || true); "
        "[ \"$status\" = 'install ok installed' ] || printf '%s\\n' \"$package\"; "
        "done"
    )
    result = remote.run(plane, script, timeout=20)
    return tuple(line.strip() for line in result.stdout.splitlines() if line.strip())


def configure_apt_proxy(config: FleetConfig, plane: Plane, remote: RemoteExecutor) -> None:
    proxy = config.apt_proxy
    if not proxy:
        return
    if not re.fullmatch(r"https?://[^\s\";]+", proxy):
        raise FleetError(f"apt_proxy 格式不安全或不受支持: {proxy!r}")
    content = (
        f'Acquire::http::Proxy "{proxy}";\n'
        f'Acquire::https::Proxy "{proxy}";\n'
    )
    script = (
        "umask 022; "
        f"printf '%s' {shlex.quote(content)} > /etc/apt/apt.conf.d/99zz-fleet-proxy; "
        "rm -f /etc/apt/apt.conf.d/99fleet-proxy"
    )
    remote.run_sudo(plane, script, timeout=20)
    print(f"[deps] {plane.plane_id}: APT 全局代理={proxy}")


def apt_update(plane: Plane, remote: RemoteExecutor) -> None:
    print(f"[deps] {plane.plane_id}: apt-get update", flush=True)
    result = remote.run_sudo(
        plane,
        "timeout --signal=TERM 840s apt-get update",
        timeout=900,
        check=False,
    )
    if result.returncode != 0:
        raise FleetError(
            f"{plane.plane_id} apt-get update 失败, rc={result.returncode}:\n"
            f"{sanitize_output(result.stdout).strip()}"
        )


def apt_install(
    plane: Plane, packages: Sequence[str], remote: RemoteExecutor, *, label: str
) -> None:
    if not packages:
        return
    package_args = " ".join(shlex.quote(package) for package in packages)
    print(f"[deps] {plane.plane_id}: {label}: {' '.join(packages)}", flush=True)
    script = (
        "export DEBIAN_FRONTEND=noninteractive; "
        f"timeout --signal=TERM 840s apt-get install -y --no-install-recommends {package_args}"
    )
    result = remote.run_sudo(plane, script, timeout=900, check=False)
    if result.returncode != 0:
        raise FleetError(
            f"{plane.plane_id} APT 安装失败, rc={result.returncode}:\n"
            f"{sanitize_output(result.stdout).strip()}"
        )


def install_system_dependencies(
    config: FleetConfig, plane: Plane, remote: RemoteExecutor
) -> None:
    configure_apt_proxy(config, plane, remote)
    bootstrap_missing = missing_apt_packages(plane, config.apt_bootstrap_packages, remote)
    regular_missing = missing_apt_packages(plane, config.apt_packages, remote)
    if not bootstrap_missing and not regular_missing:
        print(f"[deps] {plane.plane_id}: APT 依赖已完整")
        return

    apt_update(plane, remote)
    # 先安装基础包，再补装其他运行依赖。
    apt_install(plane, bootstrap_missing, remote, label="安装基础依赖")
    regular_missing = missing_apt_packages(plane, config.apt_packages, remote)
    apt_install(plane, regular_missing, remote, label="补装运行依赖")

    unresolved = missing_apt_packages(
        plane, (*config.apt_bootstrap_packages, *config.apt_packages), remote
    )
    if unresolved:
        raise FleetError(f"{plane.plane_id} APT 安装后仍缺少: {', '.join(unresolved)}")
    print(f"[deps] {plane.plane_id}: APT 依赖安装完成")


def stop_planes(planes: Sequence[Plane], remote: RemoteExecutor) -> None:
    for plane in planes:
        runtime = shlex.quote(plane.runtime_dir)
        script = (
            f"if [ -x {runtime}/stopplane.sh ]; then cd {runtime} && ./stopplane.sh 10; "
            "elif pgrep -x plane >/dev/null 2>&1; then "
            "echo '存在 plane 进程但缺少 stopplane.sh' >&2; exit 2; "
            "else echo 'plane 未在运行，且运行目录尚不存在'; fi"
        )
        print(f"[stop] {plane.plane_id}")
        result = remote.run(plane, script, timeout=20, check=False)
        if result.stdout.strip():
            print(f"[{plane.plane_id}] {result.stdout.strip()}")
        if result.returncode != 0:
            raise FleetError(f"停止 {plane.plane_id} 失败，拒绝覆盖运行目录")


def stop_simulator(config: FleetConfig, remote: RemoteExecutor) -> None:
    sim = config.simulator
    script = f"cd {shlex.quote(sim.scenario_dir)} && {sim.stop_command}"
    print("[sitl] 停止旧仿真环境")
    result = remote.run(sim, script, timeout=30, check=False)
    if result.stdout.strip():
        for line in sanitize_output(result.stdout).splitlines():
            print(f"[sitl] {line}")
    if result.returncode != 0:
        raise FleetError(f"SITL stop 失败: rc={result.returncode}")


def endpoint_port(uri: str) -> int | None:
    match = PORT_RE.search(uri)
    return int(match.group(1)) if match else None


def is_sitl_port(port: int | None) -> bool:
    return port is not None and any(first <= port <= last for first, last in SITL_REMOTE_PORT_RANGES)


def sitl_remote_port(uri: str) -> int | None:
    if not uri.startswith(("udp://", "udpout://")):
        return None
    port = endpoint_port(uri)
    if is_sitl_port(port):
        return port
    return None


def sitl_aircraft_id_from_port(port: int) -> int | None:
    for low, high in SITL_REMOTE_PORT_RANGES:
        if low <= port <= high:
            return (port - low) + 1
    return None


def sitl_aircraft_ids_from_ports(flight_ports: Sequence[int]) -> tuple[int, ...]:
    ports = validate_flight_ports(flight_ports)
    ids: list[int] = []
    for port in ports:
        aircraft_id = sitl_aircraft_id_from_port(port)
        if aircraft_id is None:
            raise FleetError(
                f"无法从飞控端口 {port} 推导 SITL 飞机编号（需位于 14580～14589 或 14280～14289）"
            )
        ids.append(aircraft_id)
    if len(set(ids)) != len(ids):
        raise FleetError(f"所选飞机预置的飞控端口映射到重复的 SITL 飞机编号: {ids}")
    return tuple(sorted(ids))


def pod_status_forward_endpoint(url: str) -> tuple[str, str, int]:
    scheme, separator, address = url.partition("://")
    host_or_device, number_separator, number_text = address.rpartition(":")
    if not separator or not number_separator or re.search(r"\s", url) or not re.fullmatch(r"[0-9]+", number_text):
        raise ValueError("格式无效")
    digits = number_text.lstrip("0")
    number = int(digits) if 0 < len(digits) <= 10 else 0
    if scheme == "udp":
        try:
            host = ipaddress.IPv4Address(host_or_device)
        except ipaddress.AddressValueError as exc:
            raise ValueError("UDP 目标不是 IPv4 地址") from exc
        if host.packed[0] in (0, 127) or host.packed[0] >= 224 or not 0 < number <= 65535:
            raise ValueError("UDP 目标不是有效单播地址或端口")
        return scheme, str(host), number
    if (
        scheme == "serial"
        and host_or_device.startswith("/")
        and not any(character in host_or_device for character in "\\?#@")
        and number in SERIAL_BAUD_RATES
    ):
        return scheme, host_or_device, number
    raise ValueError("仅支持 UDP 或串口目标")


def validate_flight_ports(flight_ports: Sequence[int]) -> tuple[int, ...]:
    ports = tuple(flight_ports)
    if not ports or len(ports) != len(set(ports)) or any(port <= 0 or port > 65535 for port in ports):
        raise FleetError("运行包飞控端口为空、重复或超出有效范围")
    return ports


def validate_flight_listeners(flight_ports: Sequence[int], socket_text: str) -> tuple[int, ...]:
    expected = validate_flight_ports(flight_ports)
    listening = {int(port) for port in re.findall(r":(\d+)\s", socket_text)}
    missing = [port for port in expected if port not in listening]
    if missing:
        raise FleetError(f"SITL 未监听运行包预置的飞控端口: {', '.join(map(str, missing))}")
    return expected


def parse_endpoints(text: str, simulator_host: str, flight_ports: Sequence[int]) -> EndpointSet:
    clean = sanitize_output(text)
    all_uris = tuple(dict.fromkeys(uri.rstrip(".，。") for uri in URI_RE.findall(clean)))
    ports = validate_flight_ports(flight_ports)
    flight_urls = tuple(f"udpout://{simulator_host}:{port}" for port in ports)
    return EndpointSet(flight_urls=flight_urls, all_uris=all_uris)


def format_mount_pitch_deg(angle: float) -> str:
    text = f"{float(angle):.6f}".rstrip("0").rstrip(".")
    return "0" if text in {"", "-0"} else text


def parse_mount_pitch_deg(raw: str, source: str) -> float:
    text = raw.strip()
    try:
        value = float(text)
    except ValueError as exc:
        raise FleetError(f"{source} 的 mount_pitch_deg 不是有效数字: {raw!r}") from exc
    if not math.isfinite(value) or not 0.0 <= value <= 90.0:
        raise FleetError(f"{source} 的 mount_pitch_deg 超出合法范围 [0, 90]: {raw!r}")
    return value


def read_jielian_mount_pitch_deg(bundle: Path, seeker_dir: str) -> float:
    seeker_reference = f"{seeker_dir.rstrip('/')}/jielian_a2416a.ini"
    seeker_file = bundle_config_file(bundle, seeker_reference, "deployment.seeker_config_dir")
    seeker_parser = configparser.ConfigParser(
        interpolation=None, delimiters=("=",), inline_comment_prefixes=("#", ";")
    )
    try:
        seeker_parser.read_string(seeker_file.read_text(encoding="utf-8-sig"), source=str(seeker_file))
    except (configparser.Error, OSError, UnicodeError) as exc:
        raise FleetError(f"读取捷联导引头参数文件失败: {exc}") from exc
    if not seeker_parser.has_section("seeker"):
        raise FleetError(f"导引头参数文件 {seeker_reference} 缺少 [seeker] 章节")
    if seeker_parser.items("seeker"):
        raise FleetError(f"捷联导引头参数文件 {seeker_reference} 的 [seeker] 章节必须留空")
    if not seeker_parser.has_section("optics"):
        raise FleetError(f"导引头参数文件 {seeker_reference} 缺少 [optics] 章节")
    for key in ("hfov_deg", "vfov_deg"):
        if not seeker_parser.has_option("optics", key):
            raise FleetError(f"导引头参数文件 {seeker_reference} 缺少 [optics].{key}")
        try:
            fov = float(seeker_parser.get("optics", key).strip())
        except ValueError as exc:
            raise FleetError(f"导引头参数文件 {seeker_reference} 的 [optics].{key} 无效") from exc
        if not math.isfinite(fov) or fov <= 0.0:
            raise FleetError(f"导引头参数文件 {seeker_reference} 的 [optics].{key} 必须为正数")
    if not seeker_parser.has_section("mount") or not seeker_parser.has_option("mount", "mount_pitch_deg"):
        raise FleetError(f"捷联导引头参数文件 {seeker_reference} 缺少 [mount].mount_pitch_deg")
    return parse_mount_pitch_deg(seeker_parser.get("mount", "mount_pitch_deg"), seeker_reference)


def configured_jielian_mount_pitch_deg(configurations: Sequence[PlaneConfiguration]) -> float | None:
    angles = [
        item.jielian_mount_pitch_deg
        for item in configurations
        if item.get("camera", "pod_model") == "jielian_a2416a" and item.jielian_mount_pitch_deg is not None
    ]
    if not angles:
        return None
    first = angles[0]
    if any(abs(angle - first) > 1e-6 for angle in angles[1:]):
        raise FleetError(f"所选捷联飞机的 mount_pitch_deg 不一致: {angles}")
    return first


def build_sitl_start_command(
    base_command: str,
    count: int | None = None,
    *,
    aircraft_ids: Sequence[int] | None = None,
    mount_pitch_deg: float | None = None,
) -> str:
    tokens = shlex.split(base_command)
    aircraft_model = None
    explicit_pitch = None
    index = 0
    while index < len(tokens):
        token = tokens[index]
        if token in {"-n", "--count", "--aircraft-ids"} or token.startswith(("--count=", "--aircraft-ids=")):
            raise FleetError(f"SITL start_command 不得预写飞机数量或编号参数: {token}")
        if token == "--aircraft-model" and index + 1 < len(tokens):
            aircraft_model = tokens[index + 1]
            index += 2
            continue
        if token.startswith("--aircraft-model="):
            aircraft_model = token.split("=", 1)[1]
            index += 1
            continue
        if token == "--mount-pitch-deg" and index + 1 < len(tokens):
            explicit_pitch = tokens[index + 1]
            index += 2
            continue
        if token.startswith("--mount-pitch-deg="):
            explicit_pitch = token.split("=", 1)[1]
            index += 1
            continue
        index += 1

    extra = ""
    if mount_pitch_deg is not None:
        validated = parse_mount_pitch_deg(str(mount_pitch_deg), "运行包 jielian_a2416a.ini")
        if aircraft_model is not None and aircraft_model != "rocket_jielian_a2416a":
            raise FleetError(
                f"运行包使用捷联导引头 jielian_a2416a，但 SITL start_command 机型为 {aircraft_model}（应为 rocket_jielian_a2416a）"
            )
        if explicit_pitch is not None:
            cmd_pitch = parse_mount_pitch_deg(explicit_pitch, "SITL start_command")
            if abs(cmd_pitch - validated) > 1e-6:
                raise FleetError(
                    f"SITL start_command 中的 --mount-pitch-deg={explicit_pitch} 与运行包 jielian_a2416a.ini "
                    f"的 mount_pitch_deg={format_mount_pitch_deg(validated)} 不一致"
                )
        else:
            extra = f" --mount-pitch-deg {format_mount_pitch_deg(validated)}"

    if aircraft_ids is not None:
        if count is not None:
            raise FleetError("build_sitl_start_command 不能同时指定 count 与 aircraft_ids")
        normalized = tuple(sorted(int(item) for item in aircraft_ids))
        if not normalized or len(set(normalized)) != len(normalized) or any(not 1 <= item <= 10 for item in normalized):
            raise FleetError(f"SITL 飞机编号集合无效: {aircraft_ids}")
        if normalized == tuple(range(1, len(normalized) + 1)):
            selection = f"-n {len(normalized)}"
        else:
            selection = "--aircraft-ids " + ",".join(str(item) for item in normalized)
    else:
        if count is None or not 1 <= count <= 10:
            raise FleetError(f"SITL 启动实例数无效: {count}")
        selection = f"-n {count}"
    return f"{base_command}{extra} {selection}"


def start_simulator(
    config: FleetConfig,
    flight_ports: Sequence[int],
    remote: RemoteExecutor,
    run_dir: Path,
    *,
    start_count: int | None = None,
    aircraft_ids: Sequence[int] | None = None,
    mount_pitch_deg: float | None = None,
) -> EndpointSet:
    sim = config.simulator
    ports = validate_flight_ports(flight_ports)
    if aircraft_ids is not None:
        normalized_ids = tuple(sorted(int(item) for item in aircraft_ids))
        if len(normalized_ids) < len(ports):
            raise FleetError("SITL 启动实例数不得少于运行包中的飞控端口数")
        start_cmd = build_sitl_start_command(
            sim.start_command, aircraft_ids=normalized_ids, mount_pitch_deg=mount_pitch_deg
        )
        ids_label = ",".join(str(item) for item in normalized_ids)
        if mount_pitch_deg is not None:
            print(
                f"[sitl] 启动 {len(normalized_ids)} 架仿真飞机（编号：{ids_label}，"
                f"捷联安装俯仰角={format_mount_pitch_deg(mount_pitch_deg)}°）"
            )
        else:
            print(f"[sitl] 启动 {len(normalized_ids)} 架仿真飞机（编号：{ids_label}）")
    else:
        count = len(ports) if start_count is None else start_count
        if count < len(ports):
            raise FleetError("SITL 启动实例数不得少于运行包中的飞控端口数")
        start_cmd = build_sitl_start_command(sim.start_command, count, mount_pitch_deg=mount_pitch_deg)
        if mount_pitch_deg is not None:
            print(f"[sitl] 启动 {count} 架仿真飞机（捷联安装俯仰角={format_mount_pitch_deg(mount_pitch_deg)}°）")
        else:
            print(f"[sitl] 启动 {count} 架仿真飞机")
    command = f"cd {shlex.quote(sim.scenario_dir)} && {start_cmd}"
    rc, output = remote.stream(sim, command, label="sitl", timeout=config.startup_timeout_s)
    (run_dir / "sitl-start.log").write_text(output, encoding="utf-8")
    if rc != 0:
        raise FleetError(f"SITL start 失败: rc={rc}，输出见 {run_dir / 'sitl-start.log'}")
    listeners = remote.run(sim, "ss -H -lun", timeout=15).stdout
    (run_dir / "sitl-udp-listeners.log").write_text(listeners, encoding="utf-8")
    validate_flight_listeners(ports, listeners)
    endpoints = parse_endpoints(output, sim.host, ports)
    (run_dir / "endpoints.json").write_text(
        json.dumps(dataclasses.asdict(endpoints), ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    for index, url in enumerate(endpoints.flight_urls, start=1):
        print(f"[sitl] #{index}: flight={url}")
    return endpoints


def set_ini_value(text: str, section: str, key: str, value: str) -> str:
    lines = text.splitlines(keepends=True)
    section_re = re.compile(r"^\s*\[([^]]+)]\s*$")
    key_re = re.compile(rf"^\s*{re.escape(key)}\s*=")
    start = None
    end = len(lines)
    for index, line in enumerate(lines):
        match = section_re.match(line.strip("\r\n"))
        if not match:
            continue
        if start is not None:
            end = index
            break
        if match.group(1).strip() == section:
            start = index + 1
    replacement = f"{key} = {value}\n"
    if start is None:
        suffix = "" if not text or text.endswith("\n") else "\n"
        return text + suffix + f"\n[{section}]\n" + replacement
    for index in range(start, end):
        if key_re.match(lines[index]):
            lines[index] = replacement
            return "".join(lines)
    if not lines[end - 1].endswith("\n"):
        lines[end - 1] += "\n"
    lines.insert(end, replacement)
    return "".join(lines)


def validate_deployment_identity(plane: Plane, configuration: PlaneConfiguration) -> None:
    plane_id = configuration.get("communication", "plane_id")
    if plane_id != plane.plane_id:
        raise FleetError(
            f"{plane.plane_id} 的预置飞机 ID 为 {plane_id}，与测试清单不一致；"
            "请先修正清单或预置，本次不停止或覆盖板端现场"
        )


def configure_plane(base: PlaneConfiguration, plane: Plane, simulator_host: str | None = None) -> PlaneConfiguration:
    validate_deployment_identity(plane, base)
    profile_text = base.profile_text
    if simulator_host and base.get("flight_control", "link_type") == "udp":
        url = base.get("flight_control", "udp_url")
        port = sitl_remote_port(url)
        if port is not None:
            profile_text = set_ini_value(profile_text, plane.plane_id, "fc_url", f"udpout://{simulator_host}:{port}")
    if simulator_host and base.get("camera", "pod_status_forward_enabled") == "true":
        forward_url = base.get("camera", "pod_status_forward_url")
        scheme, _, number = pod_status_forward_endpoint(forward_url)
        if scheme == "udp":
            profile_text = set_ini_value(
                profile_text, plane.plane_id, "pod_status_forward_url", f"udp://{simulator_host}:{number}"
            )
    addresses = {base.get("system", "board_ip")}
    pod_local_ip = base.get("camera", "pod_local_ip")
    if pod_local_ip:
        addresses.add(pod_local_ip)
    settings = tuple(deployment_settings(base.profile_path, profile_text, addresses))
    return dataclasses.replace(base, profile_text=profile_text, settings=settings)


def configured_sitl_ports(configurations: Sequence[PlaneConfiguration]) -> list[int]:
    ports = [
        port
        for configuration in configurations
        if configuration.get("flight_control", "link_type") == "udp"
        and (port := sitl_remote_port(configuration.get("flight_control", "udp_url"))) is not None
    ]
    if len(ports) != len(set(ports)):
        raise FleetError("所选飞机预置的 SITL 飞控 UDP 端口重复")
    return ports


def configured_sitl_pod_ports(configurations: Sequence[PlaneConfiguration]) -> list[int]:
    ports = []
    for configuration in configurations:
        url = configuration.get("camera", "pod_control_url")
        if not url.startswith("udp://"):
            continue
        port = endpoint_port(url)
        if port is not None and 0 < port <= 65535:
            ports.append(port)
    duplicates = sorted(port for port, count in Counter(ports).items() if count > 1)
    if duplicates:
        raise FleetError(f"所选飞机预置的 SITL 吊舱 UDP 端口重复: {duplicates}")
    return ports


def configured_sitl_pod_tcp_ports(configurations: Sequence[PlaneConfiguration]) -> list[int]:
    ports = []
    for configuration in configurations:
        url = configuration.get("camera", "pod_control_url")
        if not url.startswith("tcp://"):
            continue
        port = endpoint_port(url)
        if port is not None and 0 < port <= 65535:
            ports.append(port)
    duplicates = sorted(port for port, count in Counter(ports).items() if count > 1)
    if duplicates:
        raise FleetError(f"所选飞机预置的 SITL 吊舱 TCP 端口重复: {duplicates}")
    return ports


def configured_sitl_pod_status_forward_ports(configurations: Sequence[PlaneConfiguration]) -> list[int]:
    ports = []
    for configuration in configurations:
        if configuration.get("camera", "pod_status_forward_enabled") != "true":
            continue
        url = configuration.get("camera", "pod_status_forward_url")
        try:
            scheme, _, number = pod_status_forward_endpoint(url)
        except ValueError as exc:
            raise FleetError(f"导引头状态转发目标无效: {url}") from exc
        if scheme == "udp":
            ports.append(number)
    duplicates = sorted(port for port, count in Counter(ports).items() if count > 1)
    if duplicates:
        raise FleetError(f"所选飞机预置的 SITL 导引头状态转发 UDP 端口重复: {duplicates}")
    return ports


def check_sitl_jielian_mount_pitch(
    config: FleetConfig,
    expected_pitch_deg: float,
    remote: RemoteExecutor,
    *,
    aircraft_ids: Sequence[int] | None = None,
) -> None:
    scenario_runtime = f"/tmp/px4-scenarios/{Path(config.simulator.scenario_dir).name}"
    probe = (
        "python3 - " + shlex.quote(scenario_runtime) + " <<'PY_SITL_PITCH'\n"
        "import json, sys\n"
        "from pathlib import Path\n"
        "root = Path(sys.argv[1])\n"
        "model_file = root / 'aircraft_model'\n"
        "pitch_file = root / 'mount_pitch_deg'\n"
        "model = model_file.read_text(encoding='utf-8').strip() if model_file.is_file() else ''\n"
        "pitch = pitch_file.read_text(encoding='utf-8').strip() if pitch_file.is_file() else ''\n"
        "if not pitch:\n"
        "    for manifest_file in sorted(root.glob('generated/aircraft_*/rocket_jielian_a2416a/manifest.json')):\n"
        "        data = json.loads(manifest_file.read_text(encoding='utf-8'))\n"
        "        if 'mount_pitch_deg' in data:\n"
        "            pitch = str(data['mount_pitch_deg'])\n"
        "            break\n"
        "print(json.dumps({'aircraft_model': model, 'mount_pitch_deg': pitch}, ensure_ascii=False))\n"
        "PY_SITL_PITCH"
    )
    output = remote.run(config.simulator, probe, timeout=15).stdout.strip()
    try:
        info = json.loads(output.splitlines()[-1]) if output else {}
    except (json.JSONDecodeError, TypeError) as exc:
        raise FleetError(f"SITL 主机 {config.simulator.host} 无法解析当前捷联安装俯仰角状态: {output!r}") from exc
    actual_model = str(info.get("aircraft_model", "")).strip()
    expected_text = format_mount_pitch_deg(expected_pitch_deg)
    selection_hint = ""
    if aircraft_ids:
        normalized_ids = tuple(sorted(int(item) for item in aircraft_ids))
        if normalized_ids != tuple(range(1, len(normalized_ids) + 1)):
            selection_hint = " --aircraft-ids " + ",".join(str(item) for item in normalized_ids)
    restart_hint = f"./start.sh --aircraft-model rocket_jielian_a2416a --mount-pitch-deg {expected_text}{selection_hint}"
    if actual_model and actual_model != "rocket_jielian_a2416a":
        raise FleetError(
            f"SITL 主机 {config.simulator.host} 当前运行机型为 {actual_model}，与运行包捷联配置不匹配；请使用 `{restart_hint}` 重启 SITL"
        )
    raw_pitch = str(info.get("mount_pitch_deg", "")).strip()
    if not raw_pitch:
        raise FleetError(
            f"SITL 主机 {config.simulator.host} 未记录当前捷联安装俯仰角（缺少 {scenario_runtime}/mount_pitch_deg）；"
            f"运行包配置为 {expected_text}°，请使用 `{restart_hint}` 重启 SITL"
        )
    actual_pitch = parse_mount_pitch_deg(raw_pitch, f"SITL 主机 {config.simulator.host} 运行现场")
    if abs(actual_pitch - expected_pitch_deg) > 1e-3:
        raise FleetError(
            f"SITL 主机 {config.simulator.host} 当前捷联安装俯仰角为 {format_mount_pitch_deg(actual_pitch)}°，"
            f"与运行包 config/seekers/jielian_a2416a.ini 配置的 {expected_text}° 不一致；请使用 `{restart_hint}` 重启 SITL"
        )


def check_sitl_profile_listeners(
    config: FleetConfig, configurations: Sequence[PlaneConfiguration], remote: RemoteExecutor, *,
    check_camera: bool = True,
) -> None:
    flight_ports = configured_sitl_ports(configurations)
    pod_ports = configured_sitl_pod_ports(configurations) if check_camera else []
    pod_tcp_ports = configured_sitl_pod_tcp_ports(configurations) if check_camera else []
    forward_ports = configured_sitl_pod_status_forward_ports(configurations) if check_camera else []
    conflicts = sorted(set(flight_ports) & set(pod_ports))
    if conflicts:
        raise FleetError(f"所选飞机预置的 SITL 飞控与吊舱 UDP 端口冲突: {conflicts}")
    conflicts = sorted(set(flight_ports) & set(forward_ports))
    if conflicts:
        raise FleetError(f"所选飞机预置的 SITL 飞控与导引头状态转发 UDP 端口冲突: {conflicts}")
    conflicts = sorted(set(pod_ports) & set(forward_ports))
    if conflicts:
        raise FleetError(f"所选飞机预置的 SITL 吊舱与导引头状态转发 UDP 端口冲突: {conflicts}")
    if not flight_ports and not pod_ports and not pod_tcp_ports and not forward_ports:
        return
    problems = []
    if flight_ports or pod_ports or forward_ports:
        sockets = remote.run(config.simulator, "ss -uln").stdout
        listening = {int(port) for port in re.findall(r":(\d+)\s", sockets)}
        missing_flight = sorted(set(flight_ports) - listening)
        missing_pod = sorted(set(pod_ports) - listening)
        missing_forward = sorted(set(forward_ports) - listening)
        if missing_flight:
            problems.append(f"未监听预置飞控 UDP 端口: {missing_flight}")
        if missing_pod:
            problems.append(f"未监听预置吊舱 UDP 端口: {missing_pod}")
        if missing_forward:
            problems.append(f"未监听预置导引头状态转发 UDP 端口: {missing_forward}")
    if pod_tcp_ports:
        tcp_sockets = remote.run(config.simulator, "ss -tln").stdout
        tcp_listening = {int(port) for port in re.findall(r":(\d+)\s", tcp_sockets)}
        missing_tcp = sorted(set(pod_tcp_ports) - tcp_listening)
        if missing_tcp:
            problems.append(f"未监听预置吊舱 TCP 端口: {missing_tcp}")
    if problems:
        raise FleetError(f"SITL 主机 {config.simulator.host} " + "；".join(problems))
    expected_pitch = configured_jielian_mount_pitch_deg(configurations) if check_camera else None
    if expected_pitch is not None:
        aircraft_ids = sitl_aircraft_ids_from_ports(flight_ports) if flight_ports else None
        check_sitl_jielian_mount_pitch(config, expected_pitch, remote, aircraft_ids=aircraft_ids)


def remote_ipv4_addresses(plane: Plane, remote: RemoteExecutor) -> set[str]:
    result = remote.run(plane, "ip -j -4 address show up")
    try:
        interfaces = json.loads(result.stdout)
        return {
            address["local"]
            for interface in interfaces
            if "UP" in interface["flags"] and "LOOPBACK" not in interface["flags"]
            for address in interface.get("addr_info", ())
            if address["family"] == "inet"
        }
    except (json.JSONDecodeError, KeyError, TypeError) as exc:
        raise FleetError(f"{plane.plane_id} 无法解析本机 IPv4 地址") from exc


def deployment_settings(path: str, text: str, local_addresses: set[str]) -> list[tuple[str, str, str]]:
    parser = configparser.ConfigParser(interpolation=None, delimiters=("=",), default_section="")
    parser.optionxform = str
    parser.SECTCRE = re.compile(r"\[(?P<header>[^\[\]]+)\]$")
    parser.read_string("\n".join(line.strip() for line in text.splitlines()), source=path)
    selected: list[tuple[str, str, str]] = []
    selected_ip: ipaddress.IPv4Address | None = None
    section_names = set()
    board_ips: set[ipaddress.IPv4Address] = set()
    pod_local_ip_counts: Counter[ipaddress.IPv4Address] = Counter()
    selected_pod_local_ip: ipaddress.IPv4Address | None = None
    groundstation_raw = ""
    for section in parser.sections():
        plane_id = section.strip()
        if not plane_id or re.search(r"[/\*?#$\s]", plane_id) or plane_id in section_names:
            raise FleetError(f"部署预置 {path} 的飞机 ID 无效或重复: [{section}]")
        section_names.add(plane_id)
        entry = parser[section]
        if plane_id == "groundstation":
            for key in entry:
                if key != "ip":
                    raise FleetError(f"部署预置 {path} 的 groundstation 不支持未知配置项: {key}")
            groundstation_raw = entry.get("ip", "").strip()
            continue
        try:
            board_ip = ipaddress.IPv4Address(entry.get("board_ip", ""))
        except ipaddress.AddressValueError as exc:
            raise FleetError(f"部署预置 {path} 的 [{plane_id}] 缺少有效 board_ip") from exc
        if board_ip in board_ips:
            raise FleetError(f"部署预置 {path} 的 board_ip 重复: {board_ip}")
        board_ips.add(board_ip)
        try:
            pod_local_ip = ipaddress.IPv4Address(entry.get("pod_local_ip", ""))
        except ipaddress.AddressValueError:
            pod_local_ip = None
        if pod_local_ip is not None:
            pod_local_ip_counts[pod_local_ip] += 1
        if "pod_status_forward_enabled" not in entry:
            pod_status_forward_enabled = "false"
        else:
            pod_status_forward_enabled = entry.get("pod_status_forward_enabled", "")
            if pod_status_forward_enabled not in {"true", "false"}:
                raise FleetError(
                    f"部署预置 {path} 的 [{plane_id}] pod_status_forward_enabled 须为 true 或 false"
                )
        pod_status_forward_url = entry.get("pod_status_forward_url", "")
        if pod_status_forward_enabled == "true":
            try:
                pod_status_forward_endpoint(pod_status_forward_url)
            except ValueError as exc:
                raise FleetError(
                    f"部署预置 {path} 的 [{plane_id}] 缺少有效 pod_status_forward_url"
                ) from exc
        fc_url = entry.get("fc_url", "")
        scheme, _, address = fc_url.partition("://")
        host_or_device, separator, port_or_baud = address.rpartition(":")
        if not separator or re.search(r"\s", fc_url) or not re.fullmatch(r"[0-9]+", port_or_baud):
            raise FleetError(f"部署预置 {path} 的 [{plane_id}] 缺少有效 fc_url")
        digits = port_or_baud.lstrip("0")
        number = int(digits) if 0 < len(digits) <= 10 else 0
        if scheme == "serial" and host_or_device.startswith("/") and 0 < number <= 2**31 - 1:
            flight_settings = [
                ("flight_control", "link_type", "serial"),
                ("flight_control", "serial_device", host_or_device),
                ("flight_control", "serial_baud", str(number)),
            ]
        elif (
            scheme in {"udp", "udpin", "udpout"}
            and (scheme != "udpout" or host_or_device)
            and not any(character in host_or_device for character in "/\\?#@")
            and 0 < number <= 65535
        ):
            flight_settings = [
                ("flight_control", "link_type", "udp"),
                ("flight_control", "udp_url", fc_url),
            ]
        else:
            raise FleetError(f"部署预置 {path} 的 [{plane_id}] 缺少有效 fc_url")
        if str(board_ip) not in local_addresses:
            continue
        if selected_ip is not None:
            raise FleetError(f"部署预置 {path} 中有多个飞机 ID 匹配本机 IPv4")
        selected_ip = board_ip
        selected_pod_local_ip = pod_local_ip
        selected = [
            ("communication", "plane_id", plane_id),
            ("system", "board_ip", str(board_ip)),
            *flight_settings,
            *(("camera", key, entry.get(key, "")) for key in ("pod_model", "pod_video_url", "pod_control_url")),
            ("camera", "pod_status_forward_enabled", pod_status_forward_enabled),
            ("camera", "pod_status_forward_url", pod_status_forward_url),
        ]
    connect_endpoints = []
    groundstation_ips: set[ipaddress.IPv4Address] = set()
    if groundstation_raw:
        for raw_item in groundstation_raw.split(","):
            item = raw_item.strip()
            if not item:
                raise FleetError(f"部署预置 {path} 的 groundstation.ip 包含空项: {groundstation_raw}")
            try:
                station_ip = ipaddress.IPv4Address(item)
            except ipaddress.AddressValueError as exc:
                raise FleetError(f"部署预置 {path} 的 groundstation.ip 无效: {item}") from exc
            if station_ip.packed[0] in (0, 127) or station_ip.packed[0] >= 224:
                raise FleetError(f"部署预置 {path} 的 groundstation.ip 须为单播 IPv4: {item}")
            if station_ip in groundstation_ips:
                raise FleetError(f"部署预置 {path} 的 groundstation.ip 重复: {item}")
            if station_ip in board_ips:
                raise FleetError(f"部署预置 {path} 的 groundstation.ip 与 board_ip 重复: {item}")
            groundstation_ips.add(station_ip)
            connect_endpoints.append(f"tcp/{station_ip}:7447")

    if selected_ip is None:
        raise FleetError(f"部署预置 {path} 未匹配本机 IPv4")
    usable_pod_local_ip = (
        selected_pod_local_ip is not None
        and str(selected_pod_local_ip) in local_addresses
        and selected_pod_local_ip not in board_ips
        and pod_local_ip_counts[selected_pod_local_ip] == 1
        and selected_pod_local_ip not in groundstation_ips
    )
    selected.append(("camera", "pod_local_ip", str(selected_pod_local_ip) if usable_pod_local_ip else ""))
    connect_endpoints.extend(f"tcp/{peer_ip}:7447" for peer_ip in sorted(board_ips - {selected_ip}))
    selected.extend([
        ("communication", "zenoh_listen", f"tcp/{selected_ip}:7447"),
        ("communication", "zenoh_connect", ",".join(connect_endpoints)),
    ])
    return selected


def bundle_config_file(bundle: Path, reference: str, key: str) -> Path:
    normalized = Path(os.path.normpath(reference))
    if Path(reference).is_absolute():
        raise FleetError(f"运行包 {key} 必须使用包内相对路径")
    target = (bundle / reference).resolve()
    if normalized.parts[:1] == ("..",) or not target.is_relative_to(bundle.resolve()):
        raise FleetError(f"运行包 {key} 解析后超出运行包目录")
    if normalized.parts[:1] == ("logs",) or target.relative_to(bundle.resolve()).parts[:1] == ("logs",):
        raise FleetError(f"运行包 {key} 不得引用保留的 logs 目录")
    if not target.is_file():
        raise FleetError(f"运行包 {key} 所引用的包内文件不存在: {reference}")
    return target


def read_bundle_config(plane: Plane, remote: RemoteExecutor, bundle: Path) -> PlaneConfiguration:
    """仅从完整运行包读取配置，用板端实际网卡匹配预置。"""
    parser = configparser.ConfigParser(interpolation=None)
    try:
        main = (bundle / PLANE_CONFIG).read_text(encoding="utf-8")
        parser.read_string(main, source=str(bundle / PLANE_CONFIG))
        profile = parser.get("deployment", "profile", fallback="").strip()
        if not profile:
            raise FleetError(f"运行包 {PLANE_CONFIG} 的 deployment.profile 缺失或为空")
        profile_file = bundle_config_file(bundle, profile, "deployment.profile")
        native_config = parser.get("communication", "zenoh_config_file", fallback="").strip()
        if native_config:
            bundle_config_file(bundle, native_config, "communication.zenoh_config_file")
        profile_text = profile_file.read_text(encoding="utf-8")
        addresses = remote_ipv4_addresses(plane, remote)
        settings = tuple(deployment_settings(str(profile_file), profile_text, addresses))
    except (configparser.Error, OSError, UnicodeError) as exc:
        raise FleetError(f"{plane.plane_id} 读取运行包配置失败: {exc}") from exc
    configuration = PlaneConfiguration(main, profile, profile_text, settings)
    validate_deployment_identity(plane, configuration)
    if parser.has_section("midcourse_algorithm"):
        raise FleetError(f"运行包 {PLANE_CONFIG} 不支持 [midcourse_algorithm] 章节，请使用独立算法配置文件")
    if parser.has_section("terminal_algorithm"):
        raise FleetError(f"运行包 {PLANE_CONFIG} 不支持 [terminal_algorithm] 章节，请使用独立算法配置文件")
    if parser.has_section("terminal_guidance"):
        raise FleetError(f"运行包 {PLANE_CONFIG} 不支持 [terminal_guidance] 章节，请使用 [px4_terminal] 与 midcourse.enter_on_handover")
    if parser.has_section("terminal_alg"):
        raise FleetError(f"运行包 {PLANE_CONFIG} 不支持 [terminal_alg] 章节，请使用 [onboard_terminal]")
    if parser.has_option("deployment", "gimbal_config_file"):
        raise FleetError(f"运行包 {PLANE_CONFIG} 不支持 deployment.gimbal_config_file，请使用 deployment.seeker_config_dir")
    algorithm_reference = configuration.get("midcourse", "algorithm_config_file", DEFAULT_MIDCOURSE_CONFIG).strip()
    if not algorithm_reference:
        raise FleetError(f"运行包 {PLANE_CONFIG} 的 midcourse.algorithm_config_file 不能为空")
    algorithm_file = bundle_config_file(bundle, algorithm_reference, "midcourse.algorithm_config_file")
    algorithm_parser = configparser.ConfigParser(
        interpolation=None, delimiters=("=",), inline_comment_prefixes=("#", ";")
    )
    try:
        algorithm_parser.read_string(algorithm_file.read_text(encoding="utf-8-sig"), source=str(algorithm_file))
    except (configparser.Error, OSError, UnicodeError) as exc:
        raise FleetError(f"读取中制导算法参数文件失败: {exc}") from exc
    if not algorithm_parser.has_section("midcourse_algorithm"):
        raise FleetError("中制导算法参数文件缺少 [midcourse_algorithm] 章节")
    guidance_mode = parser.get("anti-uav", "guidance_mode", fallback="midcourse_px4_terminal").strip()
    if guidance_mode not in {"midcourse_px4_terminal", "midcourse_e2e", "midcourse_onboard_terminal", "e2e"}:
        raise FleetError(
            f"运行包 {PLANE_CONFIG} 的 anti-uav.guidance_mode 非法: {guidance_mode}"
            "（仅允许 midcourse_px4_terminal、midcourse_e2e、midcourse_onboard_terminal 或 e2e）"
        )
    e2e_config_reference = parser.get("e2e", "config_file", fallback=DEFAULT_E2E_CONFIG).strip()
    if guidance_mode in {"e2e", "midcourse_e2e"} or parser.has_option("e2e", "config_file"):
        if not e2e_config_reference:
            raise FleetError(f"运行包 {PLANE_CONFIG} 的 e2e.config_file 不能为空")
        e2e_file = bundle_config_file(bundle, e2e_config_reference, "e2e.config_file")
        e2e_parser = configparser.ConfigParser(
            interpolation=None, delimiters=("=",), inline_comment_prefixes=("#", ";")
        )
        try:
            e2e_parser.read_string(e2e_file.read_text(encoding="utf-8-sig"), source=str(e2e_file))
        except (configparser.Error, OSError, UnicodeError) as exc:
            raise FleetError(f"读取端到端算法参数文件失败: {exc}") from exc
        if not e2e_parser.has_section("e2e"):
            raise FleetError(f"端到端算法参数文件 {e2e_config_reference} 缺少 [e2e] 章节")
    if parser.has_option("onboard_terminal", "algorithm_config_file"):
        raise FleetError(
            f"运行包 {PLANE_CONFIG} 不支持 onboard_terminal.algorithm_config_file，请使用 onboard_terminal.config_dir"
        )
    terminal_config_dir = parser.get("onboard_terminal", "config_dir", fallback=DEFAULT_TERMINAL_CONFIG_DIR).strip()
    if guidance_mode == "midcourse_onboard_terminal" or parser.has_option("onboard_terminal", "config_dir"):
        if not terminal_config_dir:
            raise FleetError(f"运行包 {PLANE_CONFIG} 的 onboard_terminal.config_dir 不能为空")
        pod_model = configuration.get("camera", "pod_model")
        if pod_model == "jielian_a2416a":
            terminal_candidates = (TERMINAL_STRAPDOWN_INI,)
        elif pod_model in {"aisheng-d75", "aisheng-d65", "zhongke_d80"}:
            terminal_candidates = (TERMINAL_GIMBAL_INI,)
        elif guidance_mode == "midcourse_onboard_terminal":
            raise FleetError(
                f"运行包 {PLANE_CONFIG} 启用 midcourse_onboard_terminal 时不支持该 pod_model: {pod_model or '<空>'}"
            )
        else:
            terminal_candidates = (TERMINAL_STRAPDOWN_INI, TERMINAL_GIMBAL_INI)
        for ini_name in terminal_candidates:
            terminal_reference = f"{terminal_config_dir.rstrip('/')}/{ini_name}"
            terminal_file = bundle_config_file(bundle, terminal_reference, "onboard_terminal.config_dir")
            terminal_parser = configparser.ConfigParser(
                interpolation=None, delimiters=("=",), inline_comment_prefixes=("#", ";")
            )
            try:
                terminal_parser.read_string(
                    terminal_file.read_text(encoding="utf-8-sig"), source=str(terminal_file)
                )
            except (configparser.Error, OSError, UnicodeError) as exc:
                raise FleetError(f"读取机载末制导算法参数文件失败: {exc}") from exc
            if not terminal_parser.has_section("terminal_algorithm"):
                raise FleetError(f"机载末制导算法参数文件 {terminal_reference} 缺少 [terminal_algorithm] 章节")
    if configuration.get("camera", "pod_model") in {"aisheng-d75", "aisheng-d65", "zhongke_d80"}:
        seeker_dir = configuration.get("deployment", "seeker_config_dir").strip()
        if not seeker_dir:
            raise FleetError(f"运行包 {PLANE_CONFIG} 的 deployment.seeker_config_dir 缺失或为空")
        pod_model = configuration.get("camera", "pod_model")
        seeker_reference = f"{seeker_dir.rstrip('/')}/{pod_model}.ini"
        seeker_file = bundle_config_file(bundle, seeker_reference, "deployment.seeker_config_dir")
        seeker_parser = configparser.ConfigParser(
            interpolation=None, delimiters=("=",), inline_comment_prefixes=("#", ";")
        )
        try:
            seeker_parser.read_string(seeker_file.read_text(encoding="utf-8-sig"), source=str(seeker_file))
        except (configparser.Error, OSError, UnicodeError) as exc:
            raise FleetError(f"读取导引头参数文件失败: {exc}") from exc
        if not seeker_parser.has_section("seeker"):
            raise FleetError(f"导引头参数文件 {seeker_reference} 缺少 [seeker] 章节")
    elif configuration.get("camera", "pod_model") == "jielian_a2416a":
        seeker_dir = configuration.get("deployment", "seeker_config_dir").strip()
        if not seeker_dir:
            raise FleetError(f"运行包 {PLANE_CONFIG} 的 deployment.seeker_config_dir 缺失或为空")
        jielian_pitch = read_jielian_mount_pitch_deg(bundle, seeker_dir)
        configuration = dataclasses.replace(configuration, jielian_mount_pitch_deg=jielian_pitch)
    return configuration


def resolve_log_dir(args: argparse.Namespace) -> Path:
    log_dir = getattr(args, "log_dir", None)
    return log_dir if log_dir is not None else LOG_DIR


def prepare_plane_deployment(
    plane: Plane, bundle: Path, remote: RemoteExecutor, stage_dir: Path, simulator_host: str
) -> PlaneDeployment:
    problems = bundle_problems(bundle)
    if problems:
        raise FleetError("运行包不完整: " + ", ".join(problems))
    configuration = configure_plane(read_bundle_config(plane, remote, bundle), plane, simulator_host)
    directory = stage_dir / (plane.plane_id + ".deployment")
    shutil.copytree(bundle, directory)
    profile_file = bundle_config_file(directory, configuration.profile_path, "deployment.profile")
    native_config = configuration.get("communication", "zenoh_config_file").strip()
    if native_config:
        bundle_config_file(directory, native_config, "communication.zenoh_config_file")
    profile_file.write_text(configuration.profile_text, encoding="utf-8")
    return PlaneDeployment(directory, configuration)


def set_deployment_main_value(
    deployment: PlaneDeployment, section: str, key: str, value: str
) -> PlaneDeployment:
    """只改写本次部署副本的主配置，不改变随包默认值。"""
    main = set_ini_value(deployment.configuration.main, section, key, value)
    path = deployment.directory / PLANE_CONFIG
    path.write_text(main, encoding="utf-8")
    configuration = dataclasses.replace(deployment.configuration, main=main)
    return dataclasses.replace(deployment, configuration=configuration)


def backup_plane_runtime(plane: Plane, remote: RemoteExecutor, run_id: str) -> str:
    backup = plane.runtime_dir + ".backup-" + run_id
    runtime = shlex.quote(plane.runtime_dir)
    remote.run(
        plane,
        f"mkdir -p {shlex.quote(backup)} && "
        f"if [ -d {runtime} ]; then rsync -a --exclude=/logs/ "
        f"{shlex.quote(plane.runtime_dir + '/')} {shlex.quote(backup + '/')}; fi",
        timeout=60,
    )
    return backup


def deploy_plane_bundle(plane: Plane, deployment: PlaneDeployment, remote: RemoteExecutor) -> None:
    """全量替换完整运行目录，仅保留既有日志及 core 文件。"""
    validate_deployment_identity(plane, deployment.configuration)
    remote.run(plane, f"mkdir -p {shlex.quote(plane.runtime_dir)}")
    print(f"[sync] {plane.plane_id} -> {plane.host}:{plane.runtime_dir}")
    remote.rsync_to(
        plane, str(deployment.directory) + "/", plane.runtime_dir.rstrip("/") + "/",
        extra=("--delete", "--exclude=/logs/"),
    )


def check_remote_dependencies(plane: Plane, remote: RemoteExecutor) -> None:
    runtime = shlex.quote(plane.runtime_dir)
    script = (
        f"cd {runtime} && missing=0; "
        "for target in ./plane; do "
        "[ -e \"$target\" ] || continue; "
        "unresolved=$(ldd \"$target\" 2>/dev/null | awk '/not found/ {print $1}'); "
        "if [ -n \"$unresolved\" ]; then "
        "printf '%s: 缺少 %s\\n' \"$target\" \"$(printf '%s' \"$unresolved\" | tr '\\n' ' ')\"; missing=1; fi; "
        "done; if [ \"$missing\" -ne 0 ]; then exit \"$missing\"; fi; ./plane --deps-check"
    )
    result = remote.run(plane, script, timeout=20, check=False)
    if result.returncode != 0:
        raise FleetError(
            f"{plane.plane_id} 运行包依赖检查失败，未启动程序:\n{sanitize_output(result.stdout).strip()}"
        )
    print(f"[deps] {plane.plane_id}: 运行库与程序依赖自检通过")


def start_plane(plane: Plane, remote: RemoteExecutor) -> None:
    runtime = shlex.quote(plane.runtime_dir)
    log_dir = "logs"
    script = (
        f"cd {runtime} && mkdir -p {shlex.quote(log_dir)} && "
        "command -v setsid >/dev/null && "
        f"setsid -f ./runplane.sh . >{shlex.quote(log_dir + '/plane.stdout.log')} 2>&1 </dev/null && "
        "printf 'launcher detached\\n'"
    )
    print(f"[start] {plane.plane_id}")
    result = remote.run(plane, script, timeout=10)
    print(f"[{plane.plane_id}] {result.stdout.strip()}")


def read_plane_logs(plane: Plane, remote: RemoteExecutor) -> str:
    base = f"{plane.runtime_dir}/logs"
    script = (
        f"for file in {shlex.quote(base + '/plane.stdout.log')} {shlex.quote(base + '/plane.log')}; do "
        "if [ -f \"$file\" ]; then printf '\\n===== %s =====\\n' \"$file\"; tail -n 5000 \"$file\"; fi; done"
    )
    return sanitize_output(remote.run(plane, script, timeout=10, check=False).stdout)


def analyze_plane(plane: Plane, peers: Sequence[Plane], text: str) -> PlaneResult:
    result = PlaneResult(plane_id=plane.plane_id, host=plane.host)
    # 两个日志文件可能重复或跨运行保留历史；只采信最新启动之后的状态变更。
    records = [(match.group(1), line) for line in text.splitlines() if (match := LOG_TIME_RE.match(line))]
    latest_start = max(
        (
            timestamp
            for timestamp, line in records
            if "plane 程序启动:" in line or "plane 启动:" in line
        ),
        default="",
    )
    current = sorted(
        ((timestamp, line) for timestamp, line in records if timestamp >= latest_start),
        key=lambda record: record[0],
    )
    current_text = "\n".join(line for _, line in current) if latest_start else text
    result.flight_connected = "飞控系统已接入" in current_text or "飞控连接建立" in current_text
    result.peer_online = {peer.plane_id: False for peer in peers if peer != plane}
    for _, line in current:
        if match := PEER_LINK_RE.search(line):
            status, peer_id = match.groups()
            if peer_id in result.peer_online:
                result.peer_online[peer_id] = status == "上线"
    result.errors = [
        line.strip()
        for line in current_text.splitlines()
        if "[错误]" in line
        or "[严重]" in line
        or "[error]" in line.lower()
        or "错误:" in line
        or "error while loading shared libraries" in line
        or "检测到致命错误" in line
        or "[fatal]" in line.lower()
    ][-30:]
    result.process_running = False
    return result


def verify_planes(
    config: FleetConfig,
    planes: Sequence[Plane],
    run_id: str,
    remote: RemoteExecutor,
    run_dir: Path,
) -> list[PlaneResult]:
    deadline = time.monotonic() + config.verify_timeout_s
    last_events: dict[str, set[str]] = {plane.plane_id: set() for plane in planes}
    latest_logs: dict[str, str] = {}
    results: list[PlaneResult] = []
    while time.monotonic() < deadline:
        results = []
        all_passed = True
        for plane in planes:
            text = read_plane_logs(plane, remote)
            latest_logs[plane.plane_id] = text
            result = analyze_plane(plane, planes, text)
            running = remote.run(plane, "pgrep -x plane >/dev/null 2>&1", timeout=10, check=False)
            result.process_running = running.returncode == 0
            results.append(result)

            events = set()
            if result.process_running:
                events.add("process")
            if "Zenoh 已上线" in text:
                events.add("zenoh")
            if result.flight_connected:
                events.add("flight")
            for peer_id, online in result.peer_online.items():
                if online:
                    events.add("peer:" + peer_id)
            for event in sorted(events - last_events[plane.plane_id]):
                print(f"[verify] {plane.plane_id}: {event}")
            last_events[plane.plane_id] = events

            peers_ok = all(result.peer_online.values())
            all_passed = all_passed and result.process_running and result.flight_connected and peers_ok
        if all_passed:
            break
        time.sleep(1)

    for plane in planes:
        (run_dir / f"{plane.plane_id}.log").write_text(latest_logs.get(plane.plane_id, ""), encoding="utf-8")
    return results


def write_report(
    run_dir: Path,
    run_id: str,
    planes: Sequence[Plane],
    endpoints: EndpointSet | None,
    results: Sequence[PlaneResult],
) -> None:
    report = {
        "run_id": run_id,
        "time": now_shanghai().isoformat(),
        "planes": [
            dataclasses.asdict(result)
            | {
                "passed": result.process_running
                and result.flight_connected
                and all(result.peer_online.values())
            }
            for result in results
        ],
        "endpoints": dataclasses.asdict(endpoints) if endpoints else None,
    }
    (run_dir / "report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    lines = [f"# 多机测试报告 {run_id}", "", "| 接收方 | 进程 | 飞控 | " + " | ".join(p.plane_id for p in planes) + " |", "| --- | --- | --- | " + " | ".join("---" for _ in planes) + " |"]
    by_id = {result.plane_id: result for result in results}
    for plane in planes:
        result = by_id[plane.plane_id]
        cells = []
        for source in planes:
            if source == plane:
                cells.append("—")
            else:
                online = result.peer_online.get(source.plane_id, False)
                cells.append("在线" if online else "离线或未发现")
        lines.append(
            f"| {plane.plane_id} | {'通过' if result.process_running else '失败'} | "
            f"{'通过' if result.flight_connected else '失败'} | " + " | ".join(cells) + " |"
        )
    lines.extend(["", "## 日志错误摘要", ""])
    for result in results:
        lines.append(f"### {result.plane_id}")
        lines.append("")
        if result.errors:
            lines.extend(f"- `{line}`" for line in result.errors)
        else:
            lines.append("- 未发现 error/fatal 日志。")
        lines.append("")
    (run_dir / "report.md").write_text("\n".join(lines), encoding="utf-8")


def command_preflight(args: argparse.Namespace, config: FleetConfig, remote: RemoteExecutor) -> int:
    planes = selected_planes_from_args(config, args)
    preflight(config, planes, remote)
    problems = bundle_problems(ROOT / "output" / "plane")
    if problems:
        print("[preflight] 本地运行包不完整，执行 test 时将自动编译: " + ", ".join(problems))
    else:
        print("[preflight] 本地运行包完整")
    print(f"[preflight] 通过：可使用 {len(planes)} 架飞机")
    return 0


def presence_event_counts(text: str, peer_id: str) -> tuple[int, int]:
    events = [status for status, peer in PEER_LINK_RE.findall(text) if peer == peer_id]
    return events.count("上线"), events.count("下线")


def command_test_presence(args: argparse.Namespace, config: FleetConfig, remote: RemoteExecutor) -> int:
    planes = selected_planes_from_args(config, args)
    if len(planes) != 2:
        raise FleetError("test-presence 当前要求选中 2 架飞机（例如 --count 2 或 --planes uav1,uav2）")
    run_id = new_run_id()
    run_dir = resolve_log_dir(args) / run_id
    run_dir.mkdir(parents=True, exist_ok=False)
    report = {"run_id": run_id, "status": "running", "checks": [], "backups": {}, "flight_or_task_commands_sent": False}
    print(f"[run] 上下线验证 run_id={run_id}, 证据目录={run_dir}", flush=True)

    def save_report() -> None:
        (run_dir / "presence-report.json").write_text(
            json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
        )

    def passed(name: str) -> None:
        report["checks"].append({"name": name, "status": "passed"})
        save_report()
        print(f"[presence] 通过: {name}", flush=True)

    def snapshot(plane: Plane, stage: str) -> str:
        path = f"{plane.runtime_dir}/logs/plane.stdout.log"
        result = remote.run(plane, f"cat {shlex.quote(path)}", timeout=15, check=False)
        text = sanitize_output(result.stdout)
        (run_dir / f"{stage}-{plane.plane_id}.log").write_text(text, encoding="utf-8")
        return text

    def running(plane: Plane) -> bool:
        return remote.run(plane, "pgrep -x plane >/dev/null", timeout=10, check=False).returncode == 0

    def wait_for_counts(observer: Plane, peer: Plane, expected: tuple[int, int], stage: str) -> None:
        deadline = time.monotonic() + config.verify_timeout_s
        while time.monotonic() < deadline:
            text = snapshot(observer, stage)
            if not running(observer):
                raise FleetError(f"{stage}: {observer.plane_id} 意外退出")
            counts = presence_event_counts(text, peer.plane_id)
            if counts == expected:
                passed(f"{stage}: {observer.plane_id} 观察 {peer.plane_id}, 上线/下线次数={counts}")
                return
            if any(actual > wanted for actual, wanted in zip(counts, expected)):
                raise FleetError(f"{stage}: 出现重复上下线日志: {counts}, 期望 {expected}")
            time.sleep(0.5)
        raise FleetError(f"{stage}: {observer.plane_id} 未观察到 {peer.plane_id} 的预期变化 {expected}")

    def quiet_window(stage: str, seconds: int) -> None:
        before = {plane.plane_id: snapshot(plane, stage + "-before") for plane in planes}
        time.sleep(seconds)
        for observer in planes:
            peer = next(plane for plane in planes if plane != observer)
            text = snapshot(observer, stage)
            if not running(observer) or "系统就绪" not in text:
                raise FleetError(f"{stage}: {observer.plane_id} 未保持运行")
            if "他机状态更新:" in text:
                raise FleetError(f"{stage}: {observer.plane_id} 仍逐条打印位置更新")
            if presence_event_counts(text, peer.plane_id) != presence_event_counts(before[observer.plane_id], peer.plane_id):
                raise FleetError(f"{stage}: {observer.plane_id} 稳定运行期间出现额外上下线日志")
            if PEER_LINK_RE.search(text) is None:
                raise FleetError(f"{stage}: {observer.plane_id} 缺少友机发现日志")
            if re.search(r"他机(?:上线|下线):\s*" + re.escape(observer.plane_id) + r"(?:\s|$)", text):
                raise FleetError(f"{stage}: {observer.plane_id} 把自身打印为友机")
            result = analyze_plane(observer, planes, text)
            if result.errors or not all(result.peer_online.values()):
                raise FleetError(f"{stage}: {observer.plane_id} 存在错误或未感知友机在线: {result.errors}")
            if not result.flight_connected:
                raise FleetError(f"{stage}: {observer.plane_id} 尚未建立飞控连接")
        passed(f"{stage}: 双机稳定运行 {seconds}s，仅打印上下线，无位置更新日志")

    def restart_cycle(victim: Plane, observer: Plane, *, abrupt: bool) -> None:
        stage = ("crash" if abrupt else "stop") + "-" + victim.plane_id
        online, offline = presence_event_counts(snapshot(observer, stage + "-baseline"), victim.plane_id)
        try:
            if abrupt:
                # 只终止本次已部署运行目录中的进程，不操作其他板卡或仿真环境。
                runtime = shlex.quote(victim.runtime_dir)
                remote.run(victim, f'for pid in $(pgrep -x plane); do '
                           f'[ "$(readlink /proc/$pid/exe)" = {runtime}/plane ] || exit 2; '
                           'kill -KILL "$pid"; done', timeout=10)
            else:
                stop_planes((victim,), remote)
            stopped_deadline = time.monotonic() + 5
            while running(victim):
                if time.monotonic() >= stopped_deadline:
                    raise FleetError(f"{stage}: 进程未停止")
                time.sleep(0.2)
            wait_for_counts(observer, victim, (online, offline + 1), stage + "-offline")
            time.sleep(2)
            if presence_event_counts(snapshot(observer, stage + "-offline-held"), victim.plane_id) != (online, offline + 1):
                raise FleetError(f"{stage}: 离线期间重复打印日志")
        finally:
            if not running(victim):
                start_plane(victim, remote)
        wait_for_counts(observer, victim, (online + 1, offline + 1), stage + "-recovered")
        # 重启节点应通过 history 发现先上线的观察节点。
        wait_for_counts(victim, observer, (1, 0), stage + "-history")

    try:
        preflight(config, planes, remote, include_simulator=False)
        bundle = ensure_bundle()
        with tempfile.TemporaryDirectory(prefix=f"fleet-deploy-{run_id}-") as staging_root:
            stage_dir = Path(staging_root)
            deployments = {
                plane.plane_id: prepare_plane_deployment(plane, bundle, remote, stage_dir, config.simulator.host)
                for plane in planes
            }
            check_sitl_profile_listeners(config, tuple(item.configuration for item in deployments.values()), remote)
            for plane in planes:
                report["backups"][plane.plane_id] = backup_plane_runtime(plane, remote, run_id)
            save_report()
            stop_planes(planes, remote)
            expected_sha = hashlib.sha256((bundle / "plane").read_bytes()).hexdigest()
            for plane in planes:
                deploy_plane_bundle(plane, deployments[plane.plane_id], remote)
                check_remote_dependencies(plane, remote)
                deps = remote.run(plane, f"cd {shlex.quote(plane.runtime_dir)} && sha256sum plane && ./plane --deps-check")
                (run_dir / f"{plane.plane_id}.deps.log").write_text(deps.stdout, encoding="utf-8")
                if expected_sha not in deps.stdout:
                    raise FleetError(f"{plane.plane_id} 程序校验值不匹配")
        passed("双机部署校验及依赖自检")
        for plane in planes:
            start_plane(plane, remote)
        wait_for_counts(planes[0], planes[1], (1, 0), f"initial-{planes[0].plane_id}")
        wait_for_counts(planes[1], planes[0], (1, 0), f"initial-{planes[1].plane_id}")
        quiet_window("initial-quiet", 10)
        restart_cycle(planes[1], planes[0], abrupt=False)
        restart_cycle(planes[0], planes[1], abrupt=False)
        restart_cycle(planes[1], planes[0], abrupt=True)
        quiet_window("final-quiet", 10)
        report["status"] = "passed"
        report["binary_sha256"] = expected_sha
        save_report()
        print(f"[result] 上下线及安静日志验证通过；双机保持运行。报告: {run_dir / 'presence-report.json'}", flush=True)
        return 0
    except (FleetError, OSError, configparser.Error) as exc:
        report["status"] = "failed"
        report["error"] = str(exc)
        save_report()
        for plane in planes:
            snapshot(plane, "failure")
        raise FleetError(f"上下线验证失败: {exc}；证据目录: {run_dir}") from exc


def agent_info_log_payloads(text: str, marker: str) -> list[dict[str, object]]:
    return [json.loads(item) for item in re.findall(re.escape(marker) + r": (\{[^\n]*\})", text)]


def gcs_link_transition_sequence(text: str) -> list[str]:
    return re.findall(r"地面站链路状态: (已连接|已断开)", text)


def valid_gcs_link_transition_sequence(transitions: Sequence[str]) -> bool:
    if not transitions or transitions[0] != "已连接":
        return False
    return all(previous != current for previous, current in zip(transitions, transitions[1:]))


def select_gcs_loopback_endpoint(plane: Plane, remote: RemoteExecutor) -> str:
    script = (
        "import socket; "
        "s=socket.socket(socket.AF_INET,socket.SOCK_STREAM); "
        "s.bind(('127.0.0.1',0)); print(s.getsockname()[1]); s.close()"
    )
    result = remote.run(plane, "python3 -c " + shlex.quote(script))
    try:
        port = int(result.stdout.strip())
    except ValueError as exc:
        raise FleetError("无法为 AgentInfo 测试选择本地 TCP 监听端口") from exc
    if not 0 < port <= 65535:
        raise FleetError("AgentInfo 测试的本地 TCP 监听端口无效")
    return f"tcp/127.0.0.1:{port}"


def agent_info_transport_options(
    stage: str, plane_endpoint: str, station_endpoint: str, *, second_station: bool = False
) -> list[str]:
    _ = stage
    if second_station:
        return ["--connect", f"{station_endpoint},{plane_endpoint}"]
    return ["--listen", station_endpoint, "--connect", plane_endpoint]


def midcourse_gcs_connect_options(plane_endpoint: str, zenoh_config_path: str = "") -> list[str]:
    options = ["--connect", plane_endpoint]
    if zenoh_config_path:
        options += ["--zenoh-config", zenoh_config_path]
    return options


def command_test_agent_info(args: argparse.Namespace, config: FleetConfig, remote: RemoteExecutor) -> int:
    planes = selected_planes_from_args(config, args)
    if len(planes) != 1:
        raise FleetError("test-agent-info 当前要求选中 1 架飞机（例如 --count 1 或 --planes uav2）")
    plane = planes[0]
    preflight(config, planes, remote, include_simulator=False)
    bundle = ensure_bundle()
    gcs_binary = BUILD_DIR / "gcs_sim"
    if not gcs_binary.is_file():
        raise FleetError(f"缺少 {gcs_binary}，请先完成构建")
    agent_info_test_binary = BUILD_DIR / "agent_info_test"
    if not agent_info_test_binary.is_file():
        raise FleetError(f"缺少 {agent_info_test_binary}，请先完成构建")
    run_id = new_run_id()
    run_dir = resolve_log_dir(args) / run_id
    run_dir.mkdir(parents=True, exist_ok=False)
    runtime = shlex.quote(plane.runtime_dir)
    test_dir = f"/tmp/plane-agent-info-{run_id}"
    report_path = run_dir / "agent-info-report.json"
    station_a = f"fleet-gcs-a-{run_id}"
    station_b = f"fleet-gcs-b-{run_id}"
    link_probe_track_id = f"agent-info-link-probe-{run_id}"
    station_endpoint = ""
    zenoh_config_path = ""
    report = {"run_id": run_id, "status": "running", "checks": [], "plane": plane.plane_id,
              "host": plane.host, "flight_or_task_commands_sent": False,
              "link_probe_business_message_sent": False}

    def save() -> None:
        report_path.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    def passed(name: str) -> None:
        report["checks"].append({"name": name, "status": "passed"})
        save()
        print(f"[agent-info] 通过: {name}", flush=True)

    def gcs_text(stage: str) -> str:
        text = sanitize_output(remote.run(plane, f"cat {shlex.quote(test_dir + '/' + stage + '.log')}",
                                          check=False, timeout=10).stdout)
        (run_dir / f"gcs-{stage}.log").write_text(text, encoding="utf-8")
        return text

    def wait_gcs(stage: str) -> tuple[int, str]:
        deadline = time.monotonic() + 20
        status_path = shlex.quote(test_dir + "/" + stage + ".status")
        while time.monotonic() < deadline:
            result = remote.run(plane, f"cat {status_path} 2>/dev/null", check=False, timeout=10)
            if result.returncode == 0 and result.stdout.strip():
                return int(result.stdout.strip()), gcs_text(stage)
            time.sleep(0.2)
        raise FleetError(f"gcs_sim {stage} 未按时退出")

    def wait_gcs_log(stage: str, ready: Callable[[str], bool]) -> None:
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            if ready(gcs_text(stage)):
                return
            time.sleep(0.2)
        raise FleetError(f"gcs_sim {stage} 未就绪，详见 {run_dir / ('gcs-' + stage + '.log')}")

    def launch_gcs(stage: str, *, query: str = "", seconds: int = 2,
                   presence: bool = True, sender_id: str = station_a, agent_id: str | None = None,
                   gcs_target_id: str = "", control_settle_ms: int = 0) -> None:
        options = ["--plane-id", plane.plane_id, "--sender-id", sender_id, "--board-ip", plane.host,
                   "--listen-seconds", str(seconds), "--query-timeout-ms", "1500",
                   "--no-radar-udp"]
        if zenoh_config_path:
            options += ["--zenoh-config", zenoh_config_path]
        options += agent_info_transport_options(
            stage, f"tcp/{plane.host}:7447", station_endpoint, second_station=sender_id == station_b
        )
        if query:
            options += ["--query", query]
        if agent_id is not None:
            options += ["--agent-id", agent_id]
        if not presence:
            options += ["--no-presence"]
        if gcs_target_id:
            options += ["--send-gcs-target", gcs_target_id]
        if control_settle_ms > 0:
            options += ["--control-settle-ms", str(control_settle_ms)]
        log = shlex.quote(test_dir + "/" + stage + ".log")
        status = shlex.quote(test_dir + "/" + stage + ".status")
        command = (f"LD_LIBRARY_PATH={shlex.quote(plane.runtime_dir + '/lib')} "
                   f"{shlex.quote(test_dir + '/gcs_sim')} {shlex.join(options)} >{log} 2>&1; "
                   f"printf '%s\\n' \"$?\" >{status}")
        remote.run(plane, f"setsid -f bash -c {shlex.quote(command)} </dev/null >/dev/null 2>&1", timeout=10)

    def verify_gcs(stage: str, *, push_count: int, reply: dict[str, object] | None = None,
                   peer: dict[str, object] | None = None, allow_extra_pushes: bool = False) -> str:
        code, text = wait_gcs(stage)
        log_path = run_dir / ("gcs-" + stage + ".log")
        if code != 0:
            raise FleetError(f"{stage}: gcs_sim 返回 {code}，详见 {log_path}")
        pushes = agent_info_log_payloads(text, "收到 AgentInfo")
        plane_pushes = [item for item in pushes if item.get("agentId") == plane.plane_id]
        count_matches = len(plane_pushes) >= push_count if allow_extra_pushes else len(plane_pushes) == push_count
        if not count_matches or any(item != expected for item in plane_pushes):
            raise FleetError(f"{stage}: 机载 AgentInfo 上报数量或内容错误，期望 {push_count} 次，详见 {log_path}")
        replies = agent_info_log_payloads(text, "AgentInfo 查询成功")
        if replies != ([reply] if reply is not None else []):
            raise FleetError(f"{stage}: AgentInfo 查询结果不匹配，详见 {log_path}")
        if peer is not None and peer not in pushes:
            raise FleetError(f"{stage}: 未收到对端地面站的 AgentInfo，详见 {log_path}")
        count_text = f"至少 {push_count}" if allow_extra_pushes else str(push_count)
        passed(f"{stage}: 机载上报 {count_text} 次，AgentInfo 检查通过")
        return text

    try:
        with tempfile.TemporaryDirectory(prefix=f"fleet-deploy-{run_id}-") as staging_root:
            deployment = prepare_plane_deployment(plane, bundle, remote, Path(staging_root), config.simulator.host)
            rendered = deployment.configuration
            zenoh_config_ref = rendered.get("communication", "zenoh_config_file", "").strip()
            if zenoh_config_ref:
                zenoh_config_path = f"{plane.runtime_dir}/{zenoh_config_ref}"
            check_sitl_profile_listeners(config, (rendered,), remote)
            station_endpoint = select_gcs_loopback_endpoint(plane, remote)
            report["地面站本地端点"] = station_endpoint
            is_sim = (
                rendered.get("flight_control", "link_type") == "udp"
                and is_sitl_port(endpoint_port(rendered.get("flight_control", "udp_url")))
            )
            expected = {"agentId": plane.plane_id, "agentType": "Vehicle", "boardIp": rendered.get("system", "board_ip"),
                        "videoUrl": rendered.get("camera", "pod_video_url"), "isSim": is_sim}
            stations = {
                agent_id: {"agentId": agent_id, "agentType": "GroundStation", "boardIp": plane.host,
                           "videoUrl": "", "isSim": True}
                for agent_id in (station_a, station_b)
            }
            report["expected"] = expected
            report["stations"] = list(stations.values())
            report["backup"] = backup_plane_runtime(plane, remote, run_id)
            save()
            stop_planes(planes, remote)
            deploy_plane_bundle(plane, deployment, remote)
        remote.run(plane, f"mkdir -p {shlex.quote(test_dir)}")
        remote.rsync_to(plane, gcs_binary, test_dir + "/gcs_sim")
        remote.rsync_to(plane, agent_info_test_binary, test_dir + "/agent_info_test")
        check_remote_dependencies(plane, remote)
        expected_sha = hashlib.sha256((bundle / "plane").read_bytes()).hexdigest()
        deps = remote.run(plane, f"cd {runtime} && sha256sum plane && ./plane --deps-check")
        (run_dir / "deps.log").write_text(deps.stdout, encoding="utf-8")
        if expected_sha not in deps.stdout:
            raise FleetError("板端二进制校验值不匹配")
        report["binary_sha256"] = expected_sha
        passed("一号机部署校验及依赖自检")
        isolated_test = remote.run(
            plane,
            f"LD_LIBRARY_PATH={shlex.quote(plane.runtime_dir + '/lib')} "
            f"{shlex.quote(test_dir + '/agent_info_test')}",
            timeout=60,
        )
        (run_dir / "agent-info-arm64-test.log").write_text(
            sanitize_output(isolated_test.stdout), encoding="utf-8"
        )
        report["arm64_agent_info_test"] = True
        passed("板端 ARM64 地面站 liveliness 隔离测试通过")
        launch_gcs("startup", seconds=5)
        wait_gcs_log("startup", lambda text: "地面站订阅已就绪" in text)
        start_plane(plane, remote)
        verify_gcs("startup", push_count=1)
        time.sleep(1)
        launch_gcs("station-online", query="AgentInfo", seconds=8)
        wait_gcs_log("station-online", lambda text: expected in agent_info_log_payloads(text, "收到 AgentInfo"))
        launch_gcs("second-station", query="AgentInfo", sender_id=station_b, agent_id=station_a)
        verify_gcs("second-station", push_count=1, reply=stations[station_a], peer=stations[station_a])
        verify_gcs("station-online", push_count=2, reply=expected, peer=stations[station_b], allow_extra_pushes=True)
        time.sleep(1)
        launch_gcs("station-reonline", query="AgentInfo")
        reconnect_log = verify_gcs("station-reonline", push_count=1, reply=expected)
        time.sleep(1)
        launch_gcs("message-without-token", presence=False, seconds=1,
                   gcs_target_id=link_probe_track_id, control_settle_ms=500)
        message_probe_log = verify_gcs("message-without-token", push_count=0)
        if "已发送 GCS 目标" not in message_probe_log:
            raise FleetError("无存活标记的业务报文未实际发送")
        report["link_probe_business_message_sent"] = True
        passed("无地面站存活标记时合法业务报文不拉起链路")
        launch_gcs("query-only", query="AgentInfo", seconds=1, presence=False)
        verify_gcs("query-only", push_count=0, reply=expected)
        launch_gcs("missing-agent", query="AgentInfo", seconds=0, presence=False,
                   agent_id="agent-info-nonexistent-" + run_id)
        code, text = wait_gcs("missing-agent")
        if code == 0 or "查询失败" not in text or "查询成功" in text:
            raise FleetError("不存在的 Agent 未明确返回查询失败")
        passed("不存在的 Agent 明确返回无响应或超时")
        launch_gcs("unsupported-type", query="VehicleState", seconds=0, presence=False)
        code, text = wait_gcs("unsupported-type")
        if code == 0 or "不支持的查询类型" not in text:
            raise FleetError("不支持的类型未明确拒绝")
        passed("不支持的查询类型明确拒绝")
        text = sanitize_output(remote.run(plane, f"cat {runtime}/logs/plane.stdout.log").stdout)
        (run_dir / "plane.stdout.log").write_text(text, encoding="utf-8")
        remote.run(plane, "pgrep -x plane >/dev/null")
        if "系统就绪" not in text:
            raise FleetError("机载未保持就绪")
        if f"GCS 目标更新: trackId={link_probe_track_id} " not in text:
            raise FleetError("无存活标记的业务报文未被机载实际接收")
        transitions = gcs_link_transition_sequence(text)
        connected_count = transitions.count("已连接")
        disconnected_count = transitions.count("已断开")
        station_ids = set(re.findall(r"收到 AgentInfo: agentId=([^\s]+) agentType=GroundStation", text))
        external_station_ids = sorted(station_ids - {station_a, station_b})
        isolated_transitions = transitions == ["已连接", "已断开"] * 3
        external_station_transitions = bool(external_station_ids) and valid_gcs_link_transition_sequence(transitions)
        if not isolated_transitions and not external_station_transitions:
            raise FleetError(
                "地面站链路状态变化不符合首站上线、多站聚合、末站下线和重连规则: "
                f"connected={connected_count} disconnected={disconnected_count} "
                f"external_station_ids={external_station_ids}"
            )
        report["external_station_ids"] = external_station_ids
        report["gcs_link_transitions"] = transitions
        passed(
            "地面站 liveliness 多站聚合及重连状态验证通过"
            if isolated_transitions
            else "现场其他地面站参与时链路状态转换序列验证通过"
        )
        for station in stations:
            if f"收到 AgentInfo: agentId={station} agentType=GroundStation" not in text:
                raise FleetError(f"机载未收到地面站 AgentInfo: agentId={station}")
        passed("机载收到两套地面站身份并保持运行")
        if is_sim:
            telemetry = f"收到飞机状态: planeId={plane.plane_id} fcLinkState=connected"
            if "飞控系统已接入" not in text or telemetry not in reconnect_log:
                raise FleetError("SITL 飞控连接或遥测未验证")
            passed("SITL 飞控连接与遥测验证通过")
        report["status"] = "passed"
        save()
        print(f"[result] AgentInfo 板端验证通过，一号机保持运行。报告: {report_path}")
        return 0
    except (FleetError, OSError, ValueError, configparser.Error) as exc:
        report["status"] = "failed"
        report["error"] = str(exc)
        save()
        raise FleetError(f"AgentInfo 验证失败: {exc}，证据目录: {run_dir}") from exc


def radar_history_ready(text: str, target_id: str = "", *, required_size: int) -> bool:
    """依据逐帧接收日志中的缓存帧数判断雷达历史是否就绪。"""
    return any(
        (not target_id or observed_track_id == target_id) and int(history_size) >= required_size
        for observed_track_id, history_size in GCS_TARGET_HISTORY_RE.findall(text)
    )


def flight_system_connected(text: str) -> bool:
    """接入时已连接无需再次产生连接建立事件，后续连接变化仍覆盖当前状态。"""
    attached = False
    connected = False
    for line in text.splitlines():
        status = re.search(r"飞控系统已接入: system_id=\d+ connected=(true|false)(?=\s|$)", line)
        if status is not None:
            attached = True
            connected = status.group(1) == "true"
        elif attached and "飞控连接建立" in line:
            connected = True
        elif attached and "飞控连接异常" in line:
            connected = False
    return attached and connected


def terminal_guidance_ready(text: str) -> bool:
    """确认三字节末制导状态已上报 ready=true/state=NotStarted。"""
    return re.search(
        r"末制导状态变化: ready=true ready_msg=0x[0-9A-Fa-f]{2} .* state=NotStarted(?=\s|$)",
        text,
    ) is not None


def midcourse_log_evidence(text: str) -> dict[str, object] | None:
    """从至少五秒的稳定窗口核对 2 Hz 成对日志和持续目标更新。"""
    pairs: list[dt.datetime] = []
    measurements: list[dt.datetime] = []
    pending: dt.datetime | None = None
    for line in text.splitlines():
        timestamp = LOG_TIME_RE.match(line)
        if timestamp is None:
            continue
        when = dt.datetime.strptime(timestamp.group(1), "%Y-%m-%d %H:%M:%S.%f")
        if "中制导算法 MidcourseAlgorithm::updateTarget 输入:" in line:
            measurements.append(when)
        elif "中制导算法 MidcourseAlgorithm::update 输入:" in line:
            if pending is not None:
                raise FleetError("中制导 update 日志出现未配对输入")
            pending = when
        elif "中制导算法 MidcourseAlgorithm::update 输出:" in line:
            if pending is None:
                raise FleetError("中制导 update 日志出现未配对输出")
            if "返回值=true" not in line:
                raise FleetError("中制导 update 在日志频率验收期间失败")
            pairs.append(pending)
            pending = None
    if len(pairs) < 11:
        return None
    window = pairs[-11:]
    intervals = [(second - first).total_seconds() * 1000 for first, second in zip(window, window[1:])]
    if any(interval < 500 or interval > 750 for interval in intervals):
        return None
    received = [when for when in measurements if window[0] <= when <= window[-1]]
    if len(received) < 2 or (received[-1] - received[0]).total_seconds() < 3:
        return None
    return {
        "update_pairs": len(window),
        "window_ms": (window[-1] - window[0]).total_seconds() * 1000,
        "intervals_ms": intervals,
        "target_updates": len(received),
    }


def midcourse_timeout_evidence(text: str, track_id: str, timeout_ms: int) -> dict[str, object] | None:
    """核对超时根因中的实际航迹、配置阈值和严格超过阈值的未更新时长。"""
    prefix = "中制导目标雷达信息超时:"
    if prefix not in text:
        return None
    evidence = None
    for detail in text.split(prefix)[1:]:
        match = re.match(
            r" trackId=([^\s]+) 未更新时长=(\d+)毫秒 target_timeout_ms=(\d+)(?=（|\s|$)", detail)
        if match is None:
            raise FleetError("目标雷达超时日志缺少完整的航迹、未更新时长或配置阈值")
        observed_track, age, observed_timeout = match.groups()
        age_ms, observed_timeout_ms = int(age), int(observed_timeout)
        if observed_track != track_id:
            raise FleetError(f"超时日志航迹与当前任务不一致: trackId={observed_track}")
        if observed_timeout_ms != timeout_ms:
            raise FleetError(f"超时日志阈值与部署配置不一致: target_timeout_ms={observed_timeout_ms}")
        if age_ms <= timeout_ms:
            raise FleetError(f"目标未更新时长尚未严格超过超时阈值: {age_ms}毫秒 <= {timeout_ms}毫秒")
        evidence = {"track_id": observed_track, "age_ms": age_ms, "target_timeout_ms": observed_timeout_ms}
    return evidence


def midcourse_gimbal_evidence(text: str) -> dict[str, object] | None:
    """核对平台式中制导云台调用成对出现，并至少产生一次可下发的角度指令。"""
    pending = False
    pairs = 0
    angle_tracks = 0
    for line in text.splitlines():
        if "中制导算法 MidcourseAlgorithm::updateGimbal 输入:" in line:
            if pending:
                raise FleetError("中制导 updateGimbal 日志出现未配对输入")
            pending = True
            continue
        if "中制导算法 MidcourseAlgorithm::updateGimbal 输出:" not in line:
            continue
        if not pending:
            raise FleetError("中制导 updateGimbal 日志出现未配对输出")
        pending = False
        pairs += 1
        if "返回值=true" in line and "mode=AngleTrack" in line and "pod_angles={" in line:
            angle_tracks += 1
    if pairs == 0 or angle_tracks == 0:
        return None
    return {"pairs": pairs, "angle_tracks": angle_tracks}


def anti_uav_task_log(text: str, task_id: str) -> str:
    """从当前任务创建日志开始截取，避免历史任务造成假阳性。"""
    marker = f"AntiUav 任务已创建: taskId={task_id} "
    start = text.rfind(marker)
    return "" if start < 0 else text[start:]


def pod_auto_lock_payloads(text: str) -> list[dict[str, object]]:
    """解析 gcs_sim 收到的真实 PodState，仅保留带自动锁定状态的有效载荷。"""
    marker = "收到 PodState: "
    payloads: list[dict[str, object]] = []
    for line in text.splitlines():
        if marker not in line:
            continue
        try:
            value = json.loads(line.split(marker, 1)[1])
        except json.JSONDecodeError:
            continue
        fields = value.get("fields")
        if (isinstance(fields, dict) and isinstance(fields.get("自动锁定已启用"), bool)
                and value.get("connected") is True):
            payloads.append(value)
    return payloads


def midcourse_handover_evidence(
    plane_text: str,
    gcs_text: str,
    handover_signal: str = "handover_ready",
    pod_model: str = "aisheng-d65",
) -> dict[str, object] | None:
    """核对首次交班的调用顺序、PX4 接管和导引头确认。"""
    signal_marker = f"{handover_signal}=true"
    ordered = (
        ("ready_output", "MidcourseAlgorithm::update 输出:"),
        ("handover_prompt", f"中制导已具备交接: handover_signal={handover_signal}"),
        ("auto_lock_requested", "中制导已请求导引头自动锁定"),
        ("setpoint_sent", "导引头自动锁定触发拍中制导设定值已下发"),
        ("handover_complete", f"中末制导交班条件满足: {handover_signal}=true ready=true state=NotStarted"),
        ("setpoint_release", "中制导设定值重发已停止"),
        ("terminal_start", "末制导 Start 已首次下发"),
    )
    indices: dict[str, int] = {}
    cursor = 0
    for name, marker in ordered:
        index = plane_text.find(marker, cursor)
        if index < 0:
            return None
        if name == "ready_output":
            end = plane_text.find("\n", index)
            if signal_marker not in plane_text[index:end if end >= 0 else None]:
                next_index = plane_text.find(marker, index + len(marker))
                while next_index >= 0:
                    end = plane_text.find("\n", next_index)
                    if signal_marker in plane_text[next_index:end if end >= 0 else None]:
                        index = next_index
                        break
                    next_index = plane_text.find(marker, next_index + len(marker))
                else:
                    return None
        indices[name] = index
        cursor = index + len(marker)

    gimbal = midcourse_gimbal_evidence(plane_text[:indices["handover_complete"]])
    if gimbal is None:
        return None
    if "中制导算法 MidcourseAlgorithm::updateGimbal" in plane_text[
            indices["ready_output"]:indices["auto_lock_requested"]]:
        return None
    if "中制导算法 MidcourseAlgorithm::updateGimbal" in plane_text[indices["handover_complete"]:]:
        return None

    dispatched_marker = f"任务请求吊舱自动锁定状态: pod_model={pod_model} enabled=true"
    # set_task_auto_lock_enabled() 只负责提交异步请求；吊舱线程实际发送命令时，
    # 交班线程可能已经完成 PX4 Start。这里验证请求先于交班，并验证命令最终发送、
    # 收到真实状态确认，不对两个线程的日志先后作额外假设。
    dispatched_index = plane_text.find(dispatched_marker, indices["auto_lock_requested"])
    if dispatched_index < 0:
        return None
    indices["auto_lock_command_sent"] = dispatched_index

    required = (
        dispatched_marker,
        f"任务吊舱自动锁定状态已确认: pod_model={pod_model} enabled=true",
        "末制导已进入打击状态: state=Striking",
    )
    if any(marker not in plane_text for marker in required):
        return None

    payloads = pod_auto_lock_payloads(gcs_text)
    states = [payload["fields"]["自动锁定已启用"] for payload in payloads]
    try:
        enabled_index = states.index(True)
    except ValueError:
        return None
    return {
        "log_indices": indices,
        "gimbal": gimbal,
        "pod_state_count": len(payloads),
        "locked_pod_state": payloads[enabled_index],
    }


def midcourse_cleanup_evidence(
    plane_text: str, gcs_text: str, pod_model: str = "aisheng-d65"
) -> dict[str, object] | None:
    """核对外部 Task Stop 后的末制导停止和导引头解锁顺序。"""
    markers = (
        "末制导 Stop 已下发，开始清理自动控制",
        f"任务请求吊舱自动锁定状态: pod_model={pod_model} enabled=false",
        f"任务吊舱自动锁定状态已确认: pod_model={pod_model} enabled=false",
    )
    indices = [plane_text.find(marker) for marker in markers]
    if any(index < 0 for index in indices):
        return None
    if indices != sorted(indices):
        raise FleetError("任务清理顺序不是 Stop → UnlockTarget 请求 → 状态确认")

    payloads = pod_auto_lock_payloads(gcs_text)
    states = [payload["fields"]["自动锁定已启用"] for payload in payloads]
    try:
        enabled_index = states.index(True)
        disabled_index = states.index(False, enabled_index + 1)
    except ValueError:
        return None
    return {
        "log_indices": indices,
        "pod_state_count": len(payloads),
        "unlocked_pod_state": payloads[disabled_index],
    }


def midcourse_control_sender(run_id: str, action: str) -> str:
    """为中制导自动验收中的一次性控制进程生成唯一 senderId。"""
    return f"fleet-midcourse-{action}-{run_id}"


@dataclasses.dataclass(frozen=True)
class SitlHandoverFixture:
    directory: str
    scenario_runtime: str
    controller: str
    radar_log: str
    radar_pid: str
    owns_radar_manager: bool
    aircraft_id: int = 1


def prepare_sitl_handover_fixture(
    config: FleetConfig, remote: RemoteExecutor, run_id: str, *, aircraft_id: int = 1
) -> SitlHandoverFixture:
    """在已运行的 headless 场景中启动正式雷达服务和 PX4 末制导模拟状态源。"""
    simulator = config.simulator
    scenario_runtime = f"/tmp/px4-scenarios/{Path(simulator.scenario_dir).name}"
    directory = f"/tmp/onboard-midcourse-{run_id}"
    controller = directory + "/sitl_scenario_control.py"
    radar_log = directory + "/radar-manager.log"
    radar_pid = directory + "/radar-manager.pid"
    local_controller = ROOT / "tools" / "sitl_scenario_control.py"
    if not local_controller.is_file():
        raise FleetError(f"缺少 SITL 场景控制脚本: {local_controller}")
    remote.run(simulator, f"mkdir -p {shlex.quote(directory)}")
    remote.rsync_to(simulator, local_controller, controller)

    scenario = simulator.scenario_dir
    discovery = remote.run(
        simulator,
        f"runtime={shlex.quote(scenario_runtime)}; "
        "test -s \"$runtime/assets_root\" && test -f \"$runtime/world.sdf\" && "
        "pgrep -u \"$(id -u)\" -f '[t]arget_manager.py' >/dev/null && "
        "world=$(awk -F'\"' '/<world name=/{print $2; exit}' \"$runtime/world.sdf\") && "
        "assets_root=$(cat \"$runtime/assets_root\") && test -n \"$world\" && "
        "existing=$(pgrep -u \"$(id -u)\" -f '[r]adar_manager.py --world' | head -n 1 || true); "
        "printf '%s\\n%s\\n%s\\n' \"$world\" \"$assets_root\" \"$existing\"",
        timeout=20,
    )
    values = discovery.stdout.splitlines()
    if len(values) < 2 or not values[0] or not values[1]:
        raise FleetError("无法解析场景 02 的 world 或 assets_root")
    world, assets_root = values[:2]
    existing = values[2].strip() if len(values) > 2 else ""
    owns_radar = not existing
    if owns_radar:
        inner = (
            f"echo $$ >{shlex.quote(radar_pid)}; "
            "exec env GZ_PARTITION=px4_scenario_02_rocket_two_axis_pod GZ_IP=127.0.0.1 "
            f"python3 -u {shlex.quote(scenario + '/radar_manager.py')} "
            f"--world {shlex.quote(world)} "
            f"--metadata {shlex.quote(assets_root + '/worlds/' + world + '/metadata.json')} "
            f">{shlex.quote(radar_log)} 2>&1"
        )
        remote.run(simulator, f"setsid -f bash -c {shlex.quote(inner)}")
        remote.run(
            simulator,
            f"for i in $(seq 1 100); do "
            f"[ -s {shlex.quote(radar_pid)} ] && "
            f"grep -q '雷达管理服务已就绪' {shlex.quote(radar_log)} 2>/dev/null && exit 0; "
            "sleep 0.1; done; exit 1",
            timeout=20,
        )

    px4_root = str(Path(simulator.scenario_dir).parents[1])
    module = shlex.quote(px4_root + "/build/px4_sitl_default/bin/px4-dyt_tg_sim")
    instance = aircraft_id - 1
    rootfs = shlex.quote(f"{scenario_runtime}/rootfs_{aircraft_id}")
    try:
        remote.run(
            simulator,
            f"cd {rootfs} && PX4_SIM_INSTANCE={instance} {module} stop >/dev/null 2>&1 || true; "
            f"cd {rootfs} && PX4_SIM_INSTANCE={instance} {module} start -m striking",
            timeout=20,
        )
    except (FleetError, OSError):
        if owns_radar:
            remote.run(
                simulator,
                f"pid_file={shlex.quote(radar_pid)}; "
                "[ ! -s \"$pid_file\" ] || kill -TERM \"$(cat \"$pid_file\")\" 2>/dev/null || true",
                timeout=10,
                check=False,
            )
        raise
    return SitlHandoverFixture(
        directory, scenario_runtime, controller, radar_log, radar_pid, owns_radar, aircraft_id=aircraft_id
    )


def run_sitl_scenario_control(
    config: FleetConfig, fixture: SitlHandoverFixture, remote: RemoteExecutor,
    action: str, station: str = "",
) -> subprocess.CompletedProcess[str]:
    options = ["python3", fixture.controller, action, "--timeout", "30"]
    if station:
        options.extend(["--station", station])
    command = (
        "env GZ_PARTITION=px4_scenario_02_rocket_two_axis_pod GZ_IP=127.0.0.1 "
        + shlex.join(options)
    )
    return remote.run(config.simulator, command, timeout=45)


def stop_sitl_handover_fixture(
    config: FleetConfig, fixture: SitlHandoverFixture | None, remote: RemoteExecutor, run_dir: Path
) -> None:
    if fixture is None:
        return
    try:
        command = (
            "env GZ_PARTITION=px4_scenario_02_rocket_two_axis_pod GZ_IP=127.0.0.1 "
            + shlex.join(["python3", fixture.controller, "stop", "--timeout", "30"])
        )
        result = remote.run(config.simulator, command, timeout=45, check=False)
        (run_dir / "sitl-fixture-stop.log").write_text(result.stdout, encoding="utf-8")
    except OSError:
        pass
    simulator = config.simulator
    px4_root = str(Path(simulator.scenario_dir).parents[1])
    module = shlex.quote(px4_root + "/build/px4_sitl_default/bin/px4-dyt_tg_sim")
    instance = fixture.aircraft_id - 1
    rootfs = shlex.quote(f"{fixture.scenario_runtime}/rootfs_{fixture.aircraft_id}")
    remote.run(
        simulator,
        f"cd {rootfs} && PX4_SIM_INSTANCE={instance} {module} stop >/dev/null 2>&1 || true",
        timeout=20,
        check=False,
    )
    radar_text = remote.run(
        simulator, f"cat {shlex.quote(fixture.radar_log)} 2>/dev/null", check=False
    ).stdout
    (run_dir / "sitl-radar-manager.log").write_text(radar_text, encoding="utf-8")
    bridge_text = remote.run(
        simulator,
        f"cat {shlex.quote(f'{fixture.scenario_runtime}/bridge_{fixture.aircraft_id}.log')} 2>/dev/null",
        check=False,
    ).stdout
    (run_dir / "sitl-pod-bridge.log").write_text(bridge_text, encoding="utf-8")
    if fixture.owns_radar_manager:
        remote.run(
            simulator,
            f"pid_file={shlex.quote(fixture.radar_pid)}; "
            "[ ! -s \"$pid_file\" ] || kill -TERM \"$(cat \"$pid_file\")\" 2>/dev/null || true",
            timeout=10,
            check=False,
        )


def command_test_midcourse(args: argparse.Namespace, config: FleetConfig, remote: RemoteExecutor) -> int:
    """部署单块机载板，连接既有 SITL，并通过外部或场景正式雷达完成中制导验收。"""
    planes = selected_planes_from_args(config, args)
    if len(planes) != 1:
        raise FleetError("test-midcourse 当前要求选中 1 架飞机（例如 --count 1 或 --planes uav2）")
    plane = planes[0]
    run_id = new_run_id()
    manual_task = getattr(args, "manual_task", False)
    sitl_auto_target = getattr(args, "sitl_auto_target", False)
    if manual_task and sitl_auto_target:
        raise FleetError("--manual-task 与 --sitl-auto-target 不能同时使用")
    task_id = "" if manual_task else "midcourse-" + run_id
    target_id = args.target_track_id.strip()
    if sitl_auto_target and target_id:
        raise FleetError("--sitl-auto-target 使用官方雷达动态分配的唯一航迹，不接受 --target-track-id")
    run_dir = resolve_log_dir(args) / run_id
    run_dir.mkdir(parents=True, exist_ok=False)
    test_dir = f"/tmp/plane-midcourse-{run_id}"
    report = {
        "run_id": run_id,
        "status": "running",
        "plane": plane.plane_id,
        "host": plane.host,
        "task_id": task_id,
        "target_track_id": target_id,
        "checks": [],
        "flight_or_task_commands_sent": False,
        "manual_task": manual_task,
        "sitl_auto_target": sitl_auto_target,
    }
    sitl_fixture: SitlHandoverFixture | None = None

    def save() -> None:
        (run_dir / "midcourse-report.json").write_text(
            json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
        )

    def passed(name: str) -> None:
        report["checks"].append({"name": name, "status": "passed"})
        save()
        print(f"[midcourse] 通过: {name}", flush=True)

    def plane_log(stage: str) -> str:
        path = plane.runtime_dir + "/logs/plane.stdout.log"
        text = sanitize_output(remote.run(plane, f"cat {shlex.quote(path)} 2>/dev/null", check=False).stdout)
        (run_dir / f"{stage}-plane.log").write_text(text, encoding="utf-8")
        return text

    def gcs_log(stage: str) -> str:
        path = test_dir + "/gcs.log"
        text = sanitize_output(remote.run(plane, f"cat {shlex.quote(path)} 2>/dev/null", check=False).stdout)
        (run_dir / f"{stage}-gcs.log").write_text(text, encoding="utf-8")
        return text

    def wait_until(description: str, predicate, timeout_s: float) -> None:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if predicate():
                return
            time.sleep(0.5)
        raise FleetError(f"等待超时: {description}")

    def stop_background_gcs() -> None:
        script = (
            f"pid_file={shlex.quote(test_dir + '/gcs.pid')}; "
            "if [ -s \"$pid_file\" ]; then pid=$(cat \"$pid_file\"); "
            "kill -TERM \"$pid\" 2>/dev/null || true; "
            "for i in $(seq 1 20); do kill -0 \"$pid\" 2>/dev/null || exit 0; sleep 0.1; done; fi"
        )
        remote.run(plane, script, timeout=10, check=False)

    save()
    try:
        preflight(config, planes, remote, include_simulator=sitl_auto_target)
        bundle = ensure_bundle()
        gcs_binary = BUILD_DIR / "gcs_sim"
        if not gcs_binary.is_file():
            raise FleetError(f"缺少 {gcs_binary}，请先完成构建")

        with tempfile.TemporaryDirectory(prefix=f"fleet-deploy-{run_id}-") as staging_root:
            deployment = prepare_plane_deployment(plane, bundle, remote, Path(staging_root), config.simulator.host)
            if sitl_auto_target:
                deployment = set_deployment_main_value(
                    deployment, "midcourse", "enter_on_handover", "true")
            configuration = deployment.configuration
            check_sitl_profile_listeners(config, (configuration,), remote)
            pod_model = configuration.get("camera", "pod_model")
            seeker_type = {
                "jielian_a2416a": "Strapdown",
                "aisheng-d75": "TwoAxisGimbal",
                "aisheng-d65": "TwoAxisGimbal",
                "zhongke_d80": "TwoAxisGimbal",
            }.get(pod_model)
            if seeker_type is None:
                raise FleetError(f"中制导验收不支持当前 pod_model: {pod_model or '<空>'}")
            if sitl_auto_target and pod_model not in {"aisheng-d75", "aisheng-d65"}:
                raise FleetError("--sitl-auto-target 要求艾晟两轴（aisheng-d75 或 aisheng-d65）场景预置")
            raw_target_history_size = configuration.get("midcourse", "target_history_size", "20")
            try:
                target_history_size = int(raw_target_history_size)
            except ValueError as exc:
                raise FleetError(
                    f"target_history_size 无效: {raw_target_history_size}（必须为 5～30 的整数）"
                ) from exc
            if not 5 <= target_history_size <= 30:
                raise FleetError(f"target_history_size 无效: {target_history_size}（必须在 5～30 范围内）")
            flight_endpoint = configuration.get("flight_control", "udp_url")
            if configuration.get("flight_control", "link_type") == "serial":
                flight_endpoint = f"serial://{configuration.get('flight_control', 'serial_device')}:{configuration.get('flight_control', 'serial_baud')}"
            raw_mode = "Velocity"
            algorithm_reference = configuration.get("midcourse", "algorithm_config_file", DEFAULT_MIDCOURSE_CONFIG).strip()
            algorithm_ini = deployment.directory / (algorithm_reference or DEFAULT_MIDCOURSE_CONFIG)
            if algorithm_ini.is_file():
                algorithm_parser = configparser.ConfigParser(
                    interpolation=None, delimiters=("=",), inline_comment_prefixes=("#", ";")
                )
                algorithm_parser.read_string(algorithm_ini.read_text(encoding="utf-8-sig"), source=str(algorithm_ini))
                raw_mode = algorithm_parser.get("midcourse_algorithm", "control_output_mode", fallback="Velocity").strip()
            mode = {
                "velocity": "Velocity",
                "velocity_acceleration": "VelocityAcceleration",
                "velocityacceleration": "VelocityAcceleration",
                "attitude": "Attitude",
            }.get(raw_mode.lower(), raw_mode)
            midcourse_command = {
                "Velocity": "mode=Velocity value=VelocityAccelerationCommand",
                "VelocityAcceleration": "mode=VelocityAcceleration value=VelocityAccelerationCommand",
                "Attitude": "mode=Attitude value=AttitudeCommand",
            }.get(mode)
            if midcourse_command is None:
                raise FleetError(f"control_output_mode 无效: {raw_mode}")
            handover_signal = configuration.get("midcourse", "handover_signal", "handover_ready")
            if handover_signal not in {"handover_ready", "following"}:
                raise FleetError(f"midcourse.handover_signal 无效: {handover_signal}（必须为 handover_ready 或 following）")
            report["flight_endpoint"] = flight_endpoint
            report["control_output_mode"] = mode
            report["pod_model"] = pod_model
            report["seeker_type"] = seeker_type
            report["target_history_size"] = target_history_size
            report["midcourse_handover_signal"] = handover_signal
            report["backup"] = backup_plane_runtime(plane, remote, run_id)
            save()
            stop_planes(planes, remote)
            deploy_plane_bundle(plane, deployment, remote)
        check_remote_dependencies(plane, remote)
        if sitl_auto_target:
            sitl_port = sitl_remote_port(flight_endpoint)
            sitl_aircraft_id = sitl_aircraft_id_from_port(sitl_port) if sitl_port is not None else 1
            sitl_fixture = prepare_sitl_handover_fixture(
                config, remote, run_id, aircraft_id=sitl_aircraft_id or 1
            )
            report["midcourse_enter_on_handover"] = True
            save()
        remote.run(plane, f"mkdir -p {shlex.quote(test_dir)}")
        remote.rsync_to(plane, gcs_binary, test_dir + "/gcs_sim")
        deps = remote.run(
            plane,
            f"cd {shlex.quote(plane.runtime_dir)} && ./plane --deps-check && "
            "ldd ./plane | grep 'libmidcourse_alg.so' && ! ldd ./plane | grep -i pluma",
        )
        (run_dir / "deps.log").write_text(deps.stdout, encoding="utf-8")
        passed("部署包依赖自检通过，直连 libmidcourse_alg.so 且不含 Pluma")

        start_plane(plane, remote)

        def flight_ready() -> bool:
            text = plane_log("flight-wait")
            return (flight_system_connected(text)
                    and f"收到有效吊舱遥测: pod_model={pod_model}" in text
                    and (not sitl_auto_target or terminal_guidance_ready(text))
                    and remote.run(plane, "pgrep -x plane >/dev/null", check=False).returncode == 0)

        wait_until(
            f"机载接入用户手动启动的仿真飞控 {config.simulator.host}",
            flight_ready,
            config.verify_timeout_s,
        )
        passed(f"确认机载进程已接入手动 SITL {flight_endpoint}")

        # 人工发令时只观测现有地面站链路；自动验收才启用雷达桥。
        plane_endpoint = f"tcp/{plane.host}:7447"
        zenoh_config_ref = configuration.get("communication", "zenoh_config_file", "").strip()
        zenoh_config_path = f"{plane.runtime_dir}/{zenoh_config_ref}" if zenoh_config_ref else ""
        gcs_connect_options = midcourse_gcs_connect_options(plane_endpoint, zenoh_config_path)
        gcs_args = [
            test_dir + "/gcs_sim",
            "--plane-id",
            plane.plane_id,
            "--sender-id",
            "GCS",
            "--listen-seconds",
            "0",
            *gcs_connect_options,
        ]
        if manual_task:
            gcs_args.extend(["--no-radar-udp", "--no-presence"])
        gcs_command = shlex.join(gcs_args)
        inner = (
            f"echo $$ >{shlex.quote(test_dir + '/gcs.pid')}; "
            f"exec env LD_LIBRARY_PATH={shlex.quote(plane.runtime_dir + '/lib')} {gcs_command} "
            f">{shlex.quote(test_dir + '/gcs.log')} 2>&1"
        )
        remote.run(plane, f"setsid -f bash -c {shlex.quote(inner)}")
        wait_until(
            "GCS 收到本机实际遥测",
            lambda: f"planeId={plane.plane_id} fcLinkState=connected" in gcs_log("state-wait"),
            20,
        )
        state_text = gcs_log("state-ready")
        state_matches = re.findall(
            rf"planeId={re.escape(plane.plane_id)}[^\n]*geoPos.latitude=([-+0-9.eE]+) "
            rf"geoPos.longitude=([-+0-9.eE]+) geoPos.height=[-+0-9.eE]+ "
            rf"geoPos.altitude=([-+0-9.eE]+)", state_text)
        if not state_matches or abs(float(state_matches[-1][0])) < 1.0 or abs(float(state_matches[-1][1])) < 1.0:
            raise FleetError("飞控尚未给出有效经纬度，环境未就绪")

        def initialized_target(text: str) -> str | None:
            matches = re.findall(
                r"中制导初始化完成: trackId=([^\s]+) history_size=(\d+)(?=\s|$)", text
            )
            if not matches:
                return None
            actual_target, actual_size_text = matches[-1]
            actual_size = int(actual_size_text)
            if actual_size != target_history_size:
                raise FleetError(
                    "中制导初始化历史帧数与部署配置不一致: "
                    f"history_size={actual_size} target_history_size={target_history_size}"
                )
            return actual_target

        if manual_task:
            if "Zenoh 已上线" not in plane_log("ready"):
                raise FleetError("机载 Zenoh 尚未上线，环境未就绪")
            passed("机载、飞控连接、实际遥测及仅观测 GCS 已就绪")
            report["status"] = "awaiting_task"
            report["target_timeout_ms"] = int(configuration.get("midcourse", "target_timeout_ms", "5000"))
            save()
            print("\n[midcourse] 环境已就绪，可以开始下发反无任务。", flush=True)
            print("[midcourse] 请保持当前目标雷达信息持续更新；任务由你下发，本工具持续观测。", flush=True)

            task_pattern = re.compile(r"AntiUav 任务已创建: taskId=([^\s]+) targetTrackId=([^\s]+)")
            selected = None

            def user_task_received() -> bool:
                nonlocal selected
                matches = list(task_pattern.finditer(plane_log("manual-task-wait")))
                if not matches:
                    return False
                selected = matches[-1]
                return True

            wait_until("用户下发反无任务", user_task_received, args.radar_timeout)
            task_id = selected.group(1)
            requested_target = selected.group(2)
            if target_id and requested_target not in (target_id, "<自动>"):
                raise FleetError(f"用户任务目标与指定 track_id 不一致: targetTrackId={requested_target}")
            report["task_id"] = task_id
            report["status"] = "observing"
            save()
            print(f"[midcourse] 已收到用户任务 taskId={task_id}，正在核对初始化、Offboard 和 2 Hz 日志。", flush=True)

            def task_log(stage: str) -> str:
                text = plane_log(stage)
                matches = list(task_pattern.finditer(text))
                if (not matches or matches[-1].group(1) != task_id
                        or matches[-1].start() != selected.start()):
                    raise FleetError("验收任务已被替换或当前运行日志不完整")
                task_match = matches[-1]
                start = text.rfind("行为树结构: currentBehaviorTree=AntiUav", 0, task_match.start())
                return text[max(start, 0):]

            def sustained_midcourse() -> bool:
                text = task_log("manual-running")
                if "行为树结束: currentBehaviorTree=AntiUav" in text:
                    raise FleetError("反无任务在正常运行验收完成前结束，请检查目标更新和失败日志")
                actual_target = initialized_target(text)
                if actual_target is None:
                    return False
                if target_id and actual_target != target_id:
                    raise FleetError(f"实际锁定航迹与指定 track_id 不一致: trackId={actual_target}")
                report["target_track_id"] = actual_target
                if midcourse_command not in text or "中制导算法首次增量量测更新" not in text:
                    return False
                states = re.findall(
                    rf"收到飞机状态: planeId={re.escape(plane.plane_id)} fcLinkState=([^\s]+) "
                    r"inair=[^\s]+ flightMode=([^\s]+)", gcs_log("manual-running"))
                if not states or states[-1] != ("connected", "Offboard"):
                    return False
                evidence = midcourse_log_evidence(text)
                if evidence is None:
                    return False
                report["log_evidence"] = evidence
                return True

            wait_until("用户任务持续运行及至少五秒 2 Hz 日志", sustained_midcourse, args.radar_timeout)
            passed("用户任务初始化、Offboard、持续目标更新及至少五秒的 2 Hz 成对日志验证通过")
            report["status"] = "awaiting_radar_pause"
            save()
            print(
                f"[midcourse] 正常运行验证完成，请暂停 trackId={report['target_track_id']} 的雷达更新，保持原任务。\n"
                f"[midcourse] 正在验证超过 target_timeout_ms={report['target_timeout_ms']} 后的自动失败和 Offboard 退出。",
                flush=True,
            )

            def timeout_finished() -> bool:
                text = task_log("manual-timeout")
                evidence = midcourse_timeout_evidence(
                    text, report["target_track_id"], report["target_timeout_ms"])
                if evidence is None:
                    if "行为树结束: currentBehaviorTree=AntiUav" in text:
                        raise FleetError("验收任务因非目标雷达超时原因结束")
                    return False
                report["timeout_evidence"] = evidence
                if "行为树结束: currentBehaviorTree=AntiUav status=Failed" not in text:
                    return False
                if "Offboard 停止" not in text:
                    return False
                return f"收到任务状态: taskId={task_id} status=Failed currentNode=Midcourse" in gcs_log("manual-timeout")

            wait_until(
                "目标雷达超时、Failed 上报及 Offboard 停止",
                timeout_finished,
                args.radar_timeout + report["target_timeout_ms"] / 1000 + 20,
            )
            passed("目标雷达超时已显式记录，原任务 Failed 上报且 Offboard 已停止")
            if remote.run(plane, "pgrep -x plane >/dev/null", check=False).returncode != 0:
                raise FleetError("目标雷达超时后机载进程退出")
            stop_background_gcs()
            report["status"] = "passed"
            save()
            print(f"[result] 人工发令联合验收通过；机载与 SITL 保持运行。报告: {run_dir / 'midcourse-report.json'}")
            return 0

        passed("GCS 雷达桥已监听 0.0.0.0:7790，友机过滤已有有效本机状态")

        report["radar_destination"] = f"{plane.host}:7790"
        if sitl_auto_target:
            assert sitl_fixture is not None
            reset_result = run_sitl_scenario_control(config, sitl_fixture, remote, "stop")
            (run_dir / "sitl-fixture-reset.log").write_text(reset_result.stdout, encoding="utf-8")
            start_result = run_sitl_scenario_control(
                config, sitl_fixture, remote, "start", f"{plane.host}:7790")
            (run_dir / "sitl-fixture-start.log").write_text(start_result.stdout, encoding="utf-8")
            report["sitl_fixture"] = {
                "radar": "场景 02 官方 radar_manager.py",
                "target": "xiaobianfu",
                "target_speed_m_s": 10.0,
                "station": f"{plane.host}:7790",
                "terminal_guidance": "dyt_tg_sim striking",
            }
        save()
        if sitl_auto_target:
            print(
                "\n[midcourse] 已启动官方雷达、唯一仿真靶机和 dyt_tg_sim striking，"
                "正在等待确认航迹后自动下发反无任务。",
                flush=True,
            )
        else:
            print(
                "\n[midcourse] 板端自检通过，请现在向 " + plane.host + ":7790 持续发送雷达 UDP 数据。\n"
                f"[midcourse] 确认指定或唯一目标首帧后立即下发反无任务；请持续发送至少 {target_history_size + 1} 帧，起飞期间数据会参与初始化。\n"
                "[midcourse] 7790 只需发送雷达航迹，防守机状态由 GCS 从 Zenoh 获取。\n"
                + (f"[midcourse] 本次锁定靶机 track_id={target_id}。\n" if target_id else
                   "[midcourse] 本次未指定 track_id，雷达数据必须只有一个可用靶机候选。\n"),
                flush=True,
            )

        wait_until(
            "任务启动前确认指定或唯一雷达目标首帧",
            lambda: radar_history_ready(plane_log("radar-cache-wait"), target_id, required_size=1),
            args.radar_timeout,
        )
        passed("任务启动前已确认指定或唯一雷达目标；任务启动前旧缓存不会参与本次中制导初始化")

        task_args = [
            test_dir + "/gcs_sim", "--plane-id", plane.plane_id,
            "--sender-id", midcourse_control_sender(run_id, "start"),
            "--anti-uav", "--task-id", task_id,
            *gcs_connect_options,
        ]
        if target_id:
            task_args.extend(["--target-track-id", target_id])
        task_args.extend(["--listen-seconds", "1", "--no-radar-udp", "--no-presence", "--control-settle-ms", "500"])
        task_command = shlex.join(task_args)
        task_result = remote.run(
            plane, f"env LD_LIBRARY_PATH={shlex.quote(plane.runtime_dir + '/lib')} {task_command}", timeout=15)
        (run_dir / "start-gcs.log").write_text(task_result.stdout, encoding="utf-8")
        report["flight_or_task_commands_sent"] = True
        save()
        print(
            f"\n[midcourse] 已下发反无任务，请保持雷达持续发送，从任务启动起累计 {target_history_size} 帧"
            f"并验证第 {target_history_size + 1} 帧增量更新。\n"
            "[midcourse] GCS 会过滤 50 米内匹配到友机的航迹；友机未出现在雷达帧中不会阻塞靶机转发。\n",
            flush=True,
        )

        def automatic_midcourse_ready() -> bool:
            text = anti_uav_task_log(plane_log("midcourse-wait"), task_id)
            return (initialized_target(text) is not None
                    and "中制导算法首次增量量测更新" in text
                    and midcourse_command in text
                    and "value=Offboard" in text)

        wait_until(
            f"任务启动后外部雷达 {target_history_size}+1 帧到达并使用 {mode} Offboard",
            automatic_midcourse_ready,
            args.radar_timeout,
        )
        text_before_stop = anti_uav_task_log(plane_log("midcourse-running"), task_id)
        if target_id and f"trackId={target_id}" not in text_before_stop:
            raise FleetError(f"机载日志未收到指定靶机 {target_id}")
        actual_target = initialized_target(text_before_stop)
        if actual_target is not None:
            report["target_track_id"] = actual_target
        if f"seeker_type={seeker_type}" not in text_before_stop:
            raise FleetError(
                f"本次任务未按 pod_model={pod_model} 使用 seeker_type={seeker_type}")
        if seeker_type == "TwoAxisGimbal":
            gimbal = midcourse_gimbal_evidence(text_before_stop)
            if gimbal is None:
                raise FleetError("平台式中制导未形成有效的 updateGimbal 角度控制证据")
            report["gimbal_evidence"] = gimbal

        if sitl_auto_target:
            handover: dict[str, object] | None = None

            def handover_finished() -> bool:
                nonlocal handover
                task_text = anti_uav_task_log(plane_log("handover-wait"), task_id)
                if "行为树结束: currentBehaviorTree=AntiUav status=Failed" in task_text:
                    raise FleetError("反无任务在交班验收期间失败")
                handover = midcourse_handover_evidence(
                    task_text, gcs_log("handover-wait"), handover_signal, pod_model)
                return handover is not None

            wait_until(
                f"{handover_signal} 触发、导引头锁定和 PX4 末制导接管",
                handover_finished,
                args.radar_timeout,
            )
            report["handover_evidence"] = handover
            passed("SITL 中已完成自动锁定和中末制导交班，PX4 已进入 Striking")

            time.sleep(2)
            striking_text = anti_uav_task_log(plane_log("striking-sustained"), task_id)
            if "行为树结束: currentBehaviorTree=AntiUav" in striking_text:
                raise FleetError("末制导进入 Striking 后在外部停止前自行结束")
            if remote.run(plane, "pgrep -x plane >/dev/null", check=False).returncode != 0:
                raise FleetError("末制导进入 Striking 后机载进程退出")
            passed("末制导在外部停止前持续保持 Striking，AntiUav 任务仍在运行")

            stop_command = shlex.join(
                [
                    test_dir + "/gcs_sim",
                    "--plane-id",
                    plane.plane_id,
                    "--sender-id",
                    midcourse_control_sender(run_id, "stop"),
                    "--stop-task",
                    "--task-id",
                    task_id,
                    *gcs_connect_options,
                    "--listen-seconds",
                    "1",
                    "--no-radar-udp",
                    "--no-presence",
                    "--control-settle-ms",
                    "500",
                ]
            )
            stop_result = remote.run(
                plane,
                f"env LD_LIBRARY_PATH={shlex.quote(plane.runtime_dir + '/lib')} {stop_command}",
                timeout=15,
            )
            (run_dir / "stop-gcs.log").write_text(stop_result.stdout, encoding="utf-8")
            cleanup: dict[str, object] | None = None

            def cleanup_finished() -> bool:
                nonlocal cleanup
                task_text = anti_uav_task_log(plane_log("cleanup-wait"), task_id)
                cleanup = midcourse_cleanup_evidence(task_text, gcs_log("cleanup-wait"), pod_model)
                return cleanup is not None

            wait_until("Task Stop 后末制导停止和导引头解锁清理", cleanup_finished, 15)
            report["cleanup_evidence"] = cleanup
            passed("Task Stop 已完成末制导停止和导引头解锁清理")
            stop_background_gcs()
            stop_sitl_handover_fixture(config, sitl_fixture, remote, run_dir)
            sitl_fixture = None
            report["status"] = "passed"
            save()
            print(f"[result] SITL 中末制导自动交班验收通过；机载与 SITL 保持运行。报告: {run_dir / 'midcourse-report.json'}")
            return 0

        time.sleep(4)
        if remote.run(plane, "pgrep -x plane >/dev/null", check=False).returncode != 0:
            raise FleetError("中制导启动后机载进程退出")
        running_text = anti_uav_task_log(plane_log("midcourse-sustained"), task_id)
        if "行为树结束: currentBehaviorTree=AntiUav" in running_text:
            raise FleetError("AntiUav 在外部停止前自行结束")
        seeker_init_index = running_text.find("中制导算法 MidcourseAlgorithm::initSeekerFromIni 输入")
        algorithm_init_index = running_text.find("中制导算法 MidcourseAlgorithm::initFromIni 输入")
        algorithm_update_index = running_text.find("中制导算法 MidcourseAlgorithm::update 输入")
        target_update_index = running_text.find("中制导算法首次增量量测更新")
        if seeker_type == "TwoAxisGimbal" and not (0 <= seeker_init_index < algorithm_init_index):
            raise FleetError("两轴中制导未在 initFromIni 前调用 initSeekerFromIni")
        if not (0 <= algorithm_init_index < algorithm_update_index < target_update_index):
            raise FleetError("中制导接口调用顺序不符合 initFromIni → update → updateTarget")
        passed(
            f"本次任务累计 {target_history_size} 帧、接口调用顺序、第 {target_history_size + 1} 帧更新、"
            f"{mode} Offboard 与持续运行验证通过"
        )

        stop_command = shlex.join(
            [
                test_dir + "/gcs_sim",
                "--plane-id",
                plane.plane_id,
                "--sender-id",
                midcourse_control_sender(run_id, "stop"),
                "--stop-task",
                "--task-id",
                task_id,
                *gcs_connect_options,
                "--listen-seconds",
                "1",
                "--no-radar-udp",
                "--no-presence",
                "--control-settle-ms",
                "500",
            ]
        )
        stop_result = remote.run(
            plane,
            f"env LD_LIBRARY_PATH={shlex.quote(plane.runtime_dir + '/lib')} {stop_command}",
            timeout=15,
        )
        (run_dir / "stop-gcs.log").write_text(stop_result.stdout, encoding="utf-8")
        wait_until(
            "任务停止并退出 Offboard",
            lambda: "任务中止: taskId=" + task_id in plane_log("stop-wait")
            and "Offboard 停止" in plane_log("stop-wait"),
            15,
        )
        passed("匹配 taskId 的 Task Stop 已停止 Offboard 并清理会话")
        stop_background_gcs()
        report["status"] = "passed"
        save()
        print(f"[result] 中制导板端验证通过；机载与手动 SITL 保持运行。报告: {run_dir / 'midcourse-report.json'}")
        return 0
    except (FleetError, OSError, ValueError, configparser.Error) as exc:
        stop_background_gcs()
        stop_sitl_handover_fixture(config, sitl_fixture, remote, run_dir)
        sitl_fixture = None
        report["status"] = "failed"
        report["error"] = str(exc)
        save()
        plane_log("failure")
        gcs_log("failure")
        raise FleetError(f"中制导板端验证失败: {exc}；证据目录: {run_dir}") from exc


def command_test(args: argparse.Namespace, config: FleetConfig, remote: RemoteExecutor) -> int:
    planes = selected_planes_from_args(config, args)
    run_id = new_run_id()
    run_dir = resolve_log_dir(args) / run_id
    run_dir.mkdir(parents=True, exist_ok=False)
    print(f"[run] run_id={run_id}, 证据目录={run_dir}")
    preflight(config, planes, remote)
    bundle = ensure_bundle()
    with tempfile.TemporaryDirectory(prefix=f"fleet-deploy-{run_id}-") as staging_root:
        stage_dir = Path(staging_root)
        deployments = [prepare_plane_deployment(plane, bundle, remote, stage_dir, config.simulator.host) for plane in planes]
        flight_ports = configured_sitl_ports(tuple(item.configuration for item in deployments))
        for plane in planes:
            backup_plane_runtime(plane, remote, run_id)
        stop_planes(planes, remote)
        for plane in planes:
            install_system_dependencies(config, plane, remote)
        endpoints = EndpointSet((), ())
        if flight_ports:
            stop_simulator(config, remote)
            jielian_pitch = configured_jielian_mount_pitch_deg(tuple(item.configuration for item in deployments))
            sitl_aircraft_ids = sitl_aircraft_ids_from_ports(flight_ports)
            endpoints = start_simulator(
                config,
                flight_ports,
                remote,
                run_dir,
                aircraft_ids=sitl_aircraft_ids,
                mount_pitch_deg=jielian_pitch,
            )
        for plane, deployment in zip(planes, deployments):
            deploy_plane_bundle(plane, deployment, remote)
            check_remote_dependencies(plane, remote)
    for plane in planes:
        start_plane(plane, remote)
    results = verify_planes(config, planes, run_id, remote, run_dir)
    write_report(run_dir, run_id, planes, endpoints, results)
    passed = all(
        result.process_running
        and result.flight_connected
        and all(result.peer_online.values())
        for result in results
    )
    print(f"[report] {run_dir / 'report.md'}")
    if passed:
        if len(planes) == 1:
            print(f"[result] 单机（{planes[0].plane_id}）启动与飞控连接验证通过；环境保持运行。")
        else:
            print("[result] 多机启动与友机上线感知验证通过；环境保持运行。")
        return 0
    print("[result] 验证失败；环境保持现场，使用 down 命令停止。", file=sys.stderr)
    return 1


def command_down(args: argparse.Namespace, config: FleetConfig, remote: RemoteExecutor) -> int:
    planes = selected_planes_from_args(config, args)
    stop_planes(planes, remote)
    stop_simulator(config, remote)
    print("[down] 机载程序和 SITL 已停止")
    return 0


def command_verify(args: argparse.Namespace, config: FleetConfig, remote: RemoteExecutor) -> int:
    planes = selected_planes_from_args(config, args)
    run_id = args.run_id
    run_dir = resolve_log_dir(args) / run_id
    if not run_dir.is_dir():
        raise FleetError(f"本地不存在待复核的运行记录: {run_dir}")

    endpoints = None
    endpoint_file = run_dir / "endpoints.json"
    if endpoint_file.is_file():
        raw = json.loads(endpoint_file.read_text(encoding="utf-8"))
        endpoints = EndpointSet(
            flight_urls=tuple(raw.get("flight_urls", ())),
            all_uris=tuple(raw.get("all_uris", ())),
        )

    print(f"[verify] 复核运行现场 run_id={run_id}")
    results = verify_planes(config, planes, run_id, remote, run_dir)
    write_report(run_dir, run_id, planes, endpoints, results)
    passed = all(
        result.process_running
        and result.flight_connected
        and all(result.peer_online.values())
        for result in results
    )
    print(f"[report] {run_dir / 'report.md'}")
    if passed:
        print("[result] 当前运行现场的友机上线感知验证通过；环境保持运行。")
        return 0
    print("[result] 当前运行现场验证失败；环境保持运行。", file=sys.stderr)
    return 1


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG, help="测试环境清单（默认 tests/fleet.ini）")
    parser.add_argument(
        "--log-dir",
        type=Path,
        default=None,
        help=f"测试证据与日志输出根目录（默认 {LOG_DIR}）",
    )
    subparsers = parser.add_subparsers(dest="command", required=True)
    for name, help_text in (
        ("preflight", "只执行环境和连接预检"),
        ("test", "启动、同步并验证单机或多机状态互通"),
        ("test-midcourse", "部署单架飞机，连接手动 SITL 并等待外部雷达验证中制导"),
        ("test-agent-info", "部署单架飞机并验证 AgentInfo 上报、重连和原生查询，不重启 SITL"),
        ("test-presence", "部署双机并验证上线、退出、崩溃和恢复，不重启 SITL"),
        ("verify", "复核一个已启动运行现场的单机或多机状态互通"),
        ("down", "停止机载程序和 SITL"),
    ):
        command = subparsers.add_parser(name, help=help_text)
        selection = command.add_mutually_exclusive_group(required=True)
        selection.add_argument("--count", type=int, help="请求的飞机数量（从清单开头顺序选取）")
        selection.add_argument("--planes", help="指定飞机 ID 列表（逗号分隔，如 uav2 或 uav2,uav4）")
        if name == "test-midcourse":
            command.add_argument("--radar-timeout", type=int, default=300, help="等待外部雷达数据的秒数")
            command.add_argument("--target-track-id", default="", help="锁定的雷达 track_id；留空时要求唯一靶机")
            command.add_argument("--manual-task", action="store_true", help="仅部署和观测，等待用户下发任务并暂停目标更新")
            command.add_argument(
                "--sitl-auto-target", action="store_true",
                help="使用场景 02 官方雷达和靶机，自动验证锁定、交班、打击与清理",
            )
        if name == "verify":
            command.add_argument("--run-id", required=True, help="待复核的 fleet 运行编号")
    return parser


def main() -> int:
    args = build_parser().parse_args()
    try:
        config = load_config(args.config.resolve())
        remote = RemoteExecutor(ROOT / ".fleet")
        if args.command == "preflight":
            return command_preflight(args, config, remote)
        if args.command == "test-agent-info":
            return command_test_agent_info(args, config, remote)
        if args.command == "test-midcourse":
            return command_test_midcourse(args, config, remote)
        if args.command == "test-presence":
            return command_test_presence(args, config, remote)
        if args.command == "test":
            return command_test(args, config, remote)
        if args.command == "verify":
            return command_verify(args, config, remote)
        if args.command == "down":
            return command_down(args, config, remote)
        raise FleetError(f"未知命令: {args.command}")
    except FleetError as exc:
        print(f"错误: {exc}", file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        print("\n已中断；远端环境可能仍在运行，可执行 down 停止。", file=sys.stderr)
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
