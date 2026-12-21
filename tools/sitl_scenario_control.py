#!/usr/bin/env python3
"""控制场景 02 的正式雷达与靶机，供机载中末制导 SITL 验收使用。"""

from __future__ import annotations

import argparse
import json
import queue
import time


RADAR_COMMAND = "/scenario/02/radar/command"
RADAR_STATUS = "/scenario/02/radar/status"
TARGET_COMMAND = "/scenario/02/target/command"
TARGET_STATUS = "/scenario/02/target/status"
DEFAULT_TARGET_MODEL = "xiaobianfu"
DEFAULT_TARGET_SPEED_M_S = 10.0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("start", "stop"))
    parser.add_argument("--station", default="", help="雷达航迹 UDP 目标，格式为 HOST:PORT")
    parser.add_argument("--timeout", type=float, default=30.0)
    parser.add_argument("--model", choices=("xiaomotuo", "xiaobianfu"), default=DEFAULT_TARGET_MODEL)
    parser.add_argument("--speed", type=float, default=DEFAULT_TARGET_SPEED_M_S)
    parser.add_argument("--altitude", type=float, default=104.02)
    parser.add_argument("--distance", type=float, default=2000.0)
    return parser


def main() -> int:
    args = build_parser().parse_args()
    if args.action == "start" and not args.station:
        raise SystemExit("start 必须提供 --station")

    from gz.msgs10.stringmsg_pb2 import StringMsg
    from gz.transport13 import Node

    node = Node()
    statuses: dict[str, queue.Queue[dict]] = {
        "radar": queue.Queue(),
        "target": queue.Queue(),
    }

    def subscribe(name: str, topic: str) -> None:
        def receive(message) -> None:
            try:
                value = json.loads(message.data)
            except (json.JSONDecodeError, TypeError):
                return
            if isinstance(value, dict):
                statuses[name].put(value)

        if not node.subscribe(StringMsg, topic, receive):
            raise RuntimeError(f"无法订阅场景状态: topic={topic}")

    subscribe("radar", RADAR_STATUS)
    subscribe("target", TARGET_STATUS)
    publishers = {
        "radar": node.advertise(RADAR_COMMAND, StringMsg),
        "target": node.advertise(TARGET_COMMAND, StringMsg),
    }
    deadline = time.monotonic() + args.timeout
    for name, publisher in publishers.items():
        if not publisher.valid():
            raise RuntimeError(f"无法创建场景命令发布器: name={name}")
        while not publisher.has_connections():
            if time.monotonic() >= deadline:
                raise TimeoutError(f"场景命令服务未连接: name={name}")
            time.sleep(0.05)

    def command(name: str, payload: dict, expected: str) -> dict:
        values = statuses[name]
        while not values.empty():
            values.get_nowait()
        message = StringMsg()
        message.data = json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
        if not publishers[name].publish(message):
            raise RuntimeError(f"场景命令发送失败: name={name}")
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError(f"等待场景状态超时: name={name} expected={expected}")
            try:
                status = values.get(timeout=min(0.5, remaining))
            except queue.Empty:
                continue
            if status.get("state") == "error" or status.get("error"):
                raise RuntimeError(str(status.get("error") or status.get("message") or status))
            if status.get("state") == expected:
                print(json.dumps({"name": name, **status}, ensure_ascii=False, separators=(",", ":")))
                return status

    if args.action == "start":
        command(
            "radar",
            {
                "command": "start",
                "rate_hz": 2.0,
                "error_multiplier": 1.0,
                "station_address": args.station,
            },
            "running",
        )
        command(
            "target",
            {
                "command": "start",
                "model": args.model,
                "speed": args.speed,
                "altitude": args.altitude,
                "distance": args.distance,
                "direction": "east_west",
            },
            "running",
        )
    else:
        command("target", {"command": "stop"}, "idle")
        command("radar", {"command": "stop"}, "idle")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
