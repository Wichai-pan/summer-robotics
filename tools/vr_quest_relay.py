#!/usr/bin/env python3
"""Run XLeVR and relay fresh left/right controller goals over newline JSON.

This process runs on the Jetson host in the VR virtual environment. The motor
process runs inside the normal ForestBridge container and connects through the
Docker bridge. The relay never accepts motor commands.
"""

from __future__ import annotations

import argparse
import asyncio
import json
import os
import sys
import time
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[1]
XLEVR_ROOT = REPO_ROOT / "external" / "XLeRobot" / "XLeVR"
sys.path.insert(0, str(XLEVR_ROOT))
os.chdir(XLEVR_ROOT)

from vr_monitor import VRMonitor, get_local_ip  # noqa: E402


class QuestRelayMonitor(VRMonitor):
    def __init__(self, relay_bind: str, relay_port: int):
        super().__init__()
        self.relay_bind = relay_bind
        self.relay_port = relay_port
        self.relay_server: asyncio.AbstractServer | None = None
        self.relay_clients: set[asyncio.StreamWriter] = set()
        self.sequence = 0

    async def _accept_relay_client(
        self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter
    ) -> None:
        peer = writer.get_extra_info("peername")
        self.relay_clients.add(writer)
        print(f"Motor bridge connected: {peer}")
        try:
            await reader.read()
        finally:
            self.relay_clients.discard(writer)
            writer.close()
            await writer.wait_closed()
            print(f"Motor bridge disconnected: {peer}")

    @staticmethod
    def _goal_payload(goal: object, sequence: int) -> dict[str, object]:
        target = getattr(goal, "target_position", None)
        if hasattr(target, "tolist"):
            target = target.tolist()
        metadata = dict(getattr(goal, "metadata", None) or {})
        mode = getattr(goal, "mode", None)
        if hasattr(mode, "value"):
            mode = mode.value
        return {
            "schema": "forestbridge_vr_goal/v1",
            "sequence": sequence,
            "relay_monotonic_s": time.monotonic(),
            "arm": getattr(goal, "arm", None),
            "mode": mode,
            "target_position": target,
            "wrist_roll_deg": getattr(goal, "wrist_roll_deg", None),
            "wrist_flex_deg": getattr(goal, "wrist_flex_deg", None),
            "gripper_closed": getattr(goal, "gripper_closed", None),
            "metadata": metadata,
        }

    async def _broadcast_goal(self, goal: object) -> None:
        # A position goal is a complete fresh sample, including trigger/grip.
        # Trigger-only edge events must not replace that sample.
        if getattr(goal, "arm", None) not in {"left", "right"}:
            return
        if getattr(goal, "target_position", None) is None:
            return
        self.sequence += 1
        line = (
            json.dumps(self._goal_payload(goal, self.sequence), separators=(",", ":"))
            + "\n"
        ).encode("utf-8")
        dead: list[asyncio.StreamWriter] = []
        for writer in list(self.relay_clients):
            try:
                writer.write(line)
                await writer.drain()
            except (ConnectionError, BrokenPipeError):
                dead.append(writer)
        for writer in dead:
            self.relay_clients.discard(writer)
            writer.close()

    async def monitor_commands(self) -> None:
        print("Relaying fresh LEFT/RIGHT controller samples...")
        while self.is_running:
            try:
                goal = await asyncio.wait_for(self.command_queue.get(), timeout=1.0)
                with self._goal_lock:
                    if goal.arm == "left":
                        self.left_goal = goal
                    elif goal.arm == "right":
                        self.right_goal = goal
                    elif goal.arm == "headset":
                        self.headset_goal = goal
                    self.latest_goal = goal
                await self._broadcast_goal(goal)
            except asyncio.TimeoutError:
                continue

    async def start_monitoring(self) -> None:
        print("Starting XLeVR + motor-safe relay...")
        if not self.initialize():
            raise RuntimeError("XLeVR initialization failed")
        try:
            self.relay_server = await asyncio.start_server(
                self._accept_relay_client, self.relay_bind, self.relay_port
            )
            print(f"Controller relay: {self.relay_bind}:{self.relay_port}")
            await self.https_server.start()
            await self.vr_server.start()
            self.is_running = True
            host = (
                get_local_ip()
                if self.config.host_ip == "0.0.0.0"
                else self.config.host_ip
            )
            print(f"Quest URL: https://{host}:{self.config.https_port}")
            await self.monitor_commands()
        finally:
            await self.stop_monitoring()

    async def stop_monitoring(self) -> None:
        self.is_running = False
        for writer in list(self.relay_clients):
            writer.close()
        self.relay_clients.clear()
        if self.relay_server is not None:
            self.relay_server.close()
            await self.relay_server.wait_closed()
        await super().stop_monitoring()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--relay-bind", default="0.0.0.0")
    parser.add_argument("--relay-port", type=int, default=8844)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if not 1 <= args.relay_port <= 65535:
        raise SystemExit("--relay-port must be between 1 and 65535")
    asyncio.run(QuestRelayMonitor(args.relay_bind, args.relay_port).start_monitoring())
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
