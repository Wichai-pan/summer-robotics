#!/usr/bin/env python3
"""Client and operator CLI for the white-controller carry broker."""

from __future__ import annotations

import argparse
import json
import socket
from pathlib import Path
from typing import Any, Mapping

try:
    from .white_board_transport import ARM_JOINTS
except ImportError:
    from white_board_transport import ARM_JOINTS


DEFAULT_SOCKET = Path("/data/runtime/forestbridge-white-board.sock")


class BrokerError(RuntimeError):
    pass


class WhiteBoardClient:
    def __init__(self, socket_path: str | Path = DEFAULT_SOCKET, timeout_s: float = 2.0):
        self.socket_path = str(socket_path)
        self.timeout_s = float(timeout_s)

    def call(self, operation: str, **payload: Any) -> dict[str, Any]:
        request = {"op": operation, **payload}
        encoded = (json.dumps(request, separators=(",", ":")) + "\n").encode()
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as connection:
            connection.settimeout(self.timeout_s)
            connection.connect(self.socket_path)
            connection.sendall(encoded)
            response_bytes = bytearray()
            while b"\n" not in response_bytes:
                chunk = connection.recv(65536)
                if not chunk:
                    break
                response_bytes.extend(chunk)
        if not response_bytes:
            raise BrokerError("white-board broker returned no response")
        try:
            response = json.loads(response_bytes.split(b"\n", 1)[0])
        except json.JSONDecodeError as exc:
            raise BrokerError("white-board broker returned invalid JSON") from exc
        if not isinstance(response, dict) or response.get("ok") is not True:
            detail = response.get("error") if isinstance(response, dict) else response
            raise BrokerError(str(detail or "white-board broker request failed"))
        result = response.get("result")
        if not isinstance(result, dict):
            raise BrokerError("white-board broker returned no result object")
        return result

    def status(self) -> dict[str, Any]:
        return self.call("status")

    def begin_pick(self) -> dict[str, Any]:
        return self.call("begin_pick")

    def begin_folded_return(
        self, positions: Mapping[str, float]
    ) -> dict[str, Any]:
        return self.call("begin_folded_return", positions=dict(positions))

    def arm_command(
        self, mission_id: str, positions: Mapping[str, float]
    ) -> dict[str, Any]:
        return self.call(
            "arm_command", mission_id=mission_id, positions=dict(positions)
        )

    def begin_carry(
        self,
        mission_id: str,
        positions: Mapping[str, float] | None = None,
    ) -> dict[str, Any]:
        payload: dict[str, Any] = {"mission_id": mission_id}
        if positions is not None:
            payload["positions"] = dict(positions)
        return self.call("begin_carry", **payload)

    def begin_navigation(self, mission_id: str) -> dict[str, Any]:
        return self.call("begin_navigation", mission_id=mission_id)

    def wheel_command(
        self, mission_id: str, signed_raw: list[int]
    ) -> dict[str, Any]:
        return self.call(
            "wheel_command", mission_id=mission_id, signed_raw=signed_raw
        )

    def wheels_read(self, mission_id: str) -> dict[int, int]:
        result = self.call("wheel_read", mission_id=mission_id)
        return {
            int(motor_id): int(value)
            for motor_id, value in result["signed_raw"].items()
        }

    def end_navigation(self, mission_id: str) -> dict[str, Any]:
        return self.call("end_navigation", mission_id=mission_id)

    def abort_navigation(self, mission_id: str, reason: str) -> dict[str, Any]:
        return self.call(
            "abort_navigation", mission_id=mission_id, reason=reason
        )

    def stop_base_preserve_arm(
        self, mission_id: str, reason: str = "operator requested base stop"
    ) -> dict[str, Any]:
        return self.call(
            "stop_base_preserve_arm", mission_id=mission_id, reason=reason
        )

    def begin_place(self, mission_id: str) -> dict[str, Any]:
        return self.call("begin_place", mission_id=mission_id)

    def complete_place(self, mission_id: str) -> dict[str, Any]:
        return self.call("complete_place", mission_id=mission_id)


class BrokerArmBus:
    """Small LeRobot-bus-shaped adapter used by the existing ACT runner."""

    def __init__(self, client: WhiteBoardClient) -> None:
        self.client = client
        self.mission_id: str | None = None
        self.torque_enabled = False

    def connect(self) -> None:
        self.client.status()

    def disconnect(self, *, disable_torque: bool = False) -> None:
        # The long-lived broker, not an ACT client, owns torque lifecycle.
        del disable_torque

    def enable_torque(self, motors: Any = None, **_kwargs: Any) -> None:
        del motors
        if self.torque_enabled:
            return
        if not self.mission_id:
            raise BrokerError("ACT phase has not acquired a mission")
        self.client.call("arm_enable", mission_id=self.mission_id)
        self.torque_enabled = True

    def disable_torque(self, motors: Any = None, **_kwargs: Any) -> None:
        del motors

    def read(
        self,
        register: str,
        motor: str,
        *,
        normalize: bool = True,
        **_kwargs: Any,
    ) -> Any:
        result = self.client.call(
            "arm_read", register=register, motor=motor, normalize=normalize
        )
        return result["value"]

    def sync_read(
        self,
        register: str,
        motors: Any = None,
        *,
        normalize: bool = True,
        **_kwargs: Any,
    ) -> dict[str, Any]:
        names = list(ARM_JOINTS if motors is None else motors)
        result = self.client.call(
            "arm_sync_read", register=register, motors=names, normalize=normalize
        )
        return dict(result["values"])

    def sync_write(
        self, register: str, values: Mapping[str, float], **_kwargs: Any
    ) -> None:
        if register != "Goal_Position":
            raise BrokerError(f"broker bus does not allow sync write {register}")
        if not self.mission_id:
            raise BrokerError("ACT phase has not acquired a mission")
        self.client.arm_command(self.mission_id, values)

    def write(
        self,
        register: str,
        motor: str,
        value: Any,
        *,
        normalize: bool = True,
        **_kwargs: Any,
    ) -> None:
        del normalize
        if register == "Operating_Mode":
            # Mode setup/restoration belongs to the persistent hardware adapter.
            return
        if register != "Goal_Velocity" or motor != "wrist_roll":
            raise BrokerError(f"broker bus does not allow write {register} on {motor}")
        if not self.mission_id:
            # Preflight zero before begin_pick is harmless and unnecessary.
            if int(value) == 0:
                return
            raise BrokerError("ACT phase has not acquired a mission")
        self.client.call(
            "wrist_velocity",
            mission_id=self.mission_id,
            wrist_velocity_raw=int(value),
        )


class BrokerArmRobot:
    """Robot-shaped facade allowing ACT inference to reuse existing guards."""

    def __init__(self, client: WhiteBoardClient) -> None:
        self.client = client
        self.bus = BrokerArmBus(client)
        self.is_calibrated = True

    def begin_pick(self) -> str:
        result = self.client.begin_pick()
        mission = str(result["mission_id"])
        self.bus.mission_id = mission
        return mission

    def begin_place(self, mission_id: str) -> str:
        result = self.client.begin_place(mission_id)
        self.bus.mission_id = str(result["mission_id"])
        return self.bus.mission_id

    def snapshot(self) -> tuple[dict[str, float], dict[str, int]]:
        result = self.client.call("arm_snapshot")
        return (
            {name: float(value) for name, value in result["positions"].items()},
            {name: int(value) for name, value in result["raw"].items()},
        )

    def get_observation(self) -> dict[str, float]:
        positions = self.bus.sync_read("Present_Position", normalize=True)
        return {f"{name}.pos": float(value) for name, value in positions.items()}


def _joint_json(value: str) -> dict[str, float]:
    try:
        payload = json.loads(value)
    except json.JSONDecodeError as exc:
        raise argparse.ArgumentTypeError(str(exc)) from exc
    if not isinstance(payload, dict):
        raise argparse.ArgumentTypeError("positions must be a JSON object")
    unknown = set(payload) - set(ARM_JOINTS)
    if unknown:
        raise argparse.ArgumentTypeError(f"unknown joints: {sorted(unknown)}")
    try:
        return {str(name): float(position) for name, position in payload.items()}
    except (TypeError, ValueError) as exc:
        raise argparse.ArgumentTypeError("joint values must be numeric") from exc


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--socket", type=Path, default=DEFAULT_SOCKET)
    parser.add_argument("--timeout-s", type=float, default=2.0)
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("status")
    commands.add_parser("begin-pick")
    folded_return = commands.add_parser("begin-folded-return")
    folded_return.add_argument("--positions", required=True, type=_joint_json)
    arm = commands.add_parser("arm-command")
    arm.add_argument("--mission-id", required=True)
    arm.add_argument("--positions", required=True, type=_joint_json)
    carry = commands.add_parser("begin-carry")
    carry.add_argument("--mission-id", required=True)
    carry.add_argument("--positions", type=_joint_json)
    begin_nav = commands.add_parser("begin-navigation")
    begin_nav.add_argument("--mission-id", required=True)
    wheels = commands.add_parser("wheel-command")
    wheels.add_argument("--mission-id", required=True)
    wheels.add_argument("signed_raw", nargs=3, type=int)
    for name in ("end-navigation", "begin-place", "complete-place", "acknowledge-fault"):
        child = commands.add_parser(name)
        child.add_argument("--mission-id", required=True)
    abort = commands.add_parser("abort-navigation")
    abort.add_argument("--mission-id", required=True)
    abort.add_argument("--reason", required=True)
    emergency = commands.add_parser("emergency-release-all")
    emergency.add_argument("--mission-id", required=True)
    commands.add_parser("stop-base-active")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    client = WhiteBoardClient(args.socket, args.timeout_s)
    if args.command == "stop-base-active":
        status = client.status()
        mission_id = status.get("mission_id")
        if mission_id is None:
            print(json.dumps(status, indent=2, ensure_ascii=False))
            return 0
        result = client.stop_base_preserve_arm(str(mission_id))
        print(json.dumps(result, indent=2, ensure_ascii=False))
        return 0
    command = args.command.replace("-", "_")
    payload: dict[str, Any] = {}
    if hasattr(args, "mission_id"):
        payload["mission_id"] = args.mission_id
    if hasattr(args, "positions") and args.positions is not None:
        payload["positions"] = args.positions
    if hasattr(args, "signed_raw"):
        payload["signed_raw"] = args.signed_raw
    if hasattr(args, "reason"):
        payload["reason"] = args.reason
    result = client.call(command, **payload)
    print(json.dumps(result, indent=2, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
