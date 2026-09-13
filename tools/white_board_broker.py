#!/usr/bin/env python3
"""Unix-socket broker for the shared white arm/base controller.

Run this as the only process with ``/dev/ttyACM0`` mapped.  ACT and Nav2
processes talk to its Unix socket instead of opening the serial device.  Use
``--simulate`` for an entirely offline smoke test.
"""

from __future__ import annotations

import argparse
import json
import os
import signal
import socketserver
import sys
import time
from pathlib import Path
from typing import Any, Mapping

try:
    from .white_board_transport import (
        ARM_JOINTS,
        RequestError,
        SafetyLimits,
        SimulatedWhiteBoardBackend,
        WhiteBoardController,
    )
except ImportError:
    from white_board_transport import (
        ARM_JOINTS,
        RequestError,
        SafetyLimits,
        SimulatedWhiteBoardBackend,
        WhiteBoardController,
    )


DEFAULT_SOCKET = Path("/data/runtime/forestbridge-white-board.sock")
POSITION_JOINTS = tuple(name for name in ARM_JOINTS if name != "wrist_roll")
WRIST = "wrist_roll"


class LeRobotWhiteBoardBackend:
    """Hardware adapter used only inside the LeRobot deployment image."""

    def __init__(self, *, port_override: str | None, robot_id: str) -> None:
        # Imports are delayed so --simulate and unit tests need neither Torch
        # nor the servo SDK.
        from act_checkpoint_dry_run import (
            positions_from_single_raw_sync,
            wait_for_stable_wrist_raw,
        )
        from base_keyboard import (
            GOAL_VEL,
            TORQUE,
            WHEEL_IDS,
            encode_sm,
            prepare_wheels_stopped,
            require_servo_success,
            write_wheel_velocities,
        )
        from nav2_supervised_base_execute import read_wheel_velocity_raw
        from black_leads_white_wrap_safe import (
            configure_white_torque_free,
            seed_position_goals_from_feedback,
        )
        from portutil import BOARDS, PortResolutionError, resolve_port

        from lerobot.robots.so_follower.config_so_follower import SO100FollowerConfig
        from lerobot.robots.so_follower.so_follower import SO100Follower
        from scservo_sdk import COMM_SUCCESS, GroupSyncWrite

        try:
            port = resolve_port(BOARDS["white"], override=port_override)
        except PortResolutionError as exc:
            raise RuntimeError(str(exc)) from exc
        self.robot = SO100Follower(
            SO100FollowerConfig(
                port=port,
                id=robot_id,
                disable_torque_on_disconnect=False,
                max_relative_target=None,
            )
        )
        self.robot.bus.connect()
        if not self.robot.is_calibrated:
            self.robot.bus.disconnect(disable_torque=False)
            raise RuntimeError(f"white motor registers do not match {robot_id}")

        self._positions_from_raw = positions_from_single_raw_sync
        self._wait_wrist = wait_for_stable_wrist_raw
        self._configure_arm = configure_white_torque_free
        self._seed_arm = seed_position_goals_from_feedback
        self._wheel_ids = list(WHEEL_IDS)
        self._encode_sm = encode_sm
        self._prepare_wheels = prepare_wheels_stopped
        self._require_success = require_servo_success
        self._write_wheels = write_wheel_velocities
        self._read_wheels = read_wheel_velocity_raw
        self._comm_success = COMM_SUCCESS
        self._torque_address = TORQUE
        self._port = self.robot.bus.port_handler
        self._packet = self.robot.bus.packet_handler
        self._group_factory = GroupSyncWrite
        self._wheel_writer = GroupSyncWrite(
            self._port, self._packet, GOAL_VEL, 2
        )
        self._closed = False

    def arm_prepare(self, *, preserve_torque: bool) -> None:
        if preserve_torque:
            # Pick left the wrist in velocity mode and all six servos enabled.
            # Merely refresh the existing position targets before Place starts.
            current = self.arm_positions()
            self.arm_command(current)
            return
        self._configure_arm(self.robot)
        self._wait_wrist(self.robot.bus)
        self._seed_arm(self.robot)

    def arm_enable(self) -> None:
        self.robot.bus.enable_torque(list(POSITION_JOINTS))
        self.robot.bus.enable_torque(WRIST)

    def arm_positions(self) -> dict[str, float]:
        positions, _raw = self._positions_from_raw(self.robot)
        return {name: float(positions[name]) for name in ARM_JOINTS}

    def arm_snapshot(self) -> tuple[dict[str, float], dict[str, int]]:
        positions, raw = self._positions_from_raw(self.robot)
        return (
            {name: float(positions[name]) for name in ARM_JOINTS},
            {name: int(raw[name]) for name in ARM_JOINTS},
        )

    def arm_command(
        self, positions: Mapping[str, float], *, wrist_velocity_raw: int = 0
    ) -> None:
        positional = {
            name: float(value)
            for name, value in positions.items()
            if name in POSITION_JOINTS
        }
        if positional:
            self.robot.bus.sync_write("Goal_Position", positional)
        self.robot.bus.write(
            "Goal_Velocity",
            WRIST,
            int(wrist_velocity_raw),
            normalize=False,
            num_retry=3,
        )

    def arm_read(self, register: str, motor: str, *, normalize: bool) -> Any:
        return self.robot.bus.read(
            register, motor, normalize=normalize, num_retry=2
        )

    def arm_sync_read(
        self, register: str, motors: list[str], *, normalize: bool
    ) -> dict[str, Any]:
        return self.robot.bus.sync_read(register, motors, normalize=normalize)

    def arm_release(self) -> None:
        self.robot.bus.write(
            "Goal_Velocity", WRIST, 0, normalize=False, num_retry=3
        )
        self.robot.bus.disable_torque(list(ARM_JOINTS), num_retry=3)

    def arm_health(self) -> dict[str, Any]:
        positions = self.arm_positions()
        temperatures: dict[str, float] = {}
        statuses: dict[str, int] = {}
        for name in ARM_JOINTS:
            temperatures[name] = float(
                self.robot.bus.read(
                    "Present_Temperature", name, normalize=False, num_retry=2
                )
            )
            statuses[name] = int(
                self.robot.bus.read("Status", name, normalize=False, num_retry=2)
            )
        nonzero = {name: value for name, value in statuses.items() if value != 0}
        return {
            "positions": positions,
            "temperatures_c": temperatures,
            "status_nonzero": nonzero,
        }

    def wheels_prepare(self) -> None:
        self._prepare_wheels(
            self._packet,
            self._port,
            self._comm_success,
            self._group_factory,
        )

    def wheels_command(self, signed_raw: list[int]) -> None:
        encoded = [self._encode_sm(value) for value in signed_raw]
        self._write_wheels(
            self._wheel_writer, self._port, encoded, self._comm_success
        )

    def wheels_read(self) -> dict[int, int]:
        return self._read_wheels(
            self._packet, self._port, self._comm_success
        )

    def wheels_stop_release(self) -> None:
        errors: list[str] = []
        brake_deadline = time.monotonic() + 0.8
        while time.monotonic() < brake_deadline:
            try:
                self._write_wheels(
                    self._wheel_writer, self._port, [0, 0, 0], self._comm_success
                )
            except Exception as exc:  # still attempt torque-off on every wheel
                errors.append(f"wheel broadcast zero failed: {exc}")
            time.sleep(0.10)
        for motor_id in self._wheel_ids:
            try:
                communication = self._packet.write1ByteTxOnly(
                    self._port, motor_id, self._torque_address, 0
                )
                self._require_success(
                    "disable wheel torque",
                    motor_id,
                    communication,
                    0,
                    self._comm_success,
                )
            except Exception as exc:
                errors.append(str(exc))
        if errors:
            raise RuntimeError("; ".join(errors))

    def close(self) -> None:
        if self._closed:
            return
        self.robot.bus.disconnect(disable_torque=False)
        self._closed = True


class _OneRequestHandler(socketserver.StreamRequestHandler):
    """One JSON line per connection keeps the controller loop non-blocking."""

    def handle(self) -> None:
        raw = self.rfile.readline(1024 * 1024)
        if not raw:
            return
        try:
            request = json.loads(raw)
            if not isinstance(request, dict):
                raise RequestError("request must be a JSON object")
            result = self.server.controller.handle(request)  # type: ignore[attr-defined]
            response = {"ok": True, "result": result}
        except (RequestError, ValueError, json.JSONDecodeError) as exc:
            response = {"ok": False, "error": str(exc), "error_type": "request"}
        except Exception as exc:
            # Hardware errors are visible to the caller. The subsequent tick
            # continues supervision and the outer loop remains alive.
            response = {
                "ok": False,
                "error": f"{type(exc).__name__}: {exc}",
                "error_type": "backend",
            }
        self.wfile.write((json.dumps(response) + "\n").encode("utf-8"))


class WhiteBoardUnixServer(socketserver.UnixStreamServer):
    allow_reuse_address = True

    def __init__(self, path: str, controller: WhiteBoardController) -> None:
        self.controller = controller
        super().__init__(path, _OneRequestHandler)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--socket", type=Path, default=DEFAULT_SOCKET)
    parser.add_argument("--white-port")
    parser.add_argument("--white-id", default="white_arm_leader_follow")
    parser.add_argument("--simulate", action="store_true")
    parser.add_argument("--tick-hz", type=float, default=20.0)
    parser.add_argument("--arm-command-timeout-s", type=float, default=0.75)
    parser.add_argument("--wheel-command-timeout-s", type=float, default=0.50)
    parser.add_argument("--carry-timeout-s", type=float, default=900.0)
    parser.add_argument("--temperature-warning-c", type=float, default=55.0)
    parser.add_argument("--temperature-critical-c", type=float, default=65.0)
    parser.add_argument("--hold-tracking-error-deg", type=float, default=12.0)
    parser.add_argument("--health-interval-s", type=float, default=1.0)
    parser.add_argument(
        "--release-arm-on-shutdown",
        action="store_true",
        help="explicitly release IDs 1-6 when the broker exits (may drop a cup)",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if not math_is_positive(args.tick_hz):
        raise SystemExit("--tick-hz must be finite and positive")
    limits = SafetyLimits(
        arm_command_timeout_s=args.arm_command_timeout_s,
        wheel_command_timeout_s=args.wheel_command_timeout_s,
        carry_timeout_s=args.carry_timeout_s,
        temperature_warning_c=args.temperature_warning_c,
        temperature_critical_c=args.temperature_critical_c,
        hold_tracking_error_deg=args.hold_tracking_error_deg,
        health_interval_s=args.health_interval_s,
    )
    backend: Any
    if args.simulate:
        backend = SimulatedWhiteBoardBackend()
    else:
        backend = LeRobotWhiteBoardBackend(
            port_override=args.white_port,
            robot_id=args.white_id,
        )
    controller = WhiteBoardController(backend, limits=limits)
    socket_path = args.socket
    socket_path.parent.mkdir(parents=True, exist_ok=True)
    if socket_path.exists():
        socket_path.unlink()

    stop = False

    def request_stop(_signum: int, _frame: object) -> None:
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    server: WhiteBoardUnixServer | None = None
    try:
        server = WhiteBoardUnixServer(str(socket_path), controller)
        os.chmod(socket_path, 0o660)
        server.timeout = 1.0 / args.tick_hz
        print(
            json.dumps(
                {
                    "event": "WHITE_BOARD_BROKER_READY",
                    "socket": str(socket_path),
                    "simulate": bool(args.simulate),
                    "pid": os.getpid(),
                }
            ),
            flush=True,
        )
        while not stop:
            server.handle_request()
            try:
                controller.tick()
            except Exception as exc:
                print(
                    json.dumps(
                        {
                            "event": "WHITE_BOARD_BROKER_TICK_ERROR",
                            "error": f"{type(exc).__name__}: {exc}",
                        }
                    ),
                    file=sys.stderr,
                    flush=True,
                )
    finally:
        if server is not None:
            server.server_close()
        try:
            controller.close(release_arm=bool(args.release_arm_on_shutdown))
        finally:
            if socket_path.exists():
                socket_path.unlink()
    return 0


def math_is_positive(value: float) -> bool:
    try:
        number = float(value)
    except (TypeError, ValueError):
        return False
    return number > 0 and number < float("inf")


if __name__ == "__main__":
    raise SystemExit(main())
