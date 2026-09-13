#!/usr/bin/env python3
"""Safely map Quest controller deltas to both XLeRobot arms.

LEFT controls the black arm and RIGHT controls the white arm. Each hand moves
its arm only while that controller's side grip is held. Every command is
relative to the robot and controller poses captured at clutch engagement.
"""

from __future__ import annotations

import argparse
import json
import math
import select
import socket
import sys
import termios
import threading
import time
import tty
from dataclasses import dataclass

ARM_JOINTS = (
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
    "gripper",
)
MOTION_JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex")


@dataclass(frozen=True)
class ControllerSample:
    position: tuple[float, float, float]
    wrist_flex_deg: float
    trigger: float
    grip_active: bool
    received_s: float
    sequence: int
    gamepad_buttons: tuple[float, ...] = ()
    tracking_active: bool = False
    source_debug: str = ""


class GoalReceiver:
    def __init__(self, host: str, port: int):
        self.host = host
        self.port = port
        self._lock = threading.Lock()
        self._latest: dict[str, ControllerSample] = {}
        self._stop = threading.Event()
        self._error: Exception | None = None
        self._socket: socket.socket | None = None
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        self._socket = socket.create_connection((self.host, self.port), timeout=5.0)
        self._socket.settimeout(0.5)
        self._thread = threading.Thread(
            target=self._run, name="vr-goal-receiver", daemon=True
        )
        self._thread.start()

    def _run(self) -> None:
        assert self._socket is not None
        buffer = b""
        try:
            while not self._stop.is_set():
                try:
                    chunk = self._socket.recv(65536)
                except socket.timeout:
                    continue
                if not chunk:
                    raise ConnectionError("VR relay closed the connection")
                buffer += chunk
                while b"\n" in buffer:
                    line, buffer = buffer.split(b"\n", 1)
                    self._consume(line)
        except Exception as exc:
            if not self._stop.is_set():
                self._error = exc

    def _consume(self, line: bytes) -> None:
        payload = json.loads(line)
        if payload.get("schema") != "forestbridge_vr_goal/v1":
            return
        side = payload.get("arm")
        if side not in {"left", "right"}:
            return
        metadata = payload.get("metadata") or {}
        position = metadata.get("vr_position") or payload.get("target_position")
        if not isinstance(position, list) or len(position) != 3:
            return
        values = tuple(float(value) for value in position)
        wrist_flex = float(payload.get("wrist_flex_deg") or 0.0)
        trigger = float(metadata.get("trigger", 0.0))
        gamepad_buttons = tuple(
            float(value) for value in metadata.get("gamepad_buttons", [])
        )
        if not all(
            math.isfinite(v)
            for v in (*values, wrist_flex, trigger, *gamepad_buttons)
        ):
            return
        sample = ControllerSample(
            position=values,
            wrist_flex_deg=wrist_flex,
            trigger=max(0.0, min(1.0, trigger)),
            grip_active=bool(metadata.get("grip_active", False)),
            received_s=time.monotonic(),
            sequence=int(payload.get("sequence", 0)),
            gamepad_buttons=gamepad_buttons,
            tracking_active=bool(metadata.get("tracking_active", False)),
            source_debug=json.dumps(
                metadata.get("source_debug", {}),
                sort_keys=True,
                separators=(",", ":"),
            ),
        )
        with self._lock:
            self._latest[side] = sample

    def snapshot(self) -> tuple[dict[str, ControllerSample], Exception | None]:
        with self._lock:
            return dict(self._latest), self._error

    def close(self) -> None:
        self._stop.set()
        if self._socket is not None:
            try:
                self._socket.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            self._socket.close()
        if self._thread is not None:
            self._thread.join(timeout=2.0)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--relay-host", default="172.17.0.1")
    parser.add_argument("--relay-port", type=int, default=8844)
    parser.add_argument("--black-port")
    parser.add_argument("--white-port")
    parser.add_argument("--black-id", default="black_arm")
    parser.add_argument("--white-id", default="white_arm_leader_follow")
    parser.add_argument(
        "--joints",
        nargs="+",
        choices=MOTION_JOINTS,
        default=["shoulder_pan"],
    )
    parser.add_argument("--duration-s", type=float, default=45.0)
    parser.add_argument("--fps", type=float, default=20.0)
    parser.add_argument("--stale-timeout-s", type=float, default=0.35)
    parser.add_argument("--initial-vr-wait-s", type=float, default=5.0)
    parser.add_argument("--max-delta-deg", type=float, default=3.0)
    parser.add_argument("--max-speed-deg-s", type=float, default=5.0)
    parser.add_argument("--translation-gain-deg-m", type=float, default=60.0)
    parser.add_argument("--wrist-gain", type=float, default=0.5)
    parser.add_argument("--tracking-error-deg", type=float, default=12.0)
    parser.add_argument("--dry-run", action="store_true")
    return parser.parse_args()


def positions(observation: dict[str, object]) -> dict[str, float]:
    result = {
        key.removesuffix(".pos"): float(value)
        for key, value in observation.items()
        if key.endswith(".pos")
    }
    missing = [joint for joint in ARM_JOINTS if joint not in result]
    if missing:
        raise RuntimeError(f"missing joint observations: {missing}")
    return result


def normalized_bounds(robot: object, joint: str) -> tuple[float, float]:
    calibration = robot.calibration[joint]
    if joint == "gripper":
        return (0.0, 100.0)
    span = (calibration.range_max - calibration.range_min) * 360.0 / 4095.0
    return (-span / 2.0, span / 2.0)


def seed_goals_from_feedback(robot: object) -> None:
    present = robot.bus.sync_read("Present_Position", ARM_JOINTS, normalize=False)
    for joint, value in present.items():
        calibration = robot.calibration[joint]
        raw = max(calibration.range_min, min(calibration.range_max, int(value)))
        robot.bus.write(
            "Goal_Position", joint, raw, normalize=False, num_retry=2
        )
        readback = int(
            robot.bus.read("Goal_Position", joint, normalize=False, num_retry=2)
        )
        if readback != raw:
            raise RuntimeError(
                f"{joint} raw goal seed mismatch: {raw} != {readback}"
            )


def configure_torque_free(robot: object) -> None:
    from lerobot.motors.feetech import OperatingMode

    robot.bus.disable_torque()
    for joint in ARM_JOINTS:
        robot.bus.write("Operating_Mode", joint, OperatingMode.POSITION.value)
        robot.bus.write("P_Coefficient", joint, 16)
        robot.bus.write("I_Coefficient", joint, 0)
        robot.bus.write("D_Coefficient", joint, 32)
    seed_goals_from_feedback(robot)


def controller_target(
    sample: ControllerSample,
    controller_origin: ControllerSample,
    command_origin: dict[str, float],
    session_bounds: dict[str, tuple[float, float]],
    enabled_joints: set[str],
    translation_gain: float,
    wrist_gain: float,
) -> dict[str, float]:
    dx = sample.position[0] - controller_origin.position[0]
    dy = sample.position[1] - controller_origin.position[1]
    dz = sample.position[2] - controller_origin.position[2]
    requested = dict(command_origin)
    # Quest axes: +x right, +y up, and forward movement makes z more negative.
    deltas = {
        "shoulder_pan": dx * translation_gain,
        "shoulder_lift": dy * translation_gain,
        "elbow_flex": -dz * translation_gain,
        "wrist_flex": (
            sample.wrist_flex_deg - controller_origin.wrist_flex_deg
        )
        * wrist_gain,
    }
    for joint in enabled_joints:
        lower, upper = session_bounds[joint]
        requested[joint] = max(
            lower, min(upper, command_origin[joint] + deltas[joint])
        )
    return requested


def slew(
    command: dict[str, float],
    target: dict[str, float],
    enabled_joints: set[str],
    step: float,
) -> dict[str, float]:
    result = dict(command)
    for joint in enabled_joints:
        delta = max(-step, min(step, target[joint] - command[joint]))
        result[joint] += delta
    return result


def require_fresh(
    latest: dict[str, ControllerSample], timeout_s: float
) -> dict[str, ControllerSample]:
    now = time.monotonic()
    missing = [side for side in ("left", "right") if side not in latest]
    if missing:
        raise RuntimeError(f"missing Quest samples: {', '.join(missing)}")
    stale = [
        side for side in ("left", "right")
        if now - latest[side].received_s > timeout_s
    ]
    if stale:
        raise RuntimeError(f"stale Quest samples: {', '.join(stale)}")
    untracked = [
        side for side in ("left", "right")
        if not latest[side].tracking_active
    ]
    if untracked:
        raise RuntimeError(
            f"Quest controller tracking lost: {', '.join(untracked)}"
        )
    return latest


def wait_for_fresh(
    receiver: GoalReceiver, stale_timeout_s: float, wait_s: float
) -> dict[str, ControllerSample]:
    deadline = time.monotonic() + wait_s
    last_error: RuntimeError | None = None
    while time.monotonic() < deadline:
        latest, receiver_error = receiver.snapshot()
        if receiver_error:
            raise receiver_error
        try:
            return require_fresh(latest, stale_timeout_s)
        except RuntimeError as exc:
            last_error = exc
            time.sleep(0.02)
    raise RuntimeError(
        f"no fresh dual-controller data within {wait_s:.1f}s: {last_error}"
    )


def dry_run(receiver: GoalReceiver, duration_s: float) -> int:
    print("Read-only check: move both hands and press/release each side grip.")
    started = time.monotonic()
    last_print = 0.0
    last_source_debug = {"left": None, "right": None}
    while time.monotonic() - started < duration_s:
        latest, error = receiver.snapshot()
        if error:
            raise error
        now = time.monotonic()
        if now - last_print >= 0.5:
            parts = []
            for side in ("left", "right"):
                sample = latest.get(side)
                parts.append(
                    (
                        f"{side.upper()}="
                        f"{'TRACK' if sample.tracking_active else 'LOST'}/"
                        f"{'GRIP' if sample.grip_active else 'open'} "
                        f"pos=("
                        + ",".join(f"{value:+.3f}" for value in sample.position)
                        + ") "
                        f"buttons="
                        + ",".join(
                            f"{index}:{value:.2f}"
                            for index, value in enumerate(sample.gamepad_buttons)
                            if value > 0.05
                        )
                    )
                    if sample
                    else f"{side.upper()}=missing"
                )
            print(" | ".join(parts))
            for side in ("left", "right"):
                sample = latest.get(side)
                if sample and sample.source_debug != last_source_debug[side]:
                    print(f"{side.upper()} source={sample.source_debug}")
                    last_source_debug[side] = sample.source_debug
            last_print = now
        time.sleep(0.02)
    return 0


def main() -> int:
    args = parse_args()
    positive = (
        args.duration_s,
        args.fps,
        args.stale_timeout_s,
        args.initial_vr_wait_s,
        args.max_delta_deg,
        args.max_speed_deg_s,
        args.translation_gain_deg_m,
        args.wrist_gain,
        args.tracking_error_deg,
    )
    if any(not math.isfinite(value) or value <= 0 for value in positive):
        raise SystemExit(
            "all timing, gain, speed, range, and error values must be positive"
        )

    receiver = GoalReceiver(args.relay_host, args.relay_port)
    print(f"Connecting VR relay: {args.relay_host}:{args.relay_port}")
    receiver.start()
    if args.dry_run:
        try:
            return dry_run(receiver, args.duration_s)
        finally:
            receiver.close()

    if not sys.stdin.isatty():
        raise SystemExit("interactive TTY required")
    from portutil import BOARDS, PortResolutionError, resolve_port

    try:
        black_port = resolve_port(BOARDS["black"], override=args.black_port)
        white_port = resolve_port(BOARDS["white"], override=args.white_port)
    except PortResolutionError as exc:
        raise SystemExit(str(exc)) from exc
    if black_port == white_port:
        raise SystemExit("black and white ports resolved to the same device")

    from lerobot.robots.so_follower.config_so_follower import SO100FollowerConfig
    from lerobot.robots.so_follower.so_follower import SO100Follower

    robots = {
        "left": SO100Follower(
            SO100FollowerConfig(
                port=black_port,
                id=args.black_id,
                disable_torque_on_disconnect=True,
                max_relative_target=None,
            )
        ),
        "right": SO100Follower(
            SO100FollowerConfig(
                port=white_port,
                id=args.white_id,
                disable_torque_on_disconnect=True,
                max_relative_target=None,
            )
        ),
    }
    connected: list[object] = []
    enabled: list[object] = []
    terminal_state = None
    try:
        for side, robot in robots.items():
            robot.bus.connect()
            connected.append(robot)
            robot.bus.disable_torque()
            if not robot.is_calibrated:
                raise RuntimeError(
                    f"{side} arm calibration does not match its motors"
                )
            configure_torque_free(robot)

        wait_for_fresh(
            receiver, args.stale_timeout_s, args.initial_vr_wait_s
        )
        starts = {
            side: positions(robot.get_observation())
            for side, robot in robots.items()
        }
        commands = {side: dict(pose) for side, pose in starts.items()}
        targets = {side: dict(pose) for side, pose in starts.items()}
        enabled_joints = set(args.joints)
        bounds: dict[str, dict[str, tuple[float, float]]] = {}
        for side, robot in robots.items():
            bounds[side] = {}
            for joint in enabled_joints:
                global_low, global_high = normalized_bounds(robot, joint)
                bounds[side][joint] = (
                    max(
                        global_low,
                        starts[side][joint] - args.max_delta_deg,
                    ),
                    min(
                        global_high,
                        starts[side][joint] + args.max_delta_deg,
                    ),
                )

        print("\nQuest dual-controller data is fresh; both arms are torque-free.")
        print("LEFT -> black arm, RIGHT -> white arm; hold side grip to move.")
        print(
            f"First-test limits: joints={','.join(args.joints)}, "
            f"each joint +/-{args.max_delta_deg:.1f} deg, "
            f"speed <= {args.max_speed_deg_s:.1f} deg/s, "
            f"duration <= {args.duration_s:.0f}s."
        )
        print(
            "Release grip to hold; stale VR data immediately releases both arms."
        )
        if input(
            "Clear the workspace and prepare the 12V cutoff, then type ARM: "
        ).strip() != "ARM":
            print("Cancelled; arm torque was never enabled.")
            return 0

        # Recheck after the operator prompt so stale browser data cannot arm.
        latest, error = receiver.snapshot()
        if error:
            raise error
        require_fresh(latest, args.stale_timeout_s)
        for robot in robots.values():
            seed_goals_from_feedback(robot)
            robot.bus.enable_torque(list(ARM_JOINTS))
            enabled.append(robot)

        terminal_state = termios.tcgetattr(sys.stdin.fileno())
        tty.setcbreak(sys.stdin.fileno())
        origins: dict[str, ControllerSample | None] = {
            "left": None,
            "right": None,
        }
        command_origins: dict[str, dict[str, float] | None] = {
            "left": None,
            "right": None,
        }
        period = 1.0 / args.fps
        step = args.max_speed_deg_s / args.fps
        started = time.monotonic()
        last_print = -1.0
        print(
            "ARMED. Hold side grip and move; q/Esc/Ctrl-C stops and releases torque."
        )
        while time.monotonic() - started < args.duration_s:
            loop_started = time.monotonic()
            readable, _, _ = select.select([sys.stdin], [], [], 0)
            if readable and sys.stdin.read(1).lower() in {"q", "\x1b"}:
                break
            latest, error = receiver.snapshot()
            if error:
                raise error
            require_fresh(latest, args.stale_timeout_s)

            for side, sample in latest.items():
                if not sample.grip_active:
                    origins[side] = None
                    command_origins[side] = None
                    targets[side] = dict(commands[side])
                    continue
                if origins[side] is None:
                    origins[side] = sample
                    command_origins[side] = dict(commands[side])
                assert command_origins[side] is not None
                targets[side] = controller_target(
                    sample,
                    origins[side],
                    command_origins[side],
                    bounds[side],
                    enabled_joints,
                    args.translation_gain_deg_m,
                    args.wrist_gain,
                )

            for side, robot in robots.items():
                commands[side] = slew(
                    commands[side], targets[side], enabled_joints, step
                )
                robot.bus.sync_write(
                    "Goal_Position",
                    {
                        joint: commands[side][joint]
                        for joint in enabled_joints
                    },
                )
                observed = positions(robot.get_observation())
                errors = {
                    joint: abs(commands[side][joint] - observed[joint])
                    for joint in enabled_joints
                }
                worst = max(errors, key=errors.get)
                if errors[worst] > args.tracking_error_deg:
                    raise RuntimeError(
                        f"{side} {worst} tracking error "
                        f"{errors[worst]:.1f} deg > "
                        f"{args.tracking_error_deg:.1f} deg"
                    )

            elapsed = time.monotonic() - started
            if elapsed - last_print >= 0.5:
                status = []
                for side in ("left", "right"):
                    delta = " ".join(
                        f"{joint}="
                        f"{commands[side][joint] - starts[side][joint]:+.1f}deg"
                        for joint in args.joints
                    )
                    status.append(f"{side.upper()}[{delta}]")
                print(
                    f"\r{elapsed:5.1f}s " + " | ".join(status),
                    end="",
                    flush=True,
                )
                last_print = elapsed
            sleep_s = period - (time.monotonic() - loop_started)
            if sleep_s > 0:
                time.sleep(sleep_s)
        print("\nVR dual-arm test finished.")
        return 0
    finally:
        if terminal_state is not None:
            termios.tcsetattr(
                sys.stdin.fileno(), termios.TCSADRAIN, terminal_state
            )
        for robot in enabled:
            try:
                robot.bus.disable_torque(num_retry=3)
            except Exception as exc:
                print(
                    f"WARNING: torque release failed; cut 12V: {exc}",
                    file=sys.stderr,
                )
        for robot in reversed(connected):
            try:
                robot.bus.disconnect(disable_torque=False)
            except Exception:
                pass
        receiver.close()
        if enabled:
            print("Both arms were sent torque-disable commands.")


if __name__ == "__main__":
    raise SystemExit(main())
