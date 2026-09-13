#!/usr/bin/env python3
"""Stateful white-controller ownership for carry missions.

The white SO-100 arm (servo IDs 1-6) and mobile base (IDs 7-9) share one
serial controller.  This module keeps that controller owned by one long-lived
process while short-lived ACT and navigation clients request arm or wheel
operations.  The state machine deliberately distinguishes stopping the base
from releasing the arm so a navigation failure cannot drop a carried object.

The module has no LeRobot or ROS imports and is safe to exercise in unit tests.
The hardware adapter and Unix socket daemon live in ``white_board_broker.py``.
"""

from __future__ import annotations

import math
import time
import uuid
from dataclasses import dataclass
from enum import Enum
from typing import Any, Callable, Mapping, Protocol


ARM_JOINTS = (
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
    "gripper",
)


class CarryState(str, Enum):
    IDLE = "IDLE"
    HOMING = "HOMING"
    PICKING = "PICKING"
    CARRY_HOLD = "CARRY_HOLD"
    NAVIGATING = "NAVIGATING"
    PLACING = "PLACING"
    FAULT_HOLDING = "FAULT_HOLDING"


class WhiteBoardBackend(Protocol):
    """Hardware operations required by :class:`WhiteBoardController`."""

    def arm_prepare(self, *, preserve_torque: bool) -> None: ...

    def arm_enable(self) -> None: ...

    def arm_positions(self) -> dict[str, float]: ...

    def arm_snapshot(self) -> tuple[dict[str, float], dict[str, int]]: ...

    def arm_command(
        self, positions: Mapping[str, float], *, wrist_velocity_raw: int = 0
    ) -> None: ...

    def arm_read(self, register: str, motor: str, *, normalize: bool) -> Any: ...

    def arm_sync_read(
        self, register: str, motors: list[str], *, normalize: bool
    ) -> dict[str, Any]: ...

    def arm_release(self) -> None: ...

    def arm_health(self) -> dict[str, Any]: ...

    def wheels_prepare(self) -> None: ...

    def wheels_command(self, signed_raw: list[int]) -> None: ...

    def wheels_read(self) -> dict[int, int]: ...

    def wheels_stop_release(self) -> None: ...

    def close(self) -> None: ...


class RequestError(RuntimeError):
    """A client request is invalid for the current mission state."""


@dataclass(frozen=True)
class SafetyLimits:
    arm_command_timeout_s: float = 0.75
    wheel_command_timeout_s: float = 0.50
    carry_timeout_s: float = 900.0
    temperature_warning_c: float = 55.0
    temperature_critical_c: float = 65.0
    hold_tracking_error_deg: float = 12.0
    health_interval_s: float = 1.0
    homing_max_step_deg: float = 0.5
    homing_tolerance_deg: float = 1.5
    homing_timeout_s: float = 45.0

    def __post_init__(self) -> None:
        for name in (
            "arm_command_timeout_s",
            "wheel_command_timeout_s",
            "carry_timeout_s",
            "hold_tracking_error_deg",
            "health_interval_s",
            "homing_max_step_deg",
            "homing_tolerance_deg",
            "homing_timeout_s",
        ):
            if not math.isfinite(getattr(self, name)) or getattr(self, name) <= 0:
                raise ValueError(f"{name} must be finite and positive")
        if self.temperature_warning_c >= self.temperature_critical_c:
            raise ValueError("temperature warning must be below critical")


def _finite_joint_map(value: Any, *, require_all: bool) -> dict[str, float]:
    if not isinstance(value, Mapping):
        raise RequestError("positions must be a JSON object")
    unknown = sorted(set(value) - set(ARM_JOINTS))
    if unknown:
        raise RequestError(f"unknown arm joints: {', '.join(unknown)}")
    if require_all:
        missing = sorted(set(ARM_JOINTS) - set(value))
        if missing:
            raise RequestError(f"missing arm joints: {', '.join(missing)}")
    result: dict[str, float] = {}
    for name, raw in value.items():
        try:
            number = float(raw)
        except (TypeError, ValueError) as exc:
            raise RequestError(f"non-numeric position for {name}") from exc
        if not math.isfinite(number):
            raise RequestError(f"non-finite position for {name}")
        result[str(name)] = number
    return result


class WhiteBoardController:
    """Mission state machine that owns one white-controller backend.

    A random mission token is issued by ``begin_pick``.  Mutating requests
    must present it, preventing a stale ACT or navigation process from taking
    over a newer mission.  Status remains readable without a token.
    """

    def __init__(
        self,
        backend: WhiteBoardBackend,
        *,
        limits: SafetyLimits | None = None,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self.backend = backend
        self.limits = limits or SafetyLimits()
        self.clock = clock
        self.state = CarryState.IDLE
        self.mission_id: str | None = None
        self.hold_target: dict[str, float] | None = None
        self.homing_target: dict[str, float] | None = None
        self.arm_enabled = False
        self.last_arm_command_at: float | None = None
        self.last_wheel_command_at: float | None = None
        self.carry_started_at: float | None = None
        self.homing_started_at: float | None = None
        self.fault_reason: str | None = None
        self.warning: str | None = None
        self.last_health: dict[str, Any] = {}
        self.last_health_at: float | None = None
        self._closed = False

    def _now(self) -> float:
        return float(self.clock())

    def _require_state(self, *allowed: CarryState) -> None:
        if self.state not in allowed:
            expected = ", ".join(state.value for state in allowed)
            raise RequestError(
                f"operation requires state [{expected}], current={self.state.value}"
            )

    def _require_mission(self, request: Mapping[str, Any]) -> None:
        supplied = request.get("mission_id")
        if not self.mission_id or supplied != self.mission_id:
            raise RequestError("missing or stale mission_id")

    def _capture_hold_target(self) -> dict[str, float]:
        positions = _finite_joint_map(self.backend.arm_positions(), require_all=True)
        self.hold_target = positions
        return positions

    def _stop_wheels(self) -> None:
        self.backend.wheels_stop_release()
        self.last_wheel_command_at = None

    def _enter_fault_holding(self, reason: str) -> None:
        if self.state is CarryState.NAVIGATING:
            self._stop_wheels()
        # An ACT client owns the arm target while PICKING/PLACING.  If that
        # client disappears, freeze the measured pose reached by that phase.
        # In particular, PLACING still carries the pre-place CARRY_HOLD target;
        # reusing it here would abruptly pull an already released arm back to
        # the transport pose.
        if self.state in {CarryState.PICKING, CarryState.PLACING}:
            self._capture_hold_target()
        elif self.hold_target is None:
            self._capture_hold_target()
        self.fault_reason = reason
        self.state = CarryState.FAULT_HOLDING

    def status(self) -> dict[str, Any]:
        now = self._now()
        carry_elapsed = (
            None
            if self.carry_started_at is None
            else max(0.0, now - self.carry_started_at)
        )
        return {
            "state": self.state.value,
            "mission_id": self.mission_id,
            "holding": self.hold_target is not None
            and self.state
            in {
                CarryState.CARRY_HOLD,
                CarryState.NAVIGATING,
                CarryState.PLACING,
                CarryState.FAULT_HOLDING,
            },
            "arm_enabled": self.arm_enabled,
            "carry_elapsed_s": carry_elapsed,
            "fault_reason": self.fault_reason,
            "warning": self.warning,
            "health": self.last_health,
            "homing": self.state is CarryState.HOMING,
        }

    def handle(self, request: Mapping[str, Any]) -> dict[str, Any]:
        """Apply one JSON-compatible request and return a response payload."""

        if self._closed:
            raise RequestError("controller is closed")
        operation = request.get("op")
        if operation == "status":
            return self.status()
        if operation == "arm_read":
            register = str(request.get("register") or "")
            motor = str(request.get("motor") or "")
            allowed_registers = {
                "Present_Position",
                "Present_Load",
                "Present_Current",
                "Present_Temperature",
                "Status",
                "Goal_Velocity",
            }
            if register not in allowed_registers or motor not in ARM_JOINTS:
                raise RequestError("arm_read register or motor is not allowed")
            value = self.backend.arm_read(
                register, motor, normalize=bool(request.get("normalize", True))
            )
            return {"value": value, **self.status()}
        if operation == "arm_sync_read":
            register = str(request.get("register") or "")
            motors_raw = request.get("motors")
            if register != "Present_Position" or not isinstance(motors_raw, list):
                raise RequestError("only Present_Position arm_sync_read is allowed")
            motors = [str(name) for name in motors_raw]
            if not motors or any(name not in ARM_JOINTS for name in motors):
                raise RequestError("arm_sync_read contains an invalid motor")
            values = self.backend.arm_sync_read(
                register, motors, normalize=bool(request.get("normalize", True))
            )
            return {"values": values, **self.status()}
        if operation == "arm_snapshot":
            positions, raw = self.backend.arm_snapshot()
            normalized = _finite_joint_map(positions, require_all=True)
            raw_result = {name: int(raw[name]) for name in ARM_JOINTS}
            return {"positions": normalized, "raw": raw_result, **self.status()}
        if operation == "begin_pick":
            self._require_state(CarryState.IDLE)
            self.backend.arm_prepare(preserve_torque=False)
            self.mission_id = uuid.uuid4().hex
            self.state = CarryState.PICKING
            self.hold_target = None
            self.arm_enabled = False
            # Pick preflight configures the wrist in the same torque-free mode
            # used during recording. The watchdog begins only after arm_enable.
            self.last_arm_command_at = None
            self.carry_started_at = None
            self.fault_reason = None
            self.warning = None
            return self.status()

        if operation == "begin_folded_return":
            # This is intentionally a broker-owned action: callers may not
            # open the white serial port just to restore a policy start pose.
            # It is valid only while no carry mission is active.
            self._require_state(CarryState.IDLE)
            target = _finite_joint_map(request.get("positions"), require_all=True)
            self.backend.arm_prepare(preserve_torque=False)
            self.backend.arm_enable()
            self.arm_enabled = True
            self.homing_target = target
            self.homing_started_at = self._now()
            self.last_arm_command_at = self.homing_started_at
            self.warning = "broker is returning white arm to the reviewed folded pose"
            self.fault_reason = None
            self.state = CarryState.HOMING
            return self.status()

        self._require_mission(request)

        if operation == "arm_command":
            self._require_state(CarryState.PICKING, CarryState.PLACING)
            if not self.arm_enabled:
                raise RequestError("arm_enable is required before arm_command")
            positions = _finite_joint_map(request.get("positions"), require_all=False)
            if not positions:
                raise RequestError("arm_command requires at least one position")
            wrist_velocity_raw = int(request.get("wrist_velocity_raw", 0))
            if abs(wrist_velocity_raw) > 3000:
                raise RequestError("wrist velocity exceeds absolute raw limit 3000")
            self.backend.arm_command(
                positions, wrist_velocity_raw=wrist_velocity_raw
            )
            self.last_arm_command_at = self._now()
            return self.status()

        if operation == "arm_enable":
            self._require_state(CarryState.PICKING, CarryState.PLACING)
            self.backend.arm_enable()
            self.arm_enabled = True
            self.last_arm_command_at = self._now()
            return self.status()

        if operation == "wrist_velocity":
            self._require_state(CarryState.PICKING, CarryState.PLACING)
            if not self.arm_enabled:
                raise RequestError("arm_enable is required before wrist_velocity")
            wrist_velocity_raw = int(request.get("wrist_velocity_raw", 0))
            if abs(wrist_velocity_raw) > 3000:
                raise RequestError("wrist velocity exceeds absolute raw limit 3000")
            self.backend.arm_command(
                {}, wrist_velocity_raw=wrist_velocity_raw
            )
            self.last_arm_command_at = self._now()
            return self.status()

        if operation == "begin_carry":
            self._require_state(CarryState.PICKING)
            if not self.arm_enabled:
                raise RequestError("arm_enable is required before begin_carry")
            target_raw = request.get("positions")
            if target_raw is None:
                target = self._capture_hold_target()
            else:
                target = _finite_joint_map(target_raw, require_all=True)
                self.hold_target = target
            self.backend.arm_command(target, wrist_velocity_raw=0)
            self.state = CarryState.CARRY_HOLD
            self.carry_started_at = self._now()
            self.last_arm_command_at = None
            return self.status()

        if operation == "begin_navigation":
            self._require_state(CarryState.CARRY_HOLD)
            self.backend.wheels_prepare()
            self.state = CarryState.NAVIGATING
            self.last_wheel_command_at = self._now()
            return self.status()

        if operation == "wheel_command":
            self._require_state(CarryState.NAVIGATING)
            raw = request.get("signed_raw")
            if not isinstance(raw, list) or len(raw) != 3:
                raise RequestError("wheel_command requires three signed_raw values")
            try:
                command = [int(value) for value in raw]
            except (TypeError, ValueError) as exc:
                raise RequestError("wheel command values must be integers") from exc
            if any(abs(value) > 3000 for value in command):
                raise RequestError("wheel command exceeds absolute raw limit 3000")
            self.backend.wheels_command(command)
            self.last_wheel_command_at = self._now()
            return self.status()

        if operation == "wheel_read":
            self._require_state(CarryState.NAVIGATING)
            return {
                "signed_raw": {
                    str(motor_id): int(value)
                    for motor_id, value in self.backend.wheels_read().items()
                },
                **self.status(),
            }

        if operation in {"end_navigation", "abort_navigation"}:
            self._require_state(CarryState.NAVIGATING)
            self._stop_wheels()
            self.state = CarryState.CARRY_HOLD
            if operation == "abort_navigation":
                self.warning = str(request.get("reason") or "navigation aborted")
            return self.status()

        if operation == "stop_base_preserve_arm":
            self._stop_wheels()
            if self.state is CarryState.NAVIGATING:
                self.state = CarryState.CARRY_HOLD
            self.warning = str(
                request.get("reason")
                or "operator stopped base; arm torque and hold state preserved"
            )
            return self.status()

        if operation == "begin_place":
            self._require_state(CarryState.CARRY_HOLD)
            # Preserve arm torque and its target while the Place client starts.
            self.backend.arm_prepare(preserve_torque=True)
            self.state = CarryState.PLACING
            self.last_arm_command_at = self._now()
            return self.status()

        if operation == "complete_place":
            self._require_state(CarryState.PLACING)
            self._stop_wheels()
            self.backend.arm_release()
            self.arm_enabled = False
            self.state = CarryState.IDLE
            self.mission_id = None
            self.hold_target = None
            self.last_arm_command_at = None
            self.carry_started_at = None
            self.fault_reason = None
            return self.status()

        if operation == "acknowledge_fault":
            self._require_state(CarryState.FAULT_HOLDING)
            self.state = CarryState.CARRY_HOLD
            self.fault_reason = None
            self.warning = None
            self.carry_started_at = self._now()
            return self.status()

        if operation == "emergency_release_all":
            # This is intentionally explicit: unlike abort_navigation, it can
            # drop the object and must never be used as an ordinary stop path.
            self._stop_wheels()
            self.backend.arm_release()
            self.arm_enabled = False
            self.state = CarryState.IDLE
            self.mission_id = None
            self.hold_target = None
            self.last_arm_command_at = None
            self.carry_started_at = None
            self.fault_reason = None
            self.warning = "emergency release executed"
            return self.status()

        raise RequestError(f"unknown operation: {operation!r}")

    def tick(self) -> None:
        """Run watchdogs and refresh the carry target once per broker cycle."""

        if self._closed:
            return
        now = self._now()

        if self.state is CarryState.HOMING:
            assert self.homing_target is not None
            assert self.homing_started_at is not None
            if now - self.homing_started_at > self.limits.homing_timeout_s:
                self._capture_hold_target()
                self.state = CarryState.FAULT_HOLDING
                self.fault_reason = (
                    "broker folded-pose return timed out after "
                    f"{self.limits.homing_timeout_s:.1f}s"
                )
                self.homing_target = None
                self.homing_started_at = None
                return

            current = _finite_joint_map(
                self.backend.arm_positions(), require_all=True
            )
            errors = {
                name: abs(current[name] - self.homing_target[name])
                for name in ARM_JOINTS
                if name != "wrist_roll"
            }
            if all(
                error <= self.limits.homing_tolerance_deg
                for error in errors.values()
            ):
                # This restores only an empty, folded arm. Releasing after a
                # verified return lets the subsequent Pick preflight own the
                # normal torque lifecycle.
                self.backend.arm_command(self.homing_target, wrist_velocity_raw=0)
                self.backend.arm_release()
                self.arm_enabled = False
                self.state = CarryState.IDLE
                self.homing_target = None
                self.homing_started_at = None
                self.last_arm_command_at = None
                self.warning = "broker folded-pose return complete"
                return

            waypoint = dict(current)
            for name in ARM_JOINTS:
                if name == "wrist_roll":
                    continue
                delta = self.homing_target[name] - current[name]
                bounded = max(
                    -self.limits.homing_max_step_deg,
                    min(self.limits.homing_max_step_deg, delta),
                )
                waypoint[name] = current[name] + bounded
            self.backend.arm_command(waypoint, wrist_velocity_raw=0)
            self.last_arm_command_at = now
            return

        if (
            self.state in {CarryState.PICKING, CarryState.PLACING}
            and self.last_arm_command_at is not None
        ):
            if now - self.last_arm_command_at > self.limits.arm_command_timeout_s:
                self._enter_fault_holding(
                    f"arm client heartbeat expired in {self.state.value}"
                )

        if self.state is CarryState.NAVIGATING:
            assert self.last_wheel_command_at is not None
            if now - self.last_wheel_command_at > self.limits.wheel_command_timeout_s:
                self._stop_wheels()
                self.state = CarryState.CARRY_HOLD
                self.warning = "wheel heartbeat expired; base stopped, arm still holding"

        carrying_states = {
            CarryState.CARRY_HOLD,
            CarryState.NAVIGATING,
            CarryState.FAULT_HOLDING,
        }
        if self.state in carrying_states and self.hold_target is not None:
            self.backend.arm_command(self.hold_target, wrist_velocity_raw=0)
            if (
                self.last_health_at is not None
                and now - self.last_health_at < self.limits.health_interval_s
            ):
                health = None
            else:
                health = self.backend.arm_health()
                self.last_health = dict(health)
                self.last_health_at = now
            if health is None:
                health = {}
            temperatures = health.get("temperatures_c", {})
            if isinstance(temperatures, Mapping) and temperatures:
                hottest_name, hottest_value = max(
                    ((str(name), float(value)) for name, value in temperatures.items()),
                    key=lambda item: item[1],
                )
                if hottest_value >= self.limits.temperature_critical_c:
                    self._enter_fault_holding(
                        f"critical arm temperature: {hottest_name}={hottest_value:.1f}C"
                    )
                elif hottest_value >= self.limits.temperature_warning_c:
                    self.warning = (
                        f"arm temperature warning: {hottest_name}={hottest_value:.1f}C"
                    )
            positions = health.get("positions", {})
            if isinstance(positions, Mapping):
                errors = {
                    name: abs(float(positions[name]) - target)
                    for name, target in self.hold_target.items()
                    if name in positions
                }
                if errors:
                    worst_name, worst_error = max(errors.items(), key=lambda item: item[1])
                    if worst_error > self.limits.hold_tracking_error_deg:
                        self._enter_fault_holding(
                            f"hold tracking error: {worst_name}={worst_error:.1f}deg"
                        )

        if (
            self.state in carrying_states
            and self.carry_started_at is not None
            and now - self.carry_started_at > self.limits.carry_timeout_s
            and self.state is not CarryState.FAULT_HOLDING
        ):
            self._enter_fault_holding(
                f"carry supervision timeout after {self.limits.carry_timeout_s:.1f}s"
            )

    def close(self, *, release_arm: bool) -> None:
        """Stop wheels and close the backend.

        Normal service shutdown requires an explicit decision about the arm.
        This prevents generic cleanup code from silently converting a base stop
        into an object drop.
        """

        if self._closed:
            return
        self._stop_wheels()
        if release_arm:
            self.backend.arm_release()
        self.backend.close()
        self._closed = True


class SimulatedWhiteBoardBackend:
    """Deterministic backend used by offline tests and broker smoke checks."""

    def __init__(self) -> None:
        self.positions = {name: 0.0 for name in ARM_JOINTS}
        self.temperatures = {name: 30.0 for name in ARM_JOINTS}
        self.arm_prepared = False
        self.arm_released = True
        self.wheels_prepared = False
        self.wheel_command = [0, 0, 0]
        self.events: list[tuple[str, Any]] = []

    def arm_prepare(self, *, preserve_torque: bool) -> None:
        self.arm_prepared = True
        self.arm_released = False
        self.events.append(("arm_prepare", preserve_torque))

    def arm_enable(self) -> None:
        self.arm_prepared = True
        self.arm_released = False
        self.events.append(("arm_enable", None))

    def arm_positions(self) -> dict[str, float]:
        return dict(self.positions)

    def arm_snapshot(self) -> tuple[dict[str, float], dict[str, int]]:
        return dict(self.positions), {
            name: int(round(value)) for name, value in self.positions.items()
        }

    def arm_command(
        self, positions: Mapping[str, float], *, wrist_velocity_raw: int = 0
    ) -> None:
        self.positions.update({name: float(value) for name, value in positions.items()})
        self.arm_released = False
        self.events.append(
            (
                "arm_command",
                {"positions": dict(positions), "wrist_velocity_raw": wrist_velocity_raw},
            )
        )

    def arm_read(self, register: str, motor: str, *, normalize: bool) -> Any:
        if register == "Present_Position":
            return self.positions[motor]
        if register == "Present_Temperature":
            return self.temperatures[motor]
        if register in {"Present_Load", "Present_Current", "Status", "Goal_Velocity"}:
            return 0
        raise KeyError(register)

    def arm_sync_read(
        self, register: str, motors: list[str], *, normalize: bool
    ) -> dict[str, Any]:
        if register != "Present_Position":
            raise KeyError(register)
        return {name: self.positions[name] for name in motors}

    def arm_release(self) -> None:
        self.arm_released = True
        self.events.append(("arm_release", None))

    def arm_health(self) -> dict[str, Any]:
        return {
            "positions": dict(self.positions),
            "temperatures_c": dict(self.temperatures),
        }

    def wheels_prepare(self) -> None:
        self.wheels_prepared = True
        self.events.append(("wheels_prepare", None))

    def wheels_command(self, signed_raw: list[int]) -> None:
        self.wheel_command = list(signed_raw)
        self.events.append(("wheels_command", list(signed_raw)))

    def wheels_read(self) -> dict[int, int]:
        return {
            motor_id: value
            for motor_id, value in zip((7, 8, 9), self.wheel_command, strict=True)
        }

    def wheels_stop_release(self) -> None:
        self.wheels_prepared = False
        self.wheel_command = [0, 0, 0]
        self.events.append(("wheels_stop_release", None))

    def close(self) -> None:
        self.events.append(("close", None))
