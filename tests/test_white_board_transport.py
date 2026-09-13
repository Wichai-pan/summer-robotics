from __future__ import annotations

import sys
from pathlib import Path

import pytest


sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))

from white_board_transport import (  # noqa: E402
    ARM_JOINTS,
    CarryState,
    RequestError,
    SafetyLimits,
    SimulatedWhiteBoardBackend,
    WhiteBoardController,
)


class Clock:
    def __init__(self) -> None:
        self.value = 0.0

    def __call__(self) -> float:
        return self.value


def start_carry(
    controller: WhiteBoardController,
) -> str:
    started = controller.handle({"op": "begin_pick"})
    mission = str(started["mission_id"])
    controller.handle({"op": "arm_enable", "mission_id": mission})
    controller.handle(
        {
            "op": "arm_command",
            "mission_id": mission,
            "positions": {name: float(index) for index, name in enumerate(ARM_JOINTS)},
        }
    )
    controller.handle({"op": "begin_carry", "mission_id": mission})
    return mission


def test_pick_navigation_place_keeps_arm_until_place_completion() -> None:
    clock = Clock()
    backend = SimulatedWhiteBoardBackend()
    controller = WhiteBoardController(backend, clock=clock)
    mission = start_carry(controller)

    controller.handle({"op": "begin_navigation", "mission_id": mission})
    controller.handle(
        {"op": "wheel_command", "mission_id": mission, "signed_raw": [10, -20, 30]}
    )
    controller.handle({"op": "end_navigation", "mission_id": mission})

    assert controller.state is CarryState.CARRY_HOLD
    assert backend.arm_released is False
    assert backend.wheel_command == [0, 0, 0]

    controller.handle({"op": "begin_place", "mission_id": mission})
    assert backend.events[-1] == ("arm_prepare", True)
    controller.handle({"op": "complete_place", "mission_id": mission})
    assert controller.state is CarryState.IDLE
    assert backend.arm_released is True


def test_wheel_watchdog_stops_only_base_and_keeps_hold() -> None:
    clock = Clock()
    backend = SimulatedWhiteBoardBackend()
    controller = WhiteBoardController(
        backend,
        limits=SafetyLimits(wheel_command_timeout_s=0.5),
        clock=clock,
    )
    mission = start_carry(controller)
    controller.handle({"op": "begin_navigation", "mission_id": mission})
    controller.handle(
        {"op": "wheel_command", "mission_id": mission, "signed_raw": [100, 100, 100]}
    )

    clock.value = 0.51
    controller.tick()

    assert controller.state is CarryState.CARRY_HOLD
    assert backend.wheel_command == [0, 0, 0]
    assert backend.arm_released is False
    assert "arm still holding" in str(controller.status()["warning"])


def test_stale_client_cannot_control_new_mission() -> None:
    backend = SimulatedWhiteBoardBackend()
    controller = WhiteBoardController(backend)
    first = start_carry(controller)
    controller.handle({"op": "begin_place", "mission_id": first})
    controller.handle({"op": "complete_place", "mission_id": first})
    second = controller.handle({"op": "begin_pick"})["mission_id"]

    assert second != first
    with pytest.raises(RequestError, match="stale mission_id"):
        controller.handle(
            {
                "op": "arm_command",
                "mission_id": first,
                "positions": {"gripper": 10.0},
            }
        )


def test_arm_client_timeout_freezes_current_pose_and_faults_holding() -> None:
    clock = Clock()
    backend = SimulatedWhiteBoardBackend()
    backend.positions["gripper"] = 18.0
    controller = WhiteBoardController(
        backend,
        limits=SafetyLimits(arm_command_timeout_s=0.5),
        clock=clock,
    )
    mission = controller.handle({"op": "begin_pick"})["mission_id"]
    controller.handle({"op": "arm_enable", "mission_id": mission})
    clock.value = 0.51
    controller.tick()

    assert controller.state is CarryState.FAULT_HOLDING
    assert controller.hold_target is not None
    assert controller.hold_target["gripper"] == 18.0
    assert backend.arm_released is False


def test_place_timeout_replaces_old_carry_target_with_current_pose() -> None:
    clock = Clock()
    backend = SimulatedWhiteBoardBackend()
    controller = WhiteBoardController(
        backend,
        limits=SafetyLimits(arm_command_timeout_s=0.5),
        clock=clock,
    )
    mission = start_carry(controller)
    old_carry_target = dict(controller.hold_target or {})
    controller.handle({"op": "begin_place", "mission_id": mission})
    place_pose = {
        name: float(40 + index) for index, name in enumerate(ARM_JOINTS)
    }
    controller.handle(
        {
            "op": "arm_command",
            "mission_id": mission,
            "positions": place_pose,
        }
    )

    clock.value = 0.51
    controller.tick()

    assert controller.state is CarryState.FAULT_HOLDING
    assert controller.hold_target == place_pose
    assert controller.hold_target != old_carry_target
    assert backend.positions == place_pose
    assert backend.arm_released is False
    assert "heartbeat expired in PLACING" in str(controller.fault_reason)


def test_torque_free_pick_preflight_does_not_start_heartbeat_watchdog() -> None:
    clock = Clock()
    backend = SimulatedWhiteBoardBackend()
    controller = WhiteBoardController(
        backend,
        limits=SafetyLimits(arm_command_timeout_s=0.5),
        clock=clock,
    )
    controller.handle({"op": "begin_pick"})

    clock.value = 10.0
    controller.tick()

    assert controller.state is CarryState.PICKING
    assert controller.status()["arm_enabled"] is False


def test_broker_folded_return_uses_bounded_waypoints_then_releases() -> None:
    clock = Clock()
    backend = SimulatedWhiteBoardBackend()
    backend.positions = {name: -3.0 for name in ARM_JOINTS}
    controller = WhiteBoardController(
        backend,
        limits=SafetyLimits(homing_max_step_deg=1.0, homing_tolerance_deg=0.1),
        clock=clock,
    )
    target = {name: 0.0 for name in ARM_JOINTS}

    controller.handle({"op": "begin_folded_return", "positions": target})
    assert controller.state is CarryState.HOMING
    assert controller.arm_enabled is True

    controller.tick()
    first_waypoint = backend.events[-1][1]["positions"]
    assert first_waypoint["shoulder_lift"] == -2.0
    assert first_waypoint["wrist_roll"] == -3.0

    for _ in range(4):
        clock.value += 0.1
        controller.tick()

    assert controller.state is CarryState.IDLE
    assert controller.arm_enabled is False
    assert backend.arm_released is True
    assert controller.status()["warning"] == "broker folded-pose return complete"


def test_broker_folded_return_rejects_active_carry_mission() -> None:
    backend = SimulatedWhiteBoardBackend()
    controller = WhiteBoardController(backend)
    start_carry(controller)
    with pytest.raises(RequestError, match="current=CARRY_HOLD"):
        controller.handle(
            {
                "op": "begin_folded_return",
                "positions": {name: 0.0 for name in ARM_JOINTS},
            }
        )


def test_critical_temperature_stops_navigation_but_does_not_drop() -> None:
    clock = Clock()
    backend = SimulatedWhiteBoardBackend()
    controller = WhiteBoardController(
        backend,
        limits=SafetyLimits(temperature_critical_c=60.0),
        clock=clock,
    )
    mission = start_carry(controller)
    controller.handle({"op": "begin_navigation", "mission_id": mission})
    backend.temperatures["gripper"] = 61.0

    controller.tick()

    assert controller.state is CarryState.FAULT_HOLDING
    assert backend.wheel_command == [0, 0, 0]
    assert backend.arm_released is False
    assert "critical arm temperature" in str(controller.fault_reason)


def test_navigation_abort_is_not_arm_release() -> None:
    backend = SimulatedWhiteBoardBackend()
    controller = WhiteBoardController(backend)
    mission = start_carry(controller)
    controller.handle({"op": "begin_navigation", "mission_id": mission})
    controller.handle(
        {"op": "abort_navigation", "mission_id": mission, "reason": "localization lost"}
    )

    assert controller.state is CarryState.CARRY_HOLD
    assert backend.arm_released is False
    assert controller.status()["warning"] == "localization lost"


def test_operator_base_stop_preserves_arm_hold() -> None:
    backend = SimulatedWhiteBoardBackend()
    controller = WhiteBoardController(backend)
    mission = start_carry(controller)
    controller.handle({"op": "begin_navigation", "mission_id": mission})
    controller.handle(
        {"op": "wheel_command", "mission_id": mission, "signed_raw": [200, 0, -200]}
    )

    controller.handle({"op": "stop_base_preserve_arm", "mission_id": mission})

    assert controller.state is CarryState.CARRY_HOLD
    assert backend.arm_released is False
    assert backend.wheel_command == [0, 0, 0]


def test_wheel_command_rejects_out_of_range_values() -> None:
    backend = SimulatedWhiteBoardBackend()
    controller = WhiteBoardController(backend)
    mission = start_carry(controller)
    controller.handle({"op": "begin_navigation", "mission_id": mission})
    with pytest.raises(RequestError, match="exceeds"):
        controller.handle(
            {"op": "wheel_command", "mission_id": mission, "signed_raw": [0, 0, 3001]}
        )
