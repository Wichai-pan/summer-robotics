from __future__ import annotations

import asyncio
import sys
import time
from pathlib import Path
from types import SimpleNamespace
import json

import numpy as np
import pytest


TELEGRIP_ROOT = Path(__file__).resolve().parents[1] / "external" / "telegrip"
sys.path.insert(0, str(TELEGRIP_ROOT))
sys.path.insert(0, str(TELEGRIP_ROOT.parents[1] / "tools"))
pytest.importorskip("torch")
p = pytest.importorskip("pybullet")

from telegrip.config import JOINT_NAMES, TelegripConfig  # noqa: E402
from telegrip.control_loop import ControlLoop  # noqa: E402
from telegrip.core.robot_interface import (  # noqa: E402
    RobotInterface,
    SafetyViolation,
)
from telegrip.core.kinematics import vr_to_robot_coordinates  # noqa: E402
from telegrip.core.kinematics import OriginalDLSIKSolver  # noqa: E402
from telegrip.core.visualizer import PyBulletVisualizer  # noqa: E402
from telegrip.inputs.base import ControlGoal, ControlMode  # noqa: E402
from telegrip.inputs.vr_ws_server import VRWebSocketServer  # noqa: E402
import telegrip_joint_transform_calibration as calibration_tool  # noqa: E402


def safety_interface() -> RobotInterface:
    interface = RobotInterface(
        TelegripConfig(
            ik_solver="bounded_least_squares",
            ik_use_session_bounds=True,
            session_joint_bounds_enabled=True,
            command_speed_limit_enabled=True,
            feedback_relative_limit_enabled=True,
            max_speed_deg_s=5.0,
            enabled_joints=[
                "shoulder_pan",
                "shoulder_lift",
                "elbow_flex",
            ],
            gripper_enabled=False,
        )
    )
    interface.joint_limits_min_deg = np.full(6, -180.0)
    interface.joint_limits_max_deg = np.full(6, 180.0)
    interface.session_start_angles["left"] = np.zeros(6)
    interface.last_commanded_angles["left"] = np.zeros(6)
    return interface


def test_vr_axes_map_to_robot_forward_left_up() -> None:
    mapped = vr_to_robot_coordinates(
        {"x": 0.2, "y": 0.3, "z": 0.4}, scale=0.1
    )
    np.testing.assert_allclose(mapped, [-0.04, -0.02, 0.03])


def test_installed_vr_horizontal_yaw_maps_forward_to_table_positive_y() -> None:
    forward = vr_to_robot_coordinates(
        {"x": 0.0, "y": 0.0, "z": -0.1},
        scale=1.0,
        horizontal_yaw_deg=90.0,
    )
    right = vr_to_robot_coordinates(
        {"x": 0.1, "y": 0.0, "z": 0.0},
        scale=1.0,
        horizontal_yaw_deg=90.0,
    )

    np.testing.assert_allclose(forward, [0.0, 0.1, 0.0], atol=1e-12)
    np.testing.assert_allclose(right, [0.1, 0.0, 0.0], atol=1e-12)


def test_installed_arm_mount_yaw_is_applied_to_whole_urdf() -> None:
    config = TelegripConfig()
    assert config.arm_mount_yaw_deg == {"left": 180.0, "right": 180.0}

    visualizer = PyBulletVisualizer(
        str(TELEGRIP_ROOT / "URDF" / "SO100" / "so100.urdf"),
        use_gui=False,
        log_level="error",
        arm_mount_yaw_deg=config.arm_mount_yaw_deg,
    )
    assert visualizer.setup()
    try:
        for arm in ("left", "right"):
            _, quaternion = p.getBasePositionAndOrientation(
                visualizer.robot_ids[arm]
            )
            yaw_deg = np.rad2deg(p.getEulerFromQuaternion(quaternion)[2])
            assert abs(yaw_deg) == pytest.approx(180.0)

            tip_index = visualizer.end_effector_link_indices[arm]
            base_position, _ = p.getBasePositionAndOrientation(
                visualizer.robot_ids[arm]
            )
            tip_position = p.getLinkState(
                visualizer.robot_ids[arm],
                tip_index,
                computeForwardKinematics=True,
            )[4]
            # The unrotated URDF zero pose extends along -Y.  The installed
            # 180-degree base yaw must rotate the entire chain toward +Y.
            assert tip_position[1] - base_position[1] > 0.38
    finally:
        visualizer.disconnect()


def test_arm_mount_yaw_rejects_invalid_configuration() -> None:
    with pytest.raises(ValueError, match="arm_mount_yaw_deg"):
        TelegripConfig(arm_mount_yaw_deg={"left": 180.0})


def test_status_reports_mount_yaw_and_uncalibrated_lock() -> None:
    control = ControlLoop(asyncio.Queue(), TelegripConfig())

    assert control.status["arm_mount_yaw_deg"] == {
        "left": 180.0,
        "right": 180.0,
    }
    assert control.status["vr_translation_yaw_deg"] == {
        "left": 90.0,
        "right": 90.0,
    }
    assert control.status["vr_wrist_flex_signs"] == {
        "left": 1.0,
        "right": -1.0,
    }
    assert control.status["vr_wrist_roll_signs"] == {
        "left": -1.0,
        "right": -1.0,
    }
    assert control.status["joint_transform_calibrated"] == {
        "left": True,
        "right": False,
    }
    assert control.status["active_control_arms"] == ["left"]
    assert control.status["enabled_joints"] == [
        "shoulder_pan",
        "shoulder_lift",
        "elbow_flex",
        "wrist_flex",
        "wrist_roll",
    ]
    assert control.status["wrist_speed_limit_enabled"] is True
    assert control.status["gripper_enabled"] is True
    assert control.status["gripper_targets_deg"] == {
        "open": 45.0,
        "closed": 0.0,
    }


def test_active_control_arms_reject_invalid_configuration() -> None:
    with pytest.raises(ValueError, match="active_control_arms"):
        TelegripConfig(active_control_arms=[])
    with pytest.raises(ValueError, match="active_control_arms"):
        TelegripConfig(active_control_arms=["left", "left"])


def test_motor_urdf_joint_transform_round_trip() -> None:
    config = TelegripConfig()
    config.joint_transform["right"] = {
        "calibrated": True,
        "signs": [-1, 1, -1, 1, -1, 1],
        "offsets_deg": [100, -5, 50, 2, 180, 0],
    }
    interface = RobotInterface(config)
    motor = np.array([10.0, 20.0, 30.0, 40.0, 170.0, 5.0])

    urdf = interface.motor_to_urdf_angles("right", motor)
    np.testing.assert_allclose(urdf, [90.0, 25.0, 20.0, 38.0, 10.0, 5.0])
    np.testing.assert_allclose(
        interface.urdf_to_motor_angles("right", urdf), motor
    )


def test_wrist_roll_transform_uses_single_turn_equivalent_angle() -> None:
    config = TelegripConfig()
    config.joint_transform["left"] = {
        "calibrated": True,
        "signs": [-1, 1, 1, 1, 1, 1],
        "offsets_deg": [-5.758, 106.066, -87.516, 104.308, -179.253, 0],
    }
    interface = RobotInterface(config)
    motor = np.array([-5.275, 10.0, -10.0, 0.0, 179.121, 0.0])

    urdf = interface.motor_to_urdf_angles("left", motor)
    assert urdf[4] == pytest.approx(-1.626)
    round_trip = interface.urdf_to_motor_angles(
        "left", urdf, reference_motor_deg=motor
    )
    assert round_trip[4] == pytest.approx(motor[4])


def test_wrist_roll_model_bounds_do_not_collapse_at_wrapped_endpoints() -> None:
    config = TelegripConfig()
    config.joint_transform["left"] = {
        "calibrated": True,
        "signs": [1, 1, 1, 1, 1, 1],
        "offsets_deg": [0, 0, 0, 0, -179.253, 0],
    }
    interface = RobotInterface(config)
    interface.joint_limits_min_deg = np.array(
        [-114.59, -100.27, -90.0, -113.24, -180.0, -11.46]
    )
    interface.joint_limits_max_deg = np.array(
        [114.59, 100.27, 90.0, 98.76, 180.0, 114.59]
    )
    current = np.array([0.0, 10.0, -10.0, 0.0, 179.121, 0.0])
    interface.session_start_angles["left"] = current.copy()

    lower, upper = interface._model_motor_bounds("left", 5)
    assert lower[4] == -180.0
    assert upper[4] == 180.0
    bounded = interface.clamp_to_session_bounds("left", current)
    assert bounded[4] == pytest.approx(current[4])


def test_direct_wrist_roll_chooses_nearest_branch_and_stops_at_boundary() -> None:
    interface = RobotInterface(TelegripConfig())
    interface.joint_limits_min_deg = np.full(6, -180.0)
    interface.joint_limits_max_deg = np.full(6, 180.0)
    current = np.array([0.0, 0.0, 0.0, 0.0, 179.0, 0.0])
    interface.left_arm_angles = current.copy()
    interface.session_start_angles["left"] = current.copy()
    interface.last_observed_angles["left"] = current.copy()

    interface.update_arm_angles(
        "left", np.zeros(3), wrist_flex=0.0, wrist_roll=-176.0, gripper=0.0
    )

    assert interface.left_arm_angles[4] == 180.0


def test_uncalibrated_joint_transform_blocks_engagement() -> None:
    config = TelegripConfig()
    config.joint_transform["left"]["calibrated"] = False
    interface = RobotInterface(config)
    interface.is_connected = True

    assert not interface.engage()
    assert not interface.is_engaged


def test_active_arm_must_have_verified_connection_before_engage() -> None:
    interface = RobotInterface(TelegripConfig())
    interface.is_connected = True

    assert not interface.engage()
    assert not interface.is_engaged
    assert interface.engaged_arms == set()


def test_single_arm_engage_keeps_uncalibrated_inactive_arm_torque_free() -> None:
    events = []
    config = TelegripConfig(active_control_arms=["left"])
    config.joint_transform["left"]["calibrated"] = True
    interface = RobotInterface(config)
    interface.is_connected = True
    interface.left_arm_connected = True
    interface.right_arm_connected = True

    class MockBus:
        def __init__(self, arm):
            self.arm = arm
            self.torque = {joint: 0 for joint in JOINT_NAMES}

        def sync_write(self, register, values):
            events.append((self.arm, "sync_write", register, values))

        def enable_torque(self, joints, **kwargs):
            names = [joints] if isinstance(joints, str) else list(joints)
            events.append((self.arm, "enable_torque", tuple(names)))
            for joint in names:
                self.torque[joint] = 1

        def disable_torque(self, *args, **kwargs):
            events.append((self.arm, "disable_torque"))
            for joint in JOINT_NAMES:
                self.torque[joint] = 0

        def sync_read(self, register, **kwargs):
            assert register in {
                "Torque_Enable",
                "Present_Position",
                "Goal_Position",
                "Min_Position_Limit",
                "Max_Position_Limit",
            }
            events.append((self.arm, f"read_{register}"))
            if register == "Torque_Enable":
                return dict(self.torque)
            if register == "Max_Position_Limit":
                return {joint: 4095 for joint in JOINT_NAMES}
            if register in {"Present_Position", "Goal_Position"}:
                return {joint: 2048 for joint in JOINT_NAMES}
            return {joint: 0 for joint in JOINT_NAMES}

        def read(self, register, joint, **kwargs):
            if register == "Torque_Enable":
                return self.torque[joint]
            if register == "Present_Position":
                return 2048
            raise AssertionError(register)

    class MockRobot:
        def __init__(self, arm):
            self.bus = MockBus(arm)

        @staticmethod
        def get_observation():
            return {f"{joint}.pos": 0.0 for joint in JOINT_NAMES}

    interface.left_robot = MockRobot("left")
    interface.right_robot = MockRobot("right")

    assert interface.engage()
    assert interface.is_engaged
    assert interface.engaged_arms == {"left"}
    assert any(event[:2] == ("left", "enable_torque") for event in events)
    assert not any(event[:2] == ("right", "enable_torque") for event in events)
    assert any(event[:2] == ("right", "disable_torque") for event in events)
    assert sum(
        event[:2] == ("right", "read_Torque_Enable") for event in events
    ) == 2


def test_inactive_arm_torque_feedback_blocks_single_arm_engage() -> None:
    events = []
    config = TelegripConfig(active_control_arms=["left"])
    config.joint_transform["left"]["calibrated"] = True
    interface = RobotInterface(config)
    interface.is_connected = True
    interface.left_arm_connected = True
    interface.right_arm_connected = True

    class MockBus:
        def __init__(self, arm):
            self.arm = arm

        def sync_write(self, *args, **kwargs):
            events.append((self.arm, "sync_write"))

        def enable_torque(self, *args, **kwargs):
            events.append((self.arm, "enable_torque"))

        def disable_torque(self, *args, **kwargs):
            events.append((self.arm, "disable_torque"))

        def sync_read(self, register, **kwargs):
            assert register == "Torque_Enable"
            return {
                joint: int(self.arm == "right" and joint == "shoulder_pan")
                for joint in JOINT_NAMES
            }

    class MockRobot:
        def __init__(self, arm):
            self.bus = MockBus(arm)

        @staticmethod
        def get_observation():
            return {f"{joint}.pos": 0.0 for joint in JOINT_NAMES}

    interface.left_robot = MockRobot("left")
    interface.right_robot = MockRobot("right")

    assert not interface.engage()
    assert not interface.is_engaged
    assert not any(event == ("left", "enable_torque") for event in events)
    assert ("left", "disable_torque") in events
    assert ("right", "disable_torque") in events


def test_control_loop_ignores_inactive_arm_goal() -> None:
    async def scenario():
        config = TelegripConfig(active_control_arms=["left"])
        control = ControlLoop(asyncio.Queue(), config)

        class EngagedRobot:
            is_engaged = True

        control.robot_interface = EngagedRobot()
        await control._execute_goal(
            ControlGoal(
                arm="right",
                mode=ControlMode.POSITION_CONTROL,
                target_position=np.ones(3),
            )
        )
        assert control.right_arm.mode == ControlMode.IDLE
        assert control.right_arm.target_position is None

    asyncio.run(scenario())


def test_missing_live_feedback_blocks_engagement_and_torque_on() -> None:
    events = []
    config = TelegripConfig()
    for arm in ("left", "right"):
        config.joint_transform[arm]["calibrated"] = True
    interface = RobotInterface(config)
    interface.is_connected = True
    interface.left_arm_connected = True

    class MockBus:
        def sync_write(self, *args, **kwargs):
            events.append("sync_write")

        def enable_torque(self, *args, **kwargs):
            events.append("enable_torque")

        def disable_torque(self, *args, **kwargs):
            events.append("disable_torque")

    class MockRobot:
        bus = MockBus()

        @staticmethod
        def get_observation():
            raise ConnectionError("feedback unavailable")

    interface.left_robot = MockRobot()

    assert not interface.engage()
    assert not interface.is_engaged
    assert "disable_torque" in events
    assert "sync_write" not in events
    assert "enable_torque" not in events


def _startup_guard_interface(
    present,
    goal,
    post_enable=None,
    *,
    auto_enable_on_goal=False,
    move_on_goal_joint=None,
    corrupt_goal_readback=False,
    present_raw_override=None,
    goal_raw_override=None,
    extra_torque_on_goal_joint=None,
):
    """Build a serial-free RobotInterface double for startup handoff tests."""
    events = []
    config = TelegripConfig(active_control_arms=["left"])
    config.joint_transform["left"]["calibrated"] = True
    interface = RobotInterface(config)
    interface.is_connected = True
    interface.left_arm_connected = True
    initial = np.asarray(present, dtype=float)
    after = initial if post_enable is None else np.asarray(post_enable, dtype=float)
    goal_degrees = np.asarray(goal, dtype=float).copy()

    def to_raw(values):
        finite = np.nan_to_num(np.asarray(values), nan=0.0)
        return np.rint((finite + 180.0) * 4096 / 360.0).astype(int) % 4096

    present_raw = np.asarray(
        to_raw(initial) if present_raw_override is None else present_raw_override,
        dtype=int,
    ).copy()
    goal_raw = np.asarray(
        to_raw(goal_degrees) if goal_raw_override is None else goal_raw_override,
        dtype=int,
    ).copy()
    torque = {joint: 0 for joint in JOINT_NAMES}
    moving = {joint: 0 for joint in JOINT_NAMES}

    class MockBus:
        def sync_read(self, register, normalize=True, **kwargs):
            events.append(("read", register))
            if register == "Torque_Enable":
                source = [torque[joint] for joint in JOINT_NAMES]
            elif register == "Present_Position":
                source = initial if normalize else present_raw
            elif register == "Goal_Position":
                source = goal_degrees if normalize else goal_raw
            elif register == "Min_Position_Limit":
                source = np.zeros(6, dtype=int)
            elif register == "Max_Position_Limit":
                source = np.full(6, 4095, dtype=int)
            else:
                raise AssertionError(register)
            return dict(zip(JOINT_NAMES, source, strict=True))

        def read(self, register, joint, **kwargs):
            index = JOINT_NAMES.index(joint)
            if register == "Torque_Enable":
                return torque[joint]
            if register == "Present_Position":
                return present_raw[index]
            if register == "Goal_Position":
                if corrupt_goal_readback:
                    return (goal_raw[index] + 1) % 4096
                return goal_raw[index]
            if register == "Moving":
                return moving[joint]
            raise AssertionError(register)

        def write(self, register, joint, value, **kwargs):
            assert register == "Goal_Position"
            index = JOINT_NAMES.index(joint)
            events.append(("write", register, joint, int(value)))
            goal_raw[index] = int(value)
            goal_degrees[index] = initial[index]
            if auto_enable_on_goal:
                torque[joint] = 1
            if extra_torque_on_goal_joint is not None:
                torque[extra_torque_on_goal_joint] = 1
            if move_on_goal_joint == joint:
                moving[joint] = 1
                present_raw[index] = (present_raw[index] + 100) % 4096

        def enable_torque(self, joints, **kwargs):
            names = [joints] if isinstance(joints, str) else list(joints)
            events.append(("enable", tuple(names)))
            for joint in names:
                torque[joint] = 1

        def disable_torque(self, *args, **kwargs):
            events.append(("disable",))
            for joint in JOINT_NAMES:
                torque[joint] = 0

    class MockRobot:
        bus = MockBus()

        @staticmethod
        def get_observation():
            observation = after if all(torque.values()) else initial
            return dict(
                zip((f"{joint}.pos" for joint in JOINT_NAMES), observation, strict=True)
            )

    interface.left_robot = MockRobot()
    return interface, events


def test_stale_goal_is_handed_off_and_auto_torque_is_accepted(monkeypatch) -> None:
    interface, events = _startup_guard_interface(
        np.zeros(6),
        np.array([117.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        auto_enable_on_goal=True,
    )
    monkeypatch.setattr("telegrip.core.robot_interface.time.sleep", lambda _: None)

    assert interface.engage()
    writes = [event for event in events if event[0] == "write"]
    assert [event[2] for event in writes] == ["shoulder_pan"]
    assert not any(
        event[0] == "enable" and "shoulder_pan" in event[1]
        for event in events
    )


def test_current_black_cold_start_handoff_writes_only_stale_raw_goals(
    monkeypatch,
) -> None:
    interface, events = _startup_guard_interface(
        np.zeros(6),
        np.zeros(6),
        auto_enable_on_goal=True,
        present_raw_override=[2038, 2059, 2058, 2040, 4089, 2061],
        goal_raw_override=[2038, 0, 0, 0, 0, 0],
    )
    monkeypatch.setattr("telegrip.core.robot_interface.time.sleep", lambda _: None)

    assert interface.engage()
    writes = [event[2] for event in events if event[0] == "write"]
    assert writes == ["shoulder_lift", "elbow_flex", "wrist_flex", "gripper"]
    assert "shoulder_pan" not in writes
    assert "wrist_roll" not in writes


def test_startup_goal_guard_uses_shortest_periodic_j5_delta(monkeypatch) -> None:
    interface, events = _startup_guard_interface(
        np.array([0.0, 0.0, 0.0, 0.0, -179.0, 0.0]),
        np.array([0.0, 0.0, 0.0, 0.0, 179.0, 0.0]),
    )
    monkeypatch.setattr("telegrip.core.robot_interface.time.sleep", lambda _: None)

    assert interface.engage()
    assert any(event[0] == "enable" for event in events)
    assert not any(event[0] == "write" for event in events)


def test_post_enable_startup_motion_emergency_disengages(monkeypatch) -> None:
    interface, events = _startup_guard_interface(
        np.zeros(6), np.zeros(6), post_enable=np.array([0.0, 0.0, 0.0, 4.0, 0.0, 0.0])
    )
    monkeypatch.setattr("telegrip.core.robot_interface.time.sleep", lambda _: None)

    assert not interface.engage()
    assert any(event[0] == "enable" for event in events)
    assert ("disable",) in events
    assert not interface.is_engaged
    assert interface.engaged_arms == set()


def test_nonfinite_startup_feedback_never_writes_goal_or_enables_torque() -> None:
    interface, events = _startup_guard_interface(
        np.array([0.0, 0.0, np.nan, 0.0, 0.0, 0.0]), np.zeros(6)
    )

    assert not interface.engage()
    assert not any(event[0] == "enable" for event in events)
    assert not any(event[0] == "write" for event in events)
    assert ("disable",) in events


def test_goal_handoff_motion_emergency_disengages(monkeypatch) -> None:
    interface, events = _startup_guard_interface(
        np.zeros(6),
        np.array([117.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        auto_enable_on_goal=True,
        move_on_goal_joint="shoulder_pan",
    )
    monkeypatch.setattr("telegrip.core.robot_interface.time.sleep", lambda _: None)

    assert not interface.engage()
    assert ("disable",) in events
    assert not interface.is_engaged


def test_goal_handoff_readback_failure_emergency_disengages(monkeypatch) -> None:
    interface, events = _startup_guard_interface(
        np.zeros(6),
        np.array([117.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        auto_enable_on_goal=True,
        corrupt_goal_readback=True,
    )
    monkeypatch.setattr("telegrip.core.robot_interface.time.sleep", lambda _: None)

    assert not interface.engage()
    assert ("disable",) in events
    assert not interface.is_engaged


def test_goal_handoff_rejects_torque_on_an_unacquired_joint(monkeypatch) -> None:
    interface, events = _startup_guard_interface(
        np.zeros(6),
        np.array([117.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        auto_enable_on_goal=True,
        extra_torque_on_goal_joint="elbow_flex",
    )
    monkeypatch.setattr("telegrip.core.robot_interface.time.sleep", lambda _: None)

    assert not interface.engage()
    assert ("disable",) in events
    assert not interface.is_engaged


def _relax_motion_interface():
    """Build a serial-free interface whose feedback follows sent actions."""
    events = []
    config = TelegripConfig(
        active_control_arms=["left"],
        command_speed_limit_enabled=True,
        wrist_speed_limit_enabled=True,
        feedback_relative_limit_enabled=False,
        max_speed_deg_s=1000.0,
        max_gripper_speed_deg_s=1000.0,
        relax_max_speed_deg_s=1000.0,
        relax_max_gripper_speed_deg_s=1000.0,
        relax_tolerance_deg=0.1,
        relax_settle_cycles=2,
        relax_timeout_s=10.0,
    )
    interface = RobotInterface(config)
    target = interface._load_relax_targets()["left"]

    class MockBus:
        torque = {joint: 1 for joint in JOINT_NAMES}

        def disable_torque(self, *args, **kwargs):
            events.append(("disable",))
            for joint in JOINT_NAMES:
                self.torque[joint] = 0

        def sync_read(self, register, **kwargs):
            assert register == "Torque_Enable"
            return dict(self.torque)

    class MockRobot:
        def __init__(self):
            self.bus = MockBus()
            self.position = np.zeros(6)

        def get_observation(self):
            return dict(
                zip(
                    (f"{joint}.pos" for joint in JOINT_NAMES),
                    self.position,
                    strict=True,
                )
            )

        def send_action(self, action):
            events.append(("send",))
            self.position = np.array(
                [action[f"{joint}.pos"] for joint in JOINT_NAMES]
            )
            return action

    robot = MockRobot()
    interface.left_robot = robot
    interface.left_arm_connected = True
    interface.is_connected = True
    interface.is_engaged = True
    interface.engaged_arms = {"left"}
    interface.last_commanded_angles["left"] = robot.position.copy()
    interface.last_observed_angles["left"] = robot.position.copy()
    interface.left_arm_angles = robot.position.copy()
    return interface, robot, target, events


def test_relax_marker_matches_current_black_calibration() -> None:
    interface = RobotInterface(TelegripConfig(active_control_arms=["left"]))

    target = interface._load_relax_targets()["left"]

    np.testing.assert_allclose(
        target,
        [-6.241758, 12.879121, -4.791209, -0.659341, 4.351648, 1.542589],
        atol=1e-6,
    )


def test_invalid_relax_marker_blocks_hardware_handoff(tmp_path) -> None:
    interface, events = _startup_guard_interface(np.zeros(6), np.zeros(6))
    interface.config.relax_pose_files["left"] = str(tmp_path / "missing.json")

    assert not interface.engage()
    assert not any(event[0] in {"write", "enable"} for event in events)
    assert ("disable",) in events


def test_startup_relax_blocks_vr_until_pose_settles(monkeypatch) -> None:
    interface, robot, target, events = _relax_motion_interface()
    interface._begin_relax_motion("moving_to_relax", {"left": target})
    interface.last_send_time = 0.0
    interface.last_command_time = time.monotonic() - 0.05

    assert not interface.accepts_operator_goals
    assert interface.send_command()
    assert interface.control_phase == "moving_to_relax"
    interface.last_send_time = 0.0
    assert interface.send_command()

    assert interface.control_phase == "vr_ready"
    assert interface.accepts_operator_goals
    np.testing.assert_allclose(robot.position, target)
    assert not any(event == ("disable",) for event in events)


def test_normal_disconnect_returns_to_relax_then_disables_torque() -> None:
    interface, robot, target, events = _relax_motion_interface()
    interface.control_phase = "vr_ready"
    robot.position = target + np.array([5.0, -5.0, 5.0, 5.0, -5.0, 5.0])
    interface.left_arm_angles = robot.position.copy()
    interface.last_commanded_angles["left"] = robot.position.copy()
    interface.last_observed_angles["left"] = robot.position.copy()

    assert interface.disengage()
    assert interface.control_phase == "returning_to_relax"
    assert interface.is_engaged
    interface.last_send_time = 0.0
    interface.last_command_time = time.monotonic() - 0.05
    assert interface.send_command()
    interface.last_send_time = 0.0
    assert interface.send_command()

    assert interface.control_phase == "torque_off"
    assert not interface.is_engaged
    assert interface.engaged_arms == set()
    np.testing.assert_allclose(robot.position, target)
    assert events[-1] == ("disable",)


def test_emergency_disengage_never_commands_relax_pose() -> None:
    interface, _robot, _target, events = _relax_motion_interface()
    interface.control_phase = "vr_ready"

    interface.emergency_disengage()

    assert interface.control_phase == "emergency_stopped"
    assert not interface.is_engaged
    assert not any(event == ("send",) for event in events)
    assert events[-1] == ("disable",)


def test_relax_timeout_disengages_before_another_command() -> None:
    interface, _robot, target, events = _relax_motion_interface()
    interface._begin_relax_motion("returning_to_relax", {"left": target})
    interface.relax_motion_started_at = time.monotonic() - 11.0
    interface.last_send_time = 0.0

    assert not interface.send_command()
    assert interface.control_phase == "emergency_stopped"
    assert not interface.is_engaged
    assert not any(event == ("send",) for event in events)
    assert events[-1] == ("disable",)


def test_control_loop_rejects_goal_during_startup_relax() -> None:
    async def scenario():
        control = ControlLoop(asyncio.Queue(), TelegripConfig())

        class StartingRobot:
            is_engaged = True
            accepts_operator_goals = False

        control.robot_interface = StartingRobot()
        await control._execute_goal(
            ControlGoal(
                arm="left",
                mode=ControlMode.POSITION_CONTROL,
                target_position=np.ones(3),
                gripper_closed=True,
            )
        )
        assert control.left_arm.mode == ControlMode.IDLE
        assert control.left_arm.target_position is None

    asyncio.run(scenario())


def test_retired_black_startup_goal_seed_never_opens_bus(monkeypatch) -> None:
    events = []
    positions = {
        joint: 2000 + index * 10
        for index, joint in enumerate(calibration_tool.ALL_JOINTS)
    }
    goals = {joint: 0 for joint in calibration_tool.ALL_JOINTS}

    class MockBus:
        @staticmethod
        def sync_read(register, **kwargs):
            assert register == "Torque_Enable"
            events.append(("read_torque",))
            return {joint: 0 for joint in calibration_tool.ALL_JOINTS}

        @staticmethod
        def read(register, joint, **kwargs):
            events.append(("read", register, joint))
            if register == "Present_Position":
                return positions[joint]
            if register == "Goal_Position":
                return goals[joint]
            if register == "Min_Position_Limit":
                return 1000
            if register == "Max_Position_Limit":
                return 3000
            if register == "Moving":
                return 0
            raise AssertionError(register)

        @staticmethod
        def write(register, joint, value, **kwargs):
            assert register == "Goal_Position"
            events.append(("write", register, joint, value))
            goals[joint] = value

    class BusContext:
        def __enter__(self):
            return MockBus()

        def __exit__(self, *args):
            return False

    monkeypatch.setattr(calibration_tool, "make_robot", lambda *args: object())
    monkeypatch.setattr(calibration_tool, "raw_bus", lambda robot: BusContext())
    monkeypatch.setattr(calibration_tool.time, "sleep", lambda _: None)
    args = SimpleNamespace(
        confirm="SEED_BLACK_J1_J4",
        left_port="unused",
        left_id="unused",
        countdown_s=5,
        stability_samples=3,
        stability_interval=0.0,
        postwrite_observe_s=0.05,
        max_prewrite_drift_raw=8,
        max_postwrite_move_raw=34,
    )

    with pytest.raises(RuntimeError, match="retired unsafe recovery"):
        calibration_tool.seed_black_startup_goals(args)
    assert events == []


def test_retired_black_startup_goal_seed_cannot_repeat_hardware_incident(monkeypatch) -> None:
    events = []
    torque = {joint: 0 for joint in calibration_tool.ALL_JOINTS}

    class MockBus:
        @staticmethod
        def sync_read(register, **kwargs):
            assert register == "Torque_Enable"
            return dict(torque)

        @staticmethod
        def read(register, joint, **kwargs):
            if register == "Present_Position":
                return 2048
            if register == "Goal_Position":
                return 0
            if register == "Min_Position_Limit":
                return 1000
            if register == "Max_Position_Limit":
                return 3000
            if register == "Moving":
                return 0
            raise AssertionError(register)

        @staticmethod
        def write(register, joint, value, **kwargs):
            assert register == "Goal_Position"
            events.append(("write_goal", joint))
            torque[joint] = 1

        @staticmethod
        def disable_torque(joint, num_retry=0):
            events.append(("disable", joint, num_retry))
            torque[joint] = 0

    class BusContext:
        def __enter__(self):
            return MockBus()

        def __exit__(self, *args):
            return False

    monkeypatch.setattr(calibration_tool, "make_robot", lambda *args: object())
    monkeypatch.setattr(calibration_tool, "raw_bus", lambda robot: BusContext())
    monkeypatch.setattr(calibration_tool.time, "sleep", lambda _: None)
    args = SimpleNamespace(
        confirm="SEED_BLACK_J1_J4",
        left_port="unused",
        left_id="unused",
        countdown_s=5,
        stability_samples=3,
        stability_interval=0.0,
        postwrite_observe_s=0.05,
        max_prewrite_drift_raw=8,
        max_postwrite_move_raw=34,
    )

    with pytest.raises(RuntimeError, match="retired unsafe recovery"):
        calibration_tool.seed_black_startup_goals(args)
    assert events == []
    assert not any(torque.values())


def test_position_goal_while_torque_free_cannot_latch_mode() -> None:
    async def scenario():
        control = ControlLoop(asyncio.Queue(), TelegripConfig())

        class TorqueFreeRobot:
            is_engaged = False

        control.robot_interface = TorqueFreeRobot()
        await control._execute_goal(
            ControlGoal(
                arm="right",
                mode=ControlMode.POSITION_CONTROL,
                target_position=np.ones(3),
            )
        )
        assert control.right_arm.mode == ControlMode.IDLE

    asyncio.run(scenario())


def test_session_bounds_and_slew_rate() -> None:
    interface = safety_interface()
    delta = interface.config.startup_max_delta_deg

    assert interface.config.follower_ids == {
        "left": "black_arm",
        "right": "white_arm_leader_follow",
    }
    assert interface.config.require_both_arms
    assert interface.config.vr_vertical_signs == {"left": 1.0, "right": 1.0}

    bounded = interface.clamp_to_session_bounds(
        "left", np.array([50.0, -50.0, 20.0, 10.0, 8.0, 45.0])
    )
    np.testing.assert_allclose(bounded, [delta, -delta, delta, 0.0, 0.0, 0.0])

    limited = interface._rate_limited_angles(
        "left", np.array([delta, -delta, delta, delta, delta, 45.0]), 0.05
    )
    step = interface.config.max_speed_deg_s * 0.05
    np.testing.assert_allclose(limited, [step, -step, step, 0.0, 0.0, 0.0])


def test_ik_slew_rate_preserves_joint_delta_ratio() -> None:
    interface = safety_interface()
    interface.last_commanded_angles["left"] = np.zeros(6)
    desired = np.array([3.0, 1.5, -0.75, 0.0, 0.0, 0.0])

    limited = interface._rate_limited_angles("left", desired, 0.1)

    step = interface.config.max_speed_deg_s * 0.1
    np.testing.assert_allclose(limited[:3], [step, step / 2.0, -step / 4.0])
    np.testing.assert_allclose(limited[3:], np.zeros(3))


def test_feedback_relative_guard_preserves_ik_joint_delta_ratio() -> None:
    interface = safety_interface()
    observed = np.zeros(6)
    command = np.array([4.0, 2.0, -1.0, 0.0, 0.0, 0.0])

    limited = interface._feedback_limited_angles(command, observed)

    max_relative = interface.config.max_relative_target_deg
    np.testing.assert_allclose(
        limited[:3],
        [max_relative, max_relative / 2.0, -max_relative / 4.0],
    )


def test_lerobot_relative_clipper_is_disabled_in_favor_of_vector_guard() -> None:
    interface = safety_interface()
    left_config, right_config = interface.setup_robot_configs()

    assert left_config.max_relative_target is None
    assert right_config.max_relative_target is None


def test_tracking_error_raises_safety_violation() -> None:
    interface = safety_interface()

    class MockRobot:
        observation_count = 0

        @staticmethod
        def send_action(action):
            return action

        @classmethod
        def get_observation(cls):
            cls.observation_count += 1
            return {
                f"{joint}.pos": (
                    30.0
                    if cls.observation_count > 1 and joint == "shoulder_pan"
                    else 0.0
                )
                for joint in JOINT_NAMES
            }

    with pytest.raises(SafetyViolation, match="tracking error"):
        interface._send_arm_command("left", MockRobot(), np.zeros(6), 0.05)


def test_wrist_roll_tracking_error_uses_shortest_circular_distance() -> None:
    interface = safety_interface()
    interface.config.safety_enabled = False
    interface.config.command_speed_limit_enabled = False
    interface.config.wrist_speed_limit_enabled = False
    interface.config.feedback_relative_limit_enabled = False
    desired = np.zeros(6)
    desired[4] = 178.0

    class MockRobot:
        @staticmethod
        def send_action(action):
            return action

        @staticmethod
        def get_observation():
            return {
                f"{joint}.pos": (-178.0 if joint == "wrist_roll" else 0.0)
                for joint in JOINT_NAMES
            }

    # +178 and -178 are four degrees apart, not 356 degrees apart.
    interface._send_arm_command("left", MockRobot(), desired, 0.05)


def test_gripper_keeps_its_rate_limit_when_arm_slew_limit_is_disabled() -> None:
    interface = RobotInterface(
        TelegripConfig(
            command_speed_limit_enabled=False,
            gripper_enabled=True,
            enabled_joints=[],
        )
    )
    interface.session_start_angles["left"] = np.zeros(6)
    interface.last_commanded_angles["left"] = np.zeros(6)
    desired = np.zeros(6)
    desired[5] = 45.0

    limited = interface._rate_limited_angles("left", desired, 0.05)

    assert limited[5] == pytest.approx(1.0)


def test_wrist_keeps_rate_limit_when_arm_slew_limit_is_disabled() -> None:
    interface = RobotInterface(
        TelegripConfig(
            command_speed_limit_enabled=False,
            wrist_speed_limit_enabled=True,
            max_speed_deg_s=5.0,
            gripper_enabled=False,
            enabled_joints=["wrist_flex", "wrist_roll"],
        )
    )
    interface.session_start_angles["left"] = np.zeros(6)
    interface.last_commanded_angles["left"] = np.zeros(6)
    desired = np.zeros(6)
    desired[3:5] = 20.0

    limited = interface._rate_limited_angles("left", desired, 0.05)

    np.testing.assert_allclose(limited[3:5], [0.25, 0.25])


def test_wrist_roll_rate_limit_uses_shortest_seam_delta() -> None:
    interface = RobotInterface(
        TelegripConfig(
            command_speed_limit_enabled=False,
            wrist_speed_limit_enabled=True,
            session_joint_bounds_enabled=False,
            max_speed_deg_s=5.0,
            gripper_enabled=False,
            enabled_joints=["wrist_roll"],
        )
    )
    start = np.zeros(6)
    start[4] = 179.0
    interface.session_start_angles["left"] = start.copy()
    interface.last_commanded_angles["left"] = start.copy()
    desired = start.copy()
    desired[4] = -179.0

    limited = interface._rate_limited_angles("left", desired, 0.05)

    assert limited[4] == pytest.approx(179.25)


def test_reversed_motor_gripper_endpoints_follow_logical_open_close() -> None:
    interface = RobotInterface(
        TelegripConfig(
            gripper_open_angle=45.0,
            gripper_closed_angle=0.0,
            gripper_enabled=True,
        )
    )

    interface.set_gripper("left", closed=True)
    assert interface.left_arm_angles[5] == 0.0
    interface.set_gripper("left", closed=False)
    assert interface.left_arm_angles[5] == 45.0


def test_vr_trigger_press_closes_and_release_opens_gripper() -> None:
    async def scenario():
        queue = asyncio.Queue()
        server = VRWebSocketServer(queue, TelegripConfig())
        pressed = {
            "position": {"x": 0.1, "y": 1.0, "z": -0.2},
            "rotation": {"x": 0.0, "y": 0.0, "z": 0.0},
            "gripActive": False,
            "trigger": 1.0,
        }

        await server.process_single_controller("left", pressed)
        close_goal = queue.get_nowait()
        assert close_goal.gripper_closed is True

        await server.handle_trigger_release("left")
        open_goal = queue.get_nowait()
        assert open_goal.gripper_closed is False

    asyncio.run(scenario())


def test_ik_solver_receives_session_safety_bounds() -> None:
    interface = safety_interface()
    delta = interface.config.startup_max_delta_deg
    interface.session_start_angles["right"] = np.array(
        [10.0, 20.0, 30.0, 40.0, 50.0, 60.0]
    )
    interface.right_arm_angles = interface.session_start_angles["right"].copy()
    captured = {}

    class MockIKSolver:
        @staticmethod
        def solve(target, orientation, current, **kwargs):
            captured.update(kwargs)
            return current[:3]

    interface.ik_solvers["right"] = MockIKSolver()
    interface.solve_ik("right", np.zeros(3))

    np.testing.assert_allclose(captured["lower_limits_deg"], [10.0 - delta, 20.0 - delta, 30.0 - delta])
    np.testing.assert_allclose(captured["upper_limits_deg"], [10.0 + delta, 20.0 + delta, 30.0 + delta])


def test_ik_bounds_and_solution_cross_motor_urdf_transform() -> None:
    config = TelegripConfig(
        ik_use_session_bounds=True,
        session_joint_bounds_enabled=True,
    )
    config.joint_transform["right"] = {
        "calibrated": True,
        "signs": [-1, 1, -1, 1, 1, 1],
        "offsets_deg": [100, -5, 50, 0, 0, 0],
    }
    interface = RobotInterface(config)
    delta = interface.config.startup_max_delta_deg
    motor = np.array([10.0, 20.0, 30.0, 0.0, 0.0, 0.0])
    interface.session_start_angles["right"] = motor.copy()
    interface.right_arm_angles = motor.copy()
    interface.joint_limits_min_deg = np.full(6, -180.0)
    interface.joint_limits_max_deg = np.full(6, 180.0)
    captured = {}

    class MockIKSolver:
        @staticmethod
        def solve(target, orientation, current, **kwargs):
            captured["current"] = current.copy()
            captured.update(kwargs)
            return current[:3]

    interface.ik_solvers["right"] = MockIKSolver()
    result = interface.solve_ik("right", np.zeros(3))

    np.testing.assert_allclose(captured["current"][:3], [90.0, 25.0, 20.0])
    np.testing.assert_allclose(captured["lower_limits_deg"], [90.0 - delta, 25.0 - delta, 20.0 - delta])
    np.testing.assert_allclose(captured["upper_limits_deg"], [90.0 + delta, 25.0 + delta, 20.0 + delta])
    np.testing.assert_allclose(result, motor[:3])


def test_legacy_reference_poses_are_disabled() -> None:
    config = TelegripConfig()

    assert not config.use_reference_poses


def test_strategy_a_is_current_with_full_range_retest_guards() -> None:
    config = TelegripConfig()

    assert config.ik_solver == "original_dls"
    assert not config.ik_use_session_bounds
    assert not config.session_joint_bounds_enabled
    assert config.command_speed_limit_enabled
    assert config.feedback_relative_limit_enabled
    assert config.wrist_speed_limit_enabled
    assert config.max_speed_deg_s == 1.0
    assert config.enabled_joints == [
        "shoulder_pan",
        "shoulder_lift",
        "elbow_flex",
        "wrist_flex",
        "wrist_roll",
    ]
    assert config.gripper_enabled


def test_strategy_a_selects_original_dls_solver() -> None:
    visualizer = PyBulletVisualizer(
        str(TELEGRIP_ROOT / "URDF" / "SO100" / "so100.urdf"),
        use_gui=False,
        log_level="error",
    )
    assert visualizer.setup()
    try:
        interface = RobotInterface(TelegripConfig())
        joint_min, joint_max = visualizer.get_joint_limits
        interface.setup_kinematics(
            visualizer.physics_client,
            visualizer.robot_ids,
            visualizer.joint_indices,
            visualizer.end_effector_link_indices,
            joint_min,
            joint_max,
        )
        assert isinstance(interface.ik_solvers["left"], OriginalDLSIKSolver)
        assert interface.ik_solvers["left"].reference_poses == []
    finally:
        visualizer.disconnect()


def test_strategy_a_does_not_pass_session_bounds_or_apply_added_limiters() -> None:
    interface = RobotInterface(
        TelegripConfig(
            session_joint_bounds_enabled=False,
            command_speed_limit_enabled=False,
            wrist_speed_limit_enabled=False,
            feedback_relative_limit_enabled=False,
        )
    )
    interface.joint_limits_min_deg = np.full(6, -180.0)
    interface.joint_limits_max_deg = np.full(6, 180.0)
    interface.session_start_angles["left"] = np.zeros(6)
    interface.left_arm_angles = np.zeros(6)
    captured = {}

    class MockIKSolver:
        @staticmethod
        def solve(target, orientation, current, **kwargs):
            captured.update(kwargs)
            return np.array([20.0, -30.0, 40.0])

    interface.ik_solvers["left"] = MockIKSolver()
    result = interface.solve_ik("left", np.zeros(3))
    assert captured == {}
    expected = interface.urdf_to_motor_angles(
        "left", np.array([20.0, -30.0, 40.0])
    )
    np.testing.assert_allclose(result, expected)

    desired = np.array([20.0, -30.0, 40.0, 25.0, -170.0, 0.0])
    np.testing.assert_allclose(
        interface._rate_limited_angles("left", desired, 0.05), desired
    )
    np.testing.assert_allclose(
        interface._feedback_limited_angles(desired, np.zeros(6)), desired
    )


def test_offline_transform_fit_never_marks_candidate_calibrated(tmp_path) -> None:
    signs = np.array([-1, 1, -1, 1, -1])
    offsets = np.array([90.0, -10.0, 45.0, 5.0, 170.0])
    captures = []
    poses = [np.zeros(5)] + [np.eye(5)[index] * 20.0 for index in range(5)]
    for capture_index, urdf in enumerate(poses):
        path = tmp_path / f"capture-{capture_index}.json"
        motor = signs * urdf + offsets
        path.write_text(
            json.dumps(
                {
                    "expected_urdf_deg": dict(zip(calibration_tool.JOINTS, urdf)),
                    "arms": {
                        "left": {
                            "motor_deg_mean": dict(
                                zip(calibration_tool.JOINTS, motor)
                            )
                        }
                    },
                }
            ),
            encoding="utf-8",
        )
        captures.append(path)
    output = tmp_path / "candidate.json"

    assert calibration_tool.fit(
        SimpleNamespace(
            captures=captures,
            min_span_deg=10.0,
            max_residual_deg=2.0,
            output=output,
        )
    ) == 0
    candidate = json.loads(output.read_text(encoding="utf-8"))

    assert not candidate["calibrated"]
    assert not candidate["joint_transform"]["left"]["calibrated"]
    assert candidate["joint_transform"]["left"]["signs"] == [-1, 1, -1, 1, -1, 1]
    np.testing.assert_allclose(
        candidate["joint_transform"]["left"]["offsets_deg"],
        [90.0, -10.0, 45.0, 5.0, 170.0, 0.0],
    )
    validation_output = tmp_path / "validation.json"
    assert calibration_tool.validate(
        SimpleNamespace(
            candidate=output,
            captures=captures,
            urdf=TELEGRIP_ROOT / "URDF" / "SO100" / "so100.urdf",
            max_joint_error_deg=2.0,
            max_tip_error_mm=10.0,
            output=validation_output,
        )
    ) == 0
    validation = json.loads(validation_output.read_text(encoding="utf-8"))
    assert validation["passed"]
    assert all(check["fixed_jaw_tip_error_mm"] < 1e-6 for check in validation["checks"])


def test_calibration_torque_off_attempts_every_motor_before_failure() -> None:
    attempted = []

    class MockBus:
        def disable_torque(self, joint, num_retry=0):
            attempted.append((joint, num_retry))
            if joint == "shoulder_lift":
                raise ConnectionError("injected failure")

        @staticmethod
        def sync_read(register, normalize=False, num_retry=0):
            assert register == "Torque_Enable"
            return {joint: 0 for joint in calibration_tool.ALL_JOINTS}

    with pytest.raises(RuntimeError, match="shoulder_lift"):
        calibration_tool.force_torque_off(MockBus())

    assert [joint for joint, _ in attempted] == list(calibration_tool.ALL_JOINTS)
    assert all(num_retry == 3 for _, num_retry in attempted)


def test_ik_keeps_non_ik_joints_at_live_urdf_pose() -> None:
    visualizer = PyBulletVisualizer(
        str(TELEGRIP_ROOT / "URDF" / "SO100" / "so100.urdf"),
        use_gui=False,
        log_level="error",
    )
    assert visualizer.setup()
    try:
        interface = safety_interface()
        joint_min, joint_max = visualizer.get_joint_limits
        interface.setup_kinematics(
            visualizer.physics_client,
            visualizer.robot_ids,
            visualizer.joint_indices,
            visualizer.end_effector_link_indices,
            joint_min,
            joint_max,
        )
        assert interface.ik_solvers["right"].reference_poses == []
        current = np.array([0.0, 0.0, 0.0, 35.0, -70.0, 12.0])
        interface.right_arm_angles = current.copy()
        interface.session_start_angles["right"] = current.copy()
        target = interface.get_current_end_effector_position("right")
        requested = target + np.array([0.0, 0.002, 0.0])
        solution = interface.solve_ik("right", requested)

        for index, expected in ((3, 35.0), (4, -70.0), (5, 0.0)):
            joint_index = visualizer.joint_indices["right"][index]
            actual = np.rad2deg(
                p.getJointState(visualizer.robot_ids["right"], joint_index)[0]
            )
            assert actual == pytest.approx(expected)

        achieved_angles = current.copy()
        achieved_angles[:3] = solution
        achieved = interface.fk_solvers["right"].compute(achieved_angles)[0]
        assert np.linalg.norm(achieved - requested) < np.linalg.norm(target - requested)
    finally:
        visualizer.disconnect()


def test_live_pose_outside_urdf_limit_remains_inside_session_window() -> None:
    interface = safety_interface()
    delta = interface.config.startup_max_delta_deg
    interface.joint_limits_max_deg[2] = 90.0
    interface.session_start_angles["left"][2] = 93.16

    lower, upper = interface._session_joint_bounds("left", 3)
    np.testing.assert_allclose(lower, [-delta, -delta, 93.16 - delta])
    np.testing.assert_allclose(upper, [delta, delta, 93.16 + delta])

    bounded = interface.clamp_to_session_bounds(
        "left", np.array([0.0, 0.0, 92.0, 0.0, 0.0, 0.0])
    )
    assert bounded[2] == pytest.approx(92.0)


def test_constrained_ik_moves_tip_toward_target_inside_session_window() -> None:
    visualizer = PyBulletVisualizer(
        str(TELEGRIP_ROOT / "URDF" / "SO100" / "so100.urdf"),
        use_gui=False,
        log_level="error",
    )
    assert visualizer.setup()
    try:
        interface = safety_interface()
        delta = interface.config.startup_max_delta_deg
        joint_min, joint_max = visualizer.get_joint_limits
        interface.setup_kinematics(
            visualizer.physics_client,
            visualizer.robot_ids,
            visualizer.joint_indices,
            visualizer.end_effector_link_indices,
            joint_min,
            joint_max,
        )
        start = np.zeros(6)
        interface.right_arm_angles = start.copy()
        interface.session_start_angles["right"] = start.copy()
        current = interface.get_current_end_effector_position("right")
        target = current + np.array([0.0, 0.01, 0.0])

        solution = interface.solve_ik("right", target)
        assert np.all(solution >= -delta - 1e-9)
        assert np.all(solution <= delta + 1e-9)

        achieved_angles = start.copy()
        achieved_angles[:3] = solution
        achieved, _ = interface.fk_solvers["right"].compute(achieved_angles)
        assert np.linalg.norm(achieved - target) < np.linalg.norm(current - target)
    finally:
        visualizer.disconnect()


def test_stale_vr_stream_requests_immediate_torque_off() -> None:
    class MockRobotInterface:
        is_engaged = True

        def __init__(self):
            self.stop_calls = 0

        def emergency_disengage(self):
            self.stop_calls += 1
            self.is_engaged = False

    control = ControlLoop(asyncio.Queue(), TelegripConfig())
    robot = MockRobotInterface()
    control.robot_interface = robot
    control.vr_freshness_check = lambda: False

    control._enforce_vr_freshness()

    assert robot.stop_calls == 1
    assert not robot.is_engaged


def test_torque_free_connect_never_enables_torque() -> None:
    events = []

    class MockBus:
        motors = ["shoulder_pan", "gripper"]
        is_connected = False

        def connect(self):
            self.is_connected = True
            events.append("connect")

        def disable_torque(self, num_retry=0):
            events.append(("disable_torque", num_retry))

        def write(self, register, motor, value):
            events.append(("write", register, motor, value))

    class MockConfig:
        position_p_coefficient = 16
        position_i_coefficient = 0
        position_d_coefficient = 32

    class MockRobot:
        id = "black_arm"
        is_calibrated = True
        bus = MockBus()
        config = MockConfig()

    RobotInterface._connect_torque_free(MockRobot())

    assert events[0] == "connect"
    assert events[1] == ("disable_torque", 3)
    assert events[-1] == ("disable_torque", 3)
    assert not any(event == "enable_torque" for event in events)


def test_failed_handshake_closes_serial_without_enabling_torque() -> None:
    events = []

    class MockBus:
        motors = []
        is_connected = False

        def connect(self):
            self.is_connected = True
            events.append("connect")
            raise RuntimeError("missing motors")

        def disable_torque(self, num_retry=0):
            events.append(("disable_torque", num_retry))

        def disconnect(self, disable_torque=True):
            events.append(("disconnect", disable_torque))
            self.is_connected = False

    class MockRobot:
        id = "black_arm"
        bus = MockBus()

    with pytest.raises(RuntimeError, match="missing motors"):
        RobotInterface._connect_torque_free(MockRobot())

    assert events == [
        "connect",
        ("disable_torque", 3),
        ("disconnect", False),
    ]


@pytest.mark.parametrize("hand", ["left", "right"])
def test_vr_up_stays_robot_positive_z_before_joint_transform(hand: str) -> None:
    async def scenario():
        queue = asyncio.Queue()
        server = VRWebSocketServer(queue, TelegripConfig())
        base = {
            "position": {"x": 0.1, "y": 1.0, "z": -0.2},
            "rotation": {"x": 0.0, "y": 0.0, "z": 0.0},
            "quaternion": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
            "gripActive": True,
            "trigger": 0,
        }
        await server.process_single_controller(hand, base)
        while not queue.empty():
            queue.get_nowait()

        moved_up = dict(base)
        moved_up["position"] = dict(base["position"], y=1.02)
        await server.process_single_controller(hand, moved_up)
        goal = queue.get_nowait()

        np.testing.assert_allclose(goal.target_position, [0.0, 0.0, 0.002])

    asyncio.run(scenario())


def test_engage_requires_grip_release_before_new_position_origin() -> None:
    async def scenario():
        queue = asyncio.Queue()
        server = VRWebSocketServer(queue, TelegripConfig())
        held = {
            "position": {"x": 0.1, "y": 1.0, "z": -0.2},
            "rotation": {"x": 0.0, "y": 0.0, "z": 0.0},
            "quaternion": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
            "gripActive": True,
            "trigger": 0,
        }

        await server.process_single_controller("right", held)
        while not queue.empty():
            queue.get_nowait()

        server.require_grip_release_after_engage()
        moved_while_held = dict(held)
        moved_while_held["position"] = dict(held["position"], z=-0.35)
        await server.process_single_controller("right", moved_while_held)
        assert queue.empty()

        released = dict(moved_while_held, gripActive=False)
        await server.process_single_controller("right", released)
        await server.process_single_controller("right", held)
        goals = []
        while not queue.empty():
            goals.append(queue.get_nowait())

        assert goals
        assert goals[0].metadata["reset_target_to_current"] is True
        np.testing.assert_allclose(goals[-1].target_position, np.zeros(3))

    asyncio.run(scenario())
