#!/usr/bin/env python3
"""Torque-safe capture and offline motor<->URDF joint-transform fitting."""

from __future__ import annotations

import argparse
from contextlib import contextmanager
from datetime import datetime, timezone
import json
from pathlib import Path
import time

import numpy as np
import pybullet as p

from lerobot.robots.so_follower.so_follower import SOFollower, SOFollowerRobotConfig


JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")
ALL_JOINTS = JOINTS + ("gripper",)
BLACK_STARTUP_SEED_JOINTS = JOINTS[:4]
ARM_DEFAULTS = {
    "left": ("/dev/ttySO100blue", "black_arm"),
    "right": ("/dev/ttySO100red", "white_arm_leader_follow"),
}


def parse_angles(value: str) -> list[float]:
    values = [float(item.strip()) for item in value.split(",")]
    if len(values) != len(JOINTS) or not np.all(np.isfinite(values)):
        raise argparse.ArgumentTypeError("expected five finite comma-separated degrees")
    return values


def make_robot(arm: str, port: str | None, robot_id: str | None) -> SOFollower:
    default_port, default_id = ARM_DEFAULTS[arm]
    config = SOFollowerRobotConfig(
        port=port or default_port,
        id=robot_id or default_id,
        use_degrees=True,
        disable_torque_on_disconnect=True,
    )
    return SOFollower(config)


@contextmanager
def raw_bus(robot: SOFollower):
    """Open only the bus; never invoke follower configure/calibrate hooks."""
    robot.bus.connect()
    try:
        yield robot.bus
    finally:
        if robot.bus.is_connected:
            robot.bus.disconnect(disable_torque=False)


def read_state(bus) -> tuple[dict[str, int], dict[str, float]]:
    torque = bus.sync_read("Torque_Enable", normalize=False, num_retry=3)
    positions = bus.sync_read("Present_Position", num_retry=3)
    return (
        {joint: int(torque[joint]) for joint in ALL_JOINTS},
        {joint: float(positions[joint]) for joint in ALL_JOINTS},
    )


def force_torque_off(bus) -> None:
    errors = []
    for joint in ALL_JOINTS:
        try:
            bus.disable_torque(joint, num_retry=3)
        except Exception as exc:
            errors.append(f"{joint}: {exc}")
    verified = bus.sync_read("Torque_Enable", normalize=False, num_retry=3)
    enabled = [joint for joint in ALL_JOINTS if int(verified[joint])]
    if errors or enabled:
        detail = "; ".join(errors + (["still enabled: " + ", ".join(enabled)] if enabled else []))
        raise RuntimeError("torque-disable verification failed: " + detail)


def selected_arms(value: str) -> list[str]:
    return ["left", "right"] if value == "both" else [value]


def audit(args) -> int:
    result = {"mode": "strict_read_only", "arms": {}}
    unsafe = False
    for arm in selected_arms(args.arm):
        robot = make_robot(arm, getattr(args, f"{arm}_port"), getattr(args, f"{arm}_id"))
        with raw_bus(robot) as bus:
            torque, positions = read_state(bus)
        result["arms"][arm] = {"torque_enable": torque, "motor_deg": positions}
        unsafe |= any(torque.values())
    print(json.dumps(result, indent=2))
    if unsafe:
        print("UNSAFE: torque is enabled; stop and remove power or run the explicit torque-off step.")
        return 3
    return 0


def audit_wrist_roll_registers(args) -> int:
    """Read J5 startup-critical registers without writing anything."""
    arm = args.arm
    robot = make_robot(arm, getattr(args, f"{arm}_port"), getattr(args, f"{arm}_id"))
    with raw_bus(robot) as bus:
        torque = bus.sync_read("Torque_Enable", normalize=False, num_retry=3)
        result = {
            "mode": "strict_read_only_wrist_roll_registers",
            "arm": arm,
            "torque_enable": {
                joint: int(torque[joint]) for joint in ALL_JOINTS
            },
            "wrist_roll": {
                "homing_offset_raw": int(
                    bus.read(
                        "Homing_Offset",
                        "wrist_roll",
                        normalize=False,
                        num_retry=3,
                    )
                ),
                "present_position_raw": int(
                    bus.read(
                        "Present_Position",
                        "wrist_roll",
                        normalize=False,
                        num_retry=3,
                    )
                ),
                "goal_position_raw": int(
                    bus.read(
                        "Goal_Position",
                        "wrist_roll",
                        normalize=False,
                        num_retry=3,
                    )
                ),
                "present_position_deg": float(
                    bus.read(
                        "Present_Position",
                        "wrist_roll",
                        normalize=True,
                        num_retry=3,
                    )
                ),
                "goal_position_deg": float(
                    bus.read(
                        "Goal_Position",
                        "wrist_roll",
                        normalize=True,
                        num_retry=3,
                    )
                ),
                "operating_mode": int(
                    bus.read(
                        "Operating_Mode",
                        "wrist_roll",
                        normalize=False,
                        num_retry=3,
                    )
                ),
                "min_position_limit_raw": int(
                    bus.read(
                        "Min_Position_Limit",
                        "wrist_roll",
                        normalize=False,
                        num_retry=3,
                    )
                ),
                "max_position_limit_raw": int(
                    bus.read(
                        "Max_Position_Limit",
                        "wrist_roll",
                        normalize=False,
                        num_retry=3,
                    )
                ),
                "phase_raw": int(
                    bus.read("Phase", "wrist_roll", normalize=False, num_retry=3)
                ),
                "p_coefficient": int(
                    bus.read(
                        "P_Coefficient",
                        "wrist_roll",
                        normalize=False,
                        num_retry=3,
                    )
                ),
                "i_coefficient": int(
                    bus.read(
                        "I_Coefficient",
                        "wrist_roll",
                        normalize=False,
                        num_retry=3,
                    )
                ),
                "d_coefficient": int(
                    bus.read(
                        "D_Coefficient",
                        "wrist_roll",
                        normalize=False,
                        num_retry=3,
                    )
                ),
                "goal_velocity_raw": int(
                    bus.read(
                        "Goal_Velocity",
                        "wrist_roll",
                        normalize=False,
                        num_retry=3,
                    )
                ),
                "present_velocity_raw": int(
                    bus.read(
                        "Present_Velocity",
                        "wrist_roll",
                        normalize=False,
                        num_retry=3,
                    )
                ),
                "present_load_raw": int(
                    bus.read(
                        "Present_Load",
                        "wrist_roll",
                        normalize=False,
                        num_retry=3,
                    )
                ),
                "present_current_raw": int(
                    bus.read(
                        "Present_Current",
                        "wrist_roll",
                        normalize=False,
                        num_retry=3,
                    )
                ),
                "moving_raw": int(
                    bus.read("Moving", "wrist_roll", normalize=False, num_retry=3)
                ),
                "status_raw": int(
                    bus.read("Status", "wrist_roll", normalize=False, num_retry=3)
                ),
            },
        }
    print(json.dumps(result, indent=2))
    return 3 if any(result["torque_enable"].values()) else 0


def _raw_circular_distance(first: int, second: int, resolution: int = 4096) -> int:
    delta = abs(int(first) - int(second)) % resolution
    return min(delta, resolution - delta)


def _require_torque_off(bus) -> dict[str, int]:
    torque = bus.sync_read("Torque_Enable", normalize=False, num_retry=3)
    result = {joint: int(torque[joint]) for joint in ALL_JOINTS}
    enabled = [joint for joint, value in result.items() if value]
    if enabled:
        raise RuntimeError("torque enabled for " + ", ".join(enabled))
    return result


def _stable_raw_position(bus, joint: str, samples: int, interval: float) -> int:
    values = []
    for index in range(samples):
        values.append(
            int(
                bus.read(
                    "Present_Position", joint, normalize=False, num_retry=3
                )
            )
        )
        if index + 1 < samples:
            time.sleep(interval)
    if max(values) - min(values) > 8:
        raise RuntimeError(f"{joint} feedback is not stable: {values}")
    return int(round(float(np.median(values))))


def seed_black_startup_goals(args) -> int:
    """Supervised torque-free capture of black-arm J1-J4 startup goals."""
    raise RuntimeError(
        "retired unsafe recovery: the 2026-09-10 black-arm test proved that "
        "writing Goal_Position automatically enables the target STS3215; "
        "startup handoff must run inside RobotInterface.engage"
    )

    if args.confirm != "SEED_BLACK_J1_J4":
        raise RuntimeError("refusing write: pass --confirm SEED_BLACK_J1_J4")
    if args.countdown_s < 5:
        raise RuntimeError("refusing write: countdown must be at least 5 seconds")
    if args.stability_samples < 3:
        raise RuntimeError("refusing write: at least 3 stability samples are required")

    robot = make_robot("left", args.left_port, args.left_id)
    result = {
        "mode": "supervised_torque_free_black_startup_goal_seed",
        "joints": {},
    }
    with raw_bus(robot) as bus:
        _require_torque_off(bus)
        planned = {}
        for joint in BLACK_STARTUP_SEED_JOINTS:
            present = _stable_raw_position(
                bus, joint, args.stability_samples, args.stability_interval
            )
            lower = int(
                bus.read(
                    "Min_Position_Limit", joint, normalize=False, num_retry=3
                )
            )
            upper = int(
                bus.read(
                    "Max_Position_Limit", joint, normalize=False, num_retry=3
                )
            )
            if lower > upper or not lower <= present <= upper:
                raise RuntimeError(
                    f"{joint} present raw {present} is outside limits "
                    f"[{lower}, {upper}]"
                )
            planned[joint] = {
                "present_raw": present,
                "goal_before_raw": int(
                    bus.read(
                        "Goal_Position", joint, normalize=False, num_retry=3
                    )
                ),
                "min_raw": lower,
                "max_raw": upper,
            }

        print(json.dumps({"preflight": planned}, indent=2), flush=True)
        for remaining in range(args.countdown_s, 0, -1):
            print(
                f"SEED BLACK J1-J4 in {remaining}: support the arm; "
                "12V cutoff ready",
                flush=True,
            )
            time.sleep(1.0)

        try:
            for joint in BLACK_STARTUP_SEED_JOINTS:
                _require_torque_off(bus)
                present_before = _stable_raw_position(
                    bus, joint, args.stability_samples, args.stability_interval
                )
                expected = planned[joint]["present_raw"]
                if abs(present_before - expected) > args.max_prewrite_drift_raw:
                    raise RuntimeError(
                        f"{joint} moved during countdown: "
                        f"{expected} -> {present_before} raw"
                    )

                bus.write(
                    "Goal_Position",
                    joint,
                    present_before,
                    normalize=False,
                    num_retry=3,
                )
                # Check torque before any other post-write register so a
                # firmware side effect is caught at the first possible read.
                torque_after = _require_torque_off(bus)
                goal_after = int(
                    bus.read(
                        "Goal_Position", joint, normalize=False, num_retry=3
                    )
                )
                time.sleep(args.postwrite_observe_s)
                torque_after = _require_torque_off(bus)
                moving_after = int(
                    bus.read("Moving", joint, normalize=False, num_retry=3)
                )
                present_after = int(
                    bus.read(
                        "Present_Position", joint, normalize=False, num_retry=3
                    )
                )
                moved_raw = _raw_circular_distance(
                    present_after, present_before
                )
                if goal_after != present_before:
                    raise RuntimeError(
                        f"{joint} goal readback mismatch: "
                        f"{present_before} != {goal_after}"
                    )
                if moving_after or moved_raw > args.max_postwrite_move_raw:
                    raise RuntimeError(
                        f"{joint} moved after goal seed: moving={moving_after}, "
                        f"delta={moved_raw} raw"
                    )
                result["joints"][joint] = {
                    **planned[joint],
                    "present_before_raw": present_before,
                    "goal_after_raw": goal_after,
                    "present_after_raw": present_after,
                    "moved_raw": moved_raw,
                    "moving_after": moving_after,
                    "torque_after": torque_after,
                }
        except Exception:
            try:
                force_torque_off(bus)
            except Exception as torque_exc:
                print(
                    f"CRITICAL: torque-off verification failed: {torque_exc}; "
                    "CUT BLACK-ARM 12V NOW",
                    flush=True,
                )
            raise

        result["final_torque"] = _require_torque_off(bus)

    print(json.dumps(result, indent=2))
    return 0


def recenter_wrist_roll(args) -> int:
    """Recenter only J5 while torque-free; never write a goal position."""
    if args.confirm != "RECENTER_J5":
        raise RuntimeError("refusing write: pass --confirm RECENTER_J5")

    arm = args.arm
    robot = make_robot(arm, getattr(args, f"{arm}_port"), getattr(args, f"{arm}_id"))
    calibration_path = robot.calibration_fpath
    calibration_document = json.loads(calibration_path.read_text(encoding="utf-8"))
    file_old_offset = int(calibration_document["wrist_roll"]["homing_offset"])
    if file_old_offset != args.expected_old_homing_offset:
        raise RuntimeError(
            "refusing write: calibration file wrist_roll homing_offset "
            f"is {file_old_offset}, expected {args.expected_old_homing_offset}"
        )

    result = {
        "mode": "torque_free_j5_homing_recenter",
        "arm": arm,
        "calibration_file": str(calibration_path),
        "before": {},
        "after": {},
    }
    hardware_written = False
    with raw_bus(robot) as bus:
        torque_before = bus.sync_read("Torque_Enable", normalize=False, num_retry=3)
        enabled = [joint for joint in ALL_JOINTS if int(torque_before[joint])]
        if enabled:
            raise RuntimeError(
                "refusing write: torque enabled for " + ", ".join(enabled)
            )

        hardware_old_offset = int(
            bus.read("Homing_Offset", "wrist_roll", normalize=False, num_retry=3)
        )
        present_before = int(
            bus.read("Present_Position", "wrist_roll", normalize=False, num_retry=3)
        )
        result["before"] = {
            "torque_enable": {joint: int(torque_before[joint]) for joint in ALL_JOINTS},
            "homing_offset": hardware_old_offset,
            "present_position_raw": present_before,
        }
        if hardware_old_offset != args.expected_old_homing_offset:
            raise RuntimeError(
                "refusing write: hardware wrist_roll Homing_Offset "
                f"is {hardware_old_offset}, expected {args.expected_old_homing_offset}"
            )
        if _raw_circular_distance(present_before, args.expected_present_raw) > args.max_present_error_raw:
            raise RuntimeError(
                "refusing write: wrist_roll moved from confirmed zero; "
                f"raw is {present_before}, expected {args.expected_present_raw} "
                f"+/- {args.max_present_error_raw}"
            )

        try:
            bus.write(
                "Homing_Offset",
                "wrist_roll",
                args.new_homing_offset,
                normalize=False,
                num_retry=3,
            )
            hardware_written = True
            hardware_new_offset = int(
                bus.read("Homing_Offset", "wrist_roll", normalize=False, num_retry=3)
            )
            present_after = int(
                bus.read("Present_Position", "wrist_roll", normalize=False, num_retry=3)
            )
            torque_after = bus.sync_read("Torque_Enable", normalize=False, num_retry=3)
            if hardware_new_offset != args.new_homing_offset:
                raise RuntimeError(
                    f"J5 Homing_Offset verification returned {hardware_new_offset}"
                )
            if _raw_circular_distance(present_after, args.target_present_raw) > args.max_present_error_raw:
                raise RuntimeError(
                    "J5 recenter verification failed: Present_Position raw "
                    f"is {present_after}, expected {args.target_present_raw} "
                    f"+/- {args.max_present_error_raw}"
                )
            enabled_after = [joint for joint in ALL_JOINTS if int(torque_after[joint])]
            if enabled_after:
                raise RuntimeError(
                    "torque unexpectedly enabled for " + ", ".join(enabled_after)
                )

            calibration_document["wrist_roll"]["homing_offset"] = args.new_homing_offset
            temporary_path = calibration_path.with_suffix(calibration_path.suffix + ".tmp")
            temporary_path.write_text(
                json.dumps(calibration_document, indent=4) + "\n", encoding="utf-8"
            )
            temporary_path.replace(calibration_path)
            result["after"] = {
                "torque_enable": {joint: int(torque_after[joint]) for joint in ALL_JOINTS},
                "homing_offset": hardware_new_offset,
                "present_position_raw": present_after,
            }
        except Exception:
            if hardware_written:
                bus.write(
                    "Homing_Offset",
                    "wrist_roll",
                    args.expected_old_homing_offset,
                    normalize=False,
                    num_retry=3,
                )
                restored = int(
                    bus.read("Homing_Offset", "wrist_roll", normalize=False, num_retry=3)
                )
                if restored != args.expected_old_homing_offset:
                    raise RuntimeError(
                        "J5 update failed and hardware rollback also failed: "
                        f"Homing_Offset is {restored}"
                    )
            raise

    print(json.dumps(result, indent=2))
    return 0


def capture(args) -> int:
    record = {
        "schema": 1,
        "captured_at": datetime.now(timezone.utc).isoformat(),
        "label": args.label,
        "expected_urdf_deg": dict(zip(JOINTS, args.urdf_deg, strict=True)),
        "arms": {},
    }
    for arm in selected_arms(args.arm):
        robot = make_robot(arm, getattr(args, f"{arm}_port"), getattr(args, f"{arm}_id"))
        with raw_bus(robot) as bus:
            initial_torque = bus.sync_read("Torque_Enable", normalize=False, num_retry=3)
            force_torque_off(bus)
            if any(int(value) for value in initial_torque.values()):
                raise RuntimeError(
                    f"{arm}: torque was enabled and has now been disabled; "
                    "re-support/reposition the arm, then capture again"
                )
            samples = []
            for _ in range(args.samples):
                _, positions = read_state(bus)
                samples.append([positions[joint] for joint in JOINTS])
                time.sleep(args.interval)
        array = np.asarray(samples, dtype=float)
        record["arms"][arm] = {
            "motor_deg_mean": dict(zip(JOINTS, array.mean(axis=0).tolist(), strict=True)),
            "motor_deg_std": dict(zip(JOINTS, array.std(axis=0).tolist(), strict=True)),
            "sample_count": args.samples,
        }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(record, indent=2) + "\n", encoding="utf-8")
    print(args.output.resolve())
    return 0


def fit(args) -> int:
    records = [json.loads(path.read_text(encoding="utf-8")) for path in args.captures]
    candidate = {
        "schema": 1,
        "calibrated": False,
        "reason": "offline candidate only; requires PyBullet and supervised validation",
        "joint_transform": {},
        "fit": {},
    }
    for arm in ("left", "right"):
        available = [record for record in records if arm in record.get("arms", {})]
        if not available:
            continue
        signs = []
        offsets = []
        stats = {}
        for joint in JOINTS:
            urdf = np.asarray([record["expected_urdf_deg"][joint] for record in available])
            motor = np.asarray([record["arms"][arm]["motor_deg_mean"][joint] for record in available])
            if float(np.ptp(urdf)) < args.min_span_deg:
                raise RuntimeError(f"{arm} {joint}: URDF reference span is too small")
            fits = []
            for sign in (-1.0, 1.0):
                offset = float(np.mean(motor - sign * urdf))
                residual = motor - (sign * urdf + offset)
                fits.append((float(np.sqrt(np.mean(residual**2))), sign, offset, residual))
            rms, sign, offset, residual = min(fits, key=lambda item: item[0])
            if float(np.max(np.abs(residual))) > args.max_residual_deg:
                raise RuntimeError(f"{arm} {joint}: fit residual exceeds limit")
            signs.append(int(sign))
            offsets.append(offset)
            stats[joint] = {
                "span_deg": float(np.ptp(urdf)),
                "rms_residual_deg": rms,
                "max_residual_deg": float(np.max(np.abs(residual))),
            }
        candidate["joint_transform"][arm] = {
            "calibrated": False,
            "signs": signs + [1],
            "offsets_deg": offsets + [0.0],
            "note": "first five joints fitted; gripper remains locked/unfitted",
        }
        candidate["fit"][arm] = stats
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(candidate, indent=2) + "\n", encoding="utf-8")
    print(args.output.resolve())
    return 0


def validate(args) -> int:
    """Validate a false-calibrated candidate against captures and URDF FK."""
    candidate = json.loads(args.candidate.read_text(encoding="utf-8"))
    if candidate.get("calibrated") is not False:
        raise RuntimeError("validation only accepts an offline calibrated:false candidate")
    records = [json.loads(path.read_text(encoding="utf-8")) for path in args.captures]
    client = p.connect(p.DIRECT)
    report = {"passed": True, "candidate": str(args.candidate), "checks": []}
    try:
        robot_id = p.loadURDF(str(args.urdf.resolve()), useFixedBase=True)
        tip_index = next(
            index
            for index in range(p.getNumJoints(robot_id))
            if p.getJointInfo(robot_id, index)[12].decode() == "Fixed_Jaw_tip"
        )

        def tip_at(angles: np.ndarray) -> np.ndarray:
            for index, angle in enumerate(angles):
                p.resetJointState(robot_id, index, np.deg2rad(float(angle)))
            return np.asarray(p.getLinkState(robot_id, tip_index)[0])

        for record in records:
            expected = np.asarray([record["expected_urdf_deg"][joint] for joint in JOINTS])
            expected_full = np.concatenate((expected, [0.0]))
            for arm, arm_record in record.get("arms", {}).items():
                transform = candidate["joint_transform"][arm]
                signs = np.asarray(transform["signs"][: len(JOINTS)], dtype=float)
                offsets = np.asarray(transform["offsets_deg"][: len(JOINTS)], dtype=float)
                motor = np.asarray([arm_record["motor_deg_mean"][joint] for joint in JOINTS])
                inferred = signs * (motor - offsets)
                joint_error = inferred - expected
                inferred_full = np.concatenate((inferred, [0.0]))
                tip_error_mm = float(np.linalg.norm(tip_at(inferred_full) - tip_at(expected_full)) * 1000)
                passed = bool(
                    np.max(np.abs(joint_error)) <= args.max_joint_error_deg
                    and tip_error_mm <= args.max_tip_error_mm
                )
                report["checks"].append(
                    {
                        "label": record.get("label", ""),
                        "arm": arm,
                        "joint_error_deg": dict(zip(JOINTS, joint_error.tolist(), strict=True)),
                        "max_abs_joint_error_deg": float(np.max(np.abs(joint_error))),
                        "fixed_jaw_tip_error_mm": tip_error_mm,
                        "passed": passed,
                    }
                )
                report["passed"] &= passed
    finally:
        p.disconnect(client)

    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(args.output.resolve())
    return 0 if report["passed"] else 4


def add_arm_options(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--arm", choices=("left", "right", "both"), default="both")
    for arm, (port, robot_id) in ARM_DEFAULTS.items():
        parser.add_argument(f"--{arm}-port", default=port)
        parser.add_argument(f"--{arm}-id", default=robot_id)


def main() -> int:
    parser = argparse.ArgumentParser()
    commands = parser.add_subparsers(dest="command", required=True)
    audit_parser = commands.add_parser("audit", help="read registers without writing anything")
    add_arm_options(audit_parser)
    audit_parser.set_defaults(handler=audit)

    audit_wrist_parser = commands.add_parser(
        "audit-wrist-roll-registers",
        help="strict read-only J5 torque/homing/present/goal register audit",
    )
    audit_wrist_parser.add_argument("--arm", choices=("left", "right"), required=True)
    for arm, (port, robot_id) in ARM_DEFAULTS.items():
        audit_wrist_parser.add_argument(f"--{arm}-port", default=port)
        audit_wrist_parser.add_argument(f"--{arm}-id", default=robot_id)
    audit_wrist_parser.set_defaults(handler=audit_wrist_roll_registers)

    seed_parser = commands.add_parser(
        "seed-black-startup-goals",
        help="retired unsafe J1-J4 Goal=Present recovery (always refuses)",
    )
    seed_parser.add_argument("--left-port", default=ARM_DEFAULTS["left"][0])
    seed_parser.add_argument("--left-id", default=ARM_DEFAULTS["left"][1])
    seed_parser.add_argument("--confirm", required=True)
    seed_parser.add_argument("--countdown-s", type=int, default=5)
    seed_parser.add_argument("--stability-samples", type=int, default=3)
    seed_parser.add_argument("--stability-interval", type=float, default=0.05)
    seed_parser.add_argument("--postwrite-observe-s", type=float, default=0.05)
    seed_parser.add_argument("--max-prewrite-drift-raw", type=int, default=8)
    seed_parser.add_argument("--max-postwrite-move-raw", type=int, default=34)
    seed_parser.set_defaults(handler=seed_black_startup_goals)

    recenter_parser = commands.add_parser(
        "recenter-wrist-roll",
        help="torque-free J5-only Homing_Offset update with verification and rollback",
    )
    recenter_parser.add_argument("--arm", choices=("left", "right"), required=True)
    for arm, (port, robot_id) in ARM_DEFAULTS.items():
        recenter_parser.add_argument(f"--{arm}-port", default=port)
        recenter_parser.add_argument(f"--{arm}-id", default=robot_id)
    recenter_parser.add_argument("--expected-old-homing-offset", type=int, required=True)
    recenter_parser.add_argument("--new-homing-offset", type=int, required=True)
    recenter_parser.add_argument("--expected-present-raw", type=int, required=True)
    recenter_parser.add_argument("--target-present-raw", type=int, default=2048)
    recenter_parser.add_argument("--max-present-error-raw", type=int, default=8)
    recenter_parser.add_argument("--confirm", required=True)
    recenter_parser.set_defaults(handler=recenter_wrist_roll)

    capture_parser = commands.add_parser("capture", help="disable torque, verify, then sample")
    add_arm_options(capture_parser)
    capture_parser.add_argument("--label", required=True)
    capture_parser.add_argument("--urdf-deg", type=parse_angles, required=True)
    capture_parser.add_argument("--samples", type=int, default=20)
    capture_parser.add_argument("--interval", type=float, default=0.05)
    capture_parser.add_argument("--output", type=Path, required=True)
    capture_parser.set_defaults(handler=capture)

    fit_parser = commands.add_parser("fit", help="offline fit; never edits TeleGrip config")
    fit_parser.add_argument("captures", nargs="+", type=Path)
    fit_parser.add_argument("--min-span-deg", type=float, default=10.0)
    fit_parser.add_argument("--max-residual-deg", type=float, default=2.0)
    fit_parser.add_argument("--output", type=Path, required=True)
    fit_parser.set_defaults(handler=fit)

    validate_parser = commands.add_parser(
        "validate", help="offline joint and PyBullet fixed-jaw-tip validation"
    )
    validate_parser.add_argument("--candidate", type=Path, required=True)
    validate_parser.add_argument("captures", nargs="+", type=Path)
    validate_parser.add_argument(
        "--urdf",
        type=Path,
        default=Path("external/telegrip/URDF/SO100/so100.urdf"),
    )
    validate_parser.add_argument("--max-joint-error-deg", type=float, default=2.0)
    validate_parser.add_argument("--max-tip-error-mm", type=float, default=10.0)
    validate_parser.add_argument("--output", type=Path, required=True)
    validate_parser.set_defaults(handler=validate)
    args = parser.parse_args()
    return args.handler(args)


if __name__ == "__main__":
    raise SystemExit(main())
