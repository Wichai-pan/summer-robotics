#!/usr/bin/env python3
"""Offline TeleGrip IK A/B comparison; this file never opens robot devices.

A = TeleGrip's original PyBullet DLS solver, with reference poses disabled.
B = the bounded three-joint SciPy least-squares solver added during bring-up.

The harness imports no LeRobot/RobotInterface module, does not enumerate /dev,
and connects PyBullet with DIRECT.  It only reads an URDF and a JSON case file.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np
import pybullet as p


REPO_ROOT = Path(__file__).resolve().parents[1]
TELEGRIP_ROOT = REPO_ROOT / "external" / "telegrip"
sys.path.insert(0, str(TELEGRIP_ROOT))

from telegrip.config import END_EFFECTOR_LINK_NAME, NUM_JOINTS  # noqa: E402
from telegrip.core.kinematics import (  # noqa: E402
    ForwardKinematics,
    IKSolver,
    OriginalDLSIKSolver,
)


STRATEGIES = {
    "A": "A_original_dls",
    "B": "B_bounded_least_squares",
}


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--cases",
        type=Path,
        default=REPO_ROOT / "artifacts" / "telegrip-ik-ab-cases-20260909.json",
    )
    parser.add_argument(
        "--urdf",
        type=Path,
        default=TELEGRIP_ROOT / "URDF" / "SO100" / "so100.urdf",
    )
    parser.add_argument("--output", type=Path)
    return parser.parse_args()


def load_robot(urdf: Path, yaw_deg: float) -> tuple[int, list[int], int]:
    orientation = p.getQuaternionFromEuler([0.0, 0.0, math.radians(yaw_deg)])
    robot_id = p.loadURDF(
        str(urdf),
        [0.0, 0.0, 0.0],
        orientation,
        useFixedBase=True,
    )
    joint_by_name = {}
    end_effector = None
    for index in range(p.getNumJoints(robot_id)):
        info = p.getJointInfo(robot_id, index)
        joint_by_name[info[1].decode("utf-8")] = index
        if info[12].decode("utf-8") == END_EFFECTOR_LINK_NAME:
            end_effector = index
    joint_indices = [joint_by_name[str(index)] for index in range(1, 7)]
    if end_effector is None:
        raise RuntimeError(f"Missing end-effector link {END_EFFECTOR_LINK_NAME}")
    return robot_id, joint_indices, end_effector


def joint_limits(robot_id: int, joint_indices: list[int]) -> tuple[np.ndarray, np.ndarray]:
    lower = []
    upper = []
    for index in joint_indices:
        info = p.getJointInfo(robot_id, index)
        lower.append(math.degrees(info[8]))
        upper.append(math.degrees(info[9]))
    return np.asarray(lower), np.asarray(upper)


def motor_to_urdf(motor_deg: np.ndarray, transform: dict) -> np.ndarray:
    signs = np.asarray(transform["signs"], dtype=float)
    offsets = np.asarray(transform["offsets_deg"], dtype=float)
    urdf = signs * (motor_deg - offsets)
    urdf[4] = (urdf[4] + 180.0) % 360.0 - 180.0
    return urdf


def evaluate_case(case: dict, urdf: Path) -> dict:
    yaw_deg = float(case.get("arm_mount_yaw_deg", 0.0))
    start_motor = np.asarray(case["start_motor_deg"], dtype=float)
    if start_motor.shape != (NUM_JOINTS,):
        raise ValueError("start_motor_deg must contain six values")
    start_urdf = motor_to_urdf(start_motor, case["joint_transform"])
    target_delta = np.asarray(case["target_delta_m"], dtype=float)

    robot_a, joints_a, tip_a = load_robot(urdf, yaw_deg)
    robot_b, joints_b, tip_b = load_robot(urdf, yaw_deg)
    lower_a, upper_a = joint_limits(robot_a, joints_a)
    lower_b, upper_b = joint_limits(robot_b, joints_b)
    fk_a = ForwardKinematics(0, robot_a, joints_a, tip_a)
    fk_b = ForwardKinematics(0, robot_b, joints_b, tip_b)
    start_tip, _ = fk_a.compute(start_urdf)
    target_tip = start_tip + target_delta

    solver_a = OriginalDLSIKSolver(
        0,
        robot_a,
        joints_a,
        tip_a,
        lower_a,
        upper_a,
        arm_name="left",
        use_reference_poses=False,
    )
    solution_a = solver_a.solve(target_tip, None, start_urdf)
    executed_a = start_urdf.copy()
    executed_a[:3] = solution_a
    achieved_a, _ = fk_a.compute(executed_a)

    window_deg = float(case.get("b_session_window_deg", 5.0))
    solver_b = IKSolver(
        0,
        robot_b,
        joints_b,
        tip_b,
        lower_b,
        upper_b,
        arm_name="left",
        use_reference_poses=False,
    )
    solution_b = solver_b.solve(
        target_tip,
        None,
        start_urdf,
        lower_limits_deg=start_urdf[:3] - window_deg,
        upper_limits_deg=start_urdf[:3] + window_deg,
    )
    executed_b = start_urdf.copy()
    executed_b[:3] = solution_b
    achieved_b, _ = fk_b.compute(executed_b)

    raw_a = solver_a.last_raw_solution_deg
    raw_a_tip = None
    raw_a_error_mm = None
    if raw_a is not None and raw_a.size >= NUM_JOINTS:
        raw_a_full = np.asarray(raw_a[:NUM_JOINTS], dtype=float)
        raw_a_tip = fk_a.compute(raw_a_full)[0]
        raw_a_error_mm = float(np.linalg.norm(raw_a_tip - target_tip) * 1000.0)

    return {
        "name": case["name"],
        "start_motor_deg": start_motor.tolist(),
        "start_urdf_deg": start_urdf.tolist(),
        "start_tip_m": start_tip.tolist(),
        "target_delta_m": target_delta.tolist(),
        "target_tip_m": target_tip.tolist(),
        "A": {
            "strategy": STRATEGIES["A"],
            "reference_poses": False,
            "session_bounds": False,
            "returned_j1_j3_urdf_deg": solution_a.tolist(),
            "raw_dls_all_joints_urdf_deg": (
                None if raw_a is None else raw_a.tolist()
            ),
            "executed_with_recorded_j4_j6_urdf_deg": executed_a.tolist(),
            "achieved_tip_m": achieved_a.tolist(),
            "executed_tip_error_mm": float(
                np.linalg.norm(achieved_a - target_tip) * 1000.0
            ),
            "raw_dls_tip_m": None if raw_a_tip is None else raw_a_tip.tolist(),
            "raw_dls_tip_error_mm": raw_a_error_mm,
        },
        "B": {
            "strategy": STRATEGIES["B"],
            "reference_poses": False,
            "session_bounds_deg": window_deg,
            "returned_j1_j3_urdf_deg": solution_b.tolist(),
            "executed_with_recorded_j4_j6_urdf_deg": executed_b.tolist(),
            "achieved_tip_m": achieved_b.tolist(),
            "executed_tip_error_mm": float(
                np.linalg.norm(achieved_b - target_tip) * 1000.0
            ),
        },
    }


def main() -> int:
    args = parse_args()
    payload = json.loads(args.cases.read_text(encoding="utf-8"))
    if payload.get("hardware_access") is not False:
        raise ValueError("case file must explicitly declare hardware_access=false")
    if not args.urdf.is_file():
        raise FileNotFoundError(args.urdf)

    client = p.connect(p.DIRECT)
    if client < 0:
        raise RuntimeError("PyBullet DIRECT connection failed")
    try:
        results = [evaluate_case(case, args.urdf) for case in payload["cases"]]
    finally:
        p.disconnect(client)

    report = {
        "hardware_access": False,
        "serial_modules_imported": False,
        "A": STRATEGIES["A"],
        "B": STRATEGIES["B"],
        "cases": results,
    }
    encoded = json.dumps(report, indent=2, ensure_ascii=False)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(encoded + "\n", encoding="utf-8")
    print(encoded)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
