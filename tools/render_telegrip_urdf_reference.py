#!/usr/bin/env python3
"""Render deterministic SO100 URDF zero/positive-joint reference images."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image, ImageDraw, ImageFont
import pybullet as p


JOINT_LABELS = (
    "J1 shoulder_pan",
    "J2 shoulder_lift",
    "J3 elbow_flex",
    "J4 wrist_flex",
    "J5 wrist_roll",
    "J6 gripper",
)


def set_pose(robot_id: int, angles_deg: np.ndarray) -> None:
    for index, angle in enumerate(angles_deg):
        p.resetJointState(robot_id, index, math.radians(float(angle)))


def render(robot_id: int, width: int = 600, height: int = 600) -> Image.Image:
    view = p.computeViewMatrixFromYawPitchRoll(
        cameraTargetPosition=[0.0, -0.19, 0.16],
        distance=0.62,
        yaw=42,
        pitch=-22,
        roll=0,
        upAxisIndex=2,
    )
    projection = p.computeProjectionMatrixFOV(
        fov=44, aspect=width / height, nearVal=0.02, farVal=2.0
    )
    _, _, rgba, _, _ = p.getCameraImage(
        width,
        height,
        viewMatrix=view,
        projectionMatrix=projection,
        renderer=p.ER_TINY_RENDERER,
        shadow=1,
        lightDirection=[-1, -1, 2],
    )
    return Image.fromarray(np.asarray(rgba, dtype=np.uint8), mode="RGBA").convert("RGB")


def label_panel(image: Image.Image, title: str, subtitle: str) -> Image.Image:
    canvas = Image.new("RGB", (image.width, image.height + 54), "white")
    canvas.paste(image, (0, 54))
    draw = ImageDraw.Draw(canvas)
    font = ImageFont.load_default()
    draw.text((12, 8), title, fill=(15, 23, 42), font=font)
    draw.text((12, 28), subtitle, fill=(71, 85, 105), font=font)
    return canvas


def urdf_joint_metadata(urdf_path: Path) -> list[dict]:
    root = ET.parse(urdf_path).getroot()
    rows = []
    for index, label in enumerate(JOINT_LABELS, start=1):
        joint = root.find(f"./joint[@name='{index}']")
        if joint is None:
            raise RuntimeError(f"URDF joint {index} not found")
        axis = [float(value) for value in joint.find("axis").attrib["xyz"].split()]
        origin = [float(value) for value in joint.find("origin").attrib["xyz"].split()]
        limit = joint.find("limit")
        rows.append(
            {
                "index": index,
                "label": label,
                "parent": joint.find("parent").attrib["link"],
                "child": joint.find("child").attrib["link"],
                "axis_in_joint_frame": axis,
                "origin_xyz_m": origin,
                "lower_deg": math.degrees(float(limit.attrib["lower"])),
                "upper_deg": math.degrees(float(limit.attrib["upper"])),
            }
        )
    return rows


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--urdf",
        type=Path,
        default=Path("external/telegrip/URDF/SO100/so100.urdf"),
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path("artifacts/telegrip-calibration/urdf-reference"),
    )
    parser.add_argument("--positive-deg", type=float, default=20.0)
    args = parser.parse_args()

    urdf_path = args.urdf.resolve()
    output_dir = args.output_dir.resolve()
    output_dir.mkdir(parents=True, exist_ok=True)
    client = p.connect(p.DIRECT)
    try:
        p.resetSimulation()
        p.setGravity(0, 0, -9.81)
        p.configureDebugVisualizer(p.COV_ENABLE_GUI, 0)
        robot_id = p.loadURDF(str(urdf_path), useFixedBase=True)
        p.changeDynamics(robot_id, -1, lateralFriction=1.0)

        zero = np.zeros(6)
        set_pose(robot_id, zero)
        zero_image = label_panel(
            render(robot_id),
            "TeleGrip SO100 URDF zero pose",
            "All URDF joints = 0 deg; axes use the right-hand rule",
        )
        zero_path = output_dir / "so100_urdf_zero.png"
        zero_image.save(zero_path)

        pairs = []
        metadata = urdf_joint_metadata(urdf_path)
        for index, row in enumerate(metadata):
            set_pose(robot_id, zero)
            before = label_panel(render(robot_id), row["label"], "0 deg")
            positive = zero.copy()
            positive[index] = args.positive_deg
            set_pose(robot_id, positive)
            after = label_panel(
                render(robot_id), row["label"], f"URDF +{args.positive_deg:g} deg"
            )
            pair = Image.new("RGB", (before.width * 2, before.height), "white")
            pair.paste(before, (0, 0))
            pair.paste(after, (before.width, 0))
            pair.save(output_dir / f"so100_j{index + 1}_positive.png")
            pairs.append(pair)

        montage = Image.new(
            "RGB", (pairs[0].width * 2, pairs[0].height * 3), (226, 232, 240)
        )
        for index, pair in enumerate(pairs):
            montage.paste(
                pair,
                ((index % 2) * pair.width, (index // 2) * pair.height),
            )
        montage_path = output_dir / "so100_urdf_positive_directions.png"
        montage.save(montage_path)

        metadata_path = output_dir / "so100_urdf_reference.json"
        metadata_path.write_text(
            json.dumps(
                {
                    "urdf": str(args.urdf),
                    "positive_delta_deg": args.positive_deg,
                    "convention": "motor_deg = sign * urdf_deg + offset_deg",
                    "joints": metadata,
                },
                indent=2,
            )
            + "\n",
            encoding="utf-8",
        )
    finally:
        p.disconnect(client)

    print(zero_path)
    print(montage_path)
    print(metadata_path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
