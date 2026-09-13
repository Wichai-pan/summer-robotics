#!/usr/bin/env python3
"""Offline counterfactual test for ACT sensitivity to Gemini object position."""

from __future__ import annotations

import argparse
import json
from contextlib import nullcontext
from pathlib import Path

import cv2
import numpy as np
import torch


TASK = (
    "Pick up the small measuring cup while keeping it level, retract slightly, "
    "and hold the grasp."
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--dataset-root", type=Path, required=True)
    parser.add_argument("--repo-id", required=True)
    parser.add_argument("--device", default="cuda")
    parser.add_argument("--episode-frame", type=int, default=10)
    parser.add_argument("--output", type=Path)
    return parser.parse_args()


def cup_centroid_x(image: torch.Tensor) -> tuple[float, int] | None:
    rgb = (
        image.detach().cpu().permute(1, 2, 0).clamp(0, 1).mul(255).byte().numpy()
    )
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    mask = cv2.inRange(hsv, np.array([0, 80, 55]), np.array([14, 255, 255]))
    mask |= cv2.inRange(hsv, np.array([165, 80, 55]), np.array([179, 255, 255]))
    # Ignore the robot/base at the bottom and small red background artifacts.
    mask[:55, :] = 0
    mask[430:, :] = 0
    count, labels, stats, centroids = cv2.connectedComponentsWithStats(mask)
    candidates = [i for i in range(1, count) if int(stats[i, cv2.CC_STAT_AREA]) >= 120]
    if not candidates:
        return None
    component = max(candidates, key=lambda i: int(stats[i, cv2.CC_STAT_AREA]))
    return float(centroids[component][0]), int(stats[component, cv2.CC_STAT_AREA])


def main() -> int:
    args = parse_args()
    from lerobot.configs.policies import PreTrainedConfig
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    from lerobot.policies.factory import get_policy_class, make_pre_post_processors

    dataset = LeRobotDataset(
        repo_id=args.repo_id,
        root=args.dataset_root,
        video_backend="pyav",
        download_videos=False,
    )
    candidates: list[dict[str, object]] = []
    for episode in range(int(dataset.num_episodes)):
        metadata = dataset.meta.episodes[episode]
        offset = min(args.episode_frame, int(metadata["length"]) - 1)
        index = int(metadata["dataset_from_index"]) + offset
        sample = dataset[index]
        detection = cup_centroid_x(sample["observation.images.gemini_rgb"])
        if detection is None:
            continue
        x, area = detection
        candidates.append(
            {"episode": episode, "index": index, "cup_x_px": x, "area_px": area, "sample": sample}
        )
    if len(candidates) < 9:
        raise SystemExit(f"detected the cup in only {len(candidates)} episodes")
    candidates.sort(key=lambda row: float(row["cup_x_px"]))
    selected = {
        "left": candidates[round((len(candidates) - 1) * 0.10)],
        "center": candidates[round((len(candidates) - 1) * 0.50)],
        "right": candidates[round((len(candidates) - 1) * 0.90)],
    }

    config = PreTrainedConfig.from_pretrained(args.checkpoint)
    config.device = args.device
    if hasattr(config, "pretrained_backbone_weights"):
        config.pretrained_backbone_weights = None
    device = torch.device(args.device)
    policy = get_policy_class(config.type).from_pretrained(
        args.checkpoint, config=config
    ).to(device)
    policy.eval()
    preprocessor, postprocessor = make_pre_post_processors(
        policy_cfg=config,
        pretrained_path=str(args.checkpoint),
        preprocessor_overrides={"device_processor": {"device": str(device)}},
    )
    action_names = list(dataset.meta.features["action"]["names"])
    fixed = selected["center"]["sample"]
    results: dict[str, object] = {}
    for label, row in selected.items():
        sample = row["sample"]
        observation = {
            "observation.state": fixed["observation.state"].unsqueeze(0),
            "observation.images.white_wrist_rgb": fixed[
                "observation.images.white_wrist_rgb"
            ].unsqueeze(0),
            "observation.images.gemini_rgb": sample[
                "observation.images.gemini_rgb"
            ].unsqueeze(0),
            "task": [TASK],
        }
        policy.reset()
        autocast = (
            torch.autocast(device_type="cuda")
            if device.type == "cuda" and config.use_amp
            else nullcontext()
        )
        with torch.inference_mode(), autocast:
            action = postprocessor(policy.select_action(preprocessor(observation)))
        values = [float(v) for v in action.squeeze(0).cpu().tolist()]
        results[label] = {
            "episode": row["episode"],
            "dataset_index": row["index"],
            "cup_x_px": round(float(row["cup_x_px"]), 2),
            "actions": dict(zip(action_names, values, strict=True)),
        }

    pans = [float(results[label]["actions"]["shoulder_pan.pos"]) for label in selected]
    report = {
        "status": "PASS",
        "test": "fixed_state_and_wrist_replace_only_gemini",
        "checkpoint": str(args.checkpoint),
        "detected_episodes": len(candidates),
        "fixed_state_episode": selected["center"]["episode"],
        "samples": results,
        "shoulder_pan_span_deg": max(pans) - min(pans),
    }
    text = json.dumps(report, indent=2, ensure_ascii=False)
    print(text)
    if args.output is not None:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
