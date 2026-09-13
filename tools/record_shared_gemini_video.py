#!/usr/bin/env python3
"""Record a broker-published shared RGB stream without opening its camera."""

from __future__ import annotations

import argparse
import json
import math
import os
import signal
import time
from pathlib import Path

import cv2
import numpy as np

from forestbridge_shared_rgb import SharedRGBError, SharedRGBReader


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--shared-dir",
        type=Path,
        default=Path("/dev/shm/forestbridge-gemini"),
    )
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--stream-name", default="gemini_rgb")
    parser.add_argument("--ready-file", type=Path)
    parser.add_argument("--fps", type=float, default=10.0)
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--max-frame-age-s", type=float, default=1.0)
    parser.add_argument("--max-duration-s", type=float, default=1800.0)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if args.output.suffix.lower() != ".mp4":
        raise SystemExit("--output must end in .mp4")
    numeric = (args.fps, args.max_frame_age_s, args.max_duration_s)
    if not all(math.isfinite(value) and value > 0 for value in numeric):
        raise SystemExit("rates and durations must be finite and positive")
    if args.width <= 0 or args.height <= 0:
        raise SystemExit("video dimensions must be positive")

    reader = SharedRGBReader(
        args.shared_dir,
        expected_width=args.width,
        expected_height=args.height,
    )
    try:
        first = reader.latest_jpeg(args.max_frame_age_s)
    except SharedRGBError as exc:
        raise SystemExit(
            f"{args.stream_name} shared frame is unavailable: {exc}"
        ) from exc

    first_bgr = cv2.imdecode(
        np.frombuffer(first.jpeg, dtype=np.uint8), cv2.IMREAD_COLOR
    )
    if first_bgr is None or first_bgr.shape[:2] != (args.height, args.width):
        raise SystemExit(
            f"initial {args.stream_name} shared JPEG cannot be decoded"
        )

    args.output.parent.mkdir(parents=True, exist_ok=True)
    partial = args.output.with_name(f".{args.output.stem}.partial.mp4")
    metadata_path = args.output.with_suffix(".json")
    writer = cv2.VideoWriter(
        str(partial),
        cv2.VideoWriter_fourcc(*"mp4v"),
        args.fps,
        (args.width, args.height),
    )
    if not writer.isOpened():
        raise SystemExit(f"cannot open MP4 writer: {partial}")

    stop = False

    def request_stop(_signum: int, _frame: object) -> None:
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    started_wall = time.time()
    started_mono = time.monotonic()
    deadline = started_mono + args.max_duration_s
    period = 1.0 / args.fps
    next_frame_at = started_mono
    frames = 0
    latest_bgr = first_bgr
    last_sequence = first.sequence
    read_errors = 0

    if args.ready_file is not None:
        args.ready_file.parent.mkdir(parents=True, exist_ok=True)
        args.ready_file.write_text(
            json.dumps(
                {"pid": os.getpid(), "output": str(args.output), "fps": args.fps}
            ),
            encoding="utf-8",
        )
    print(
        "SHARED_RGB_VIDEO_READY "
        + json.dumps(
            {
                "stream_name": args.stream_name,
                "output": str(args.output),
                "fps": args.fps,
            }
        ),
        flush=True,
    )

    status = "complete"
    try:
        while not stop and time.monotonic() < deadline:
            now = time.monotonic()
            if now < next_frame_at:
                time.sleep(min(next_frame_at - now, 0.02))
                continue
            try:
                shared = reader.latest_jpeg(args.max_frame_age_s)
                decoded = cv2.imdecode(
                    np.frombuffer(shared.jpeg, dtype=np.uint8), cv2.IMREAD_COLOR
                )
                if decoded is not None and decoded.shape[:2] == (
                    args.height,
                    args.width,
                ):
                    latest_bgr = decoded
                    last_sequence = shared.sequence
                else:
                    read_errors += 1
            except SharedRGBError:
                read_errors += 1
            writer.write(latest_bgr)
            frames += 1
            next_frame_at += period
            if next_frame_at < time.monotonic() - period:
                next_frame_at = time.monotonic()
        if time.monotonic() >= deadline and not stop:
            status = "maximum_duration_reached"
    except BaseException:
        status = "interrupted_with_error"
        raise
    finally:
        writer.release()
        if frames > 0 and partial.is_file():
            os.replace(partial, args.output)
        metadata = {
            "schema": "forestbridge/shared_rgb_task_video/v1",
            "stream_name": args.stream_name,
            "status": status,
            "output": str(args.output),
            "fps": args.fps,
            "width": args.width,
            "height": args.height,
            "frames": frames,
            "video_duration_s": frames / args.fps,
            "wall_duration_s": time.monotonic() - started_mono,
            "started_unix_s": started_wall,
            "last_shared_sequence": last_sequence,
            "shared_read_errors": read_errors,
        }
        metadata_path.write_text(
            json.dumps(metadata, indent=2, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
        if args.ready_file is not None:
            args.ready_file.unlink(missing_ok=True)

    print(
        "SHARED_RGB_VIDEO_COMPLETE "
        + json.dumps(
            {
                "stream_name": args.stream_name,
                "output": str(args.output),
                "frames": frames,
                "duration_s": frames / args.fps,
                "status": status,
            },
            ensure_ascii=False,
        ),
        flush=True,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
