#!/usr/bin/env python3
"""Publish one OpenCV camera into the atomic shared-RGB transport."""

from __future__ import annotations

import argparse
import json
import math
import signal
import time
from pathlib import Path

import cv2

from forestbridge_shared_rgb import SharedRGBWriter


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", required=True)
    parser.add_argument("--shared-dir", type=Path, required=True)
    parser.add_argument("--ready-file", type=Path, required=True)
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--camera-fps", type=float, default=30.0)
    parser.add_argument("--shared-max-hz", type=float, default=10.0)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if args.width <= 0 or args.height <= 0:
        raise SystemExit("camera dimensions must be positive")
    if not all(
        math.isfinite(value) and value > 0
        for value in (args.camera_fps, args.shared_max_hz)
    ):
        raise SystemExit("camera rates must be finite and positive")

    args.shared_dir.mkdir(parents=True, exist_ok=True)
    args.ready_file.unlink(missing_ok=True)
    capture = cv2.VideoCapture(args.device, cv2.CAP_V4L2)
    capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    capture.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    capture.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    capture.set(cv2.CAP_PROP_FPS, args.camera_fps)
    if not capture.isOpened():
        capture.release()
        raise SystemExit(f"cannot open RGB camera: {args.device}")
    actual = (
        int(round(capture.get(cv2.CAP_PROP_FRAME_WIDTH))),
        int(round(capture.get(cv2.CAP_PROP_FRAME_HEIGHT))),
    )
    if actual != (args.width, args.height):
        capture.release()
        raise SystemExit(
            f"RGB camera returned {actual[0]}x{actual[1]}, expected "
            f"{args.width}x{args.height}"
        )

    shared = SharedRGBWriter(args.shared_dir, max_hz=args.shared_max_hz)
    stop = False

    def request_stop(_signum: int, _frame: object) -> None:
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    frames = 0
    published = 0
    try:
        while not stop:
            ok, bgr = capture.read()
            captured = time.monotonic()
            if not ok or bgr is None:
                raise RuntimeError("RGB camera read failed")
            rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
            frames += 1
            if shared.offer(rgb, monotonic_s=captured):
                published += 1
                if published == 1:
                    args.ready_file.write_text(
                        json.dumps(
                            {
                                "device": args.device,
                                "shared_dir": str(args.shared_dir),
                                "width": args.width,
                                "height": args.height,
                            }
                        ),
                        encoding="utf-8",
                    )
                    print(
                        "SHARED_RGB_CAMERA_READY "
                        + json.dumps(
                            {
                                "device": args.device,
                                "shared_dir": str(args.shared_dir),
                            }
                        ),
                        flush=True,
                    )
    finally:
        capture.release()
        args.ready_file.unlink(missing_ok=True)
    print(
        "SHARED_RGB_CAMERA_COMPLETE "
        + json.dumps({"captured": frames, "published": published}),
        flush=True,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
