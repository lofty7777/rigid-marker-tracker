#!/usr/bin/env python3
"""Interactive checkerboard intrinsic calibration for a USB RGB camera."""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import cv2
import numpy as np

from rigid_tracker.camera_io import FrameGrabber
from rigid_tracker.calibration_utils import calibrate, find_corners


def main() -> int:
    parser = argparse.ArgumentParser(description="Capture checkerboard views and save camera intrinsics JSON")
    source_group = parser.add_mutually_exclusive_group()
    source_group.add_argument("--camera", type=int, default=None)
    source_group.add_argument("--url", default=None, help="HTTP/RTSP phone camera stream")
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--fps", type=float, default=30.0)
    parser.add_argument("--inner-cols", type=int, default=9)
    parser.add_argument("--inner-rows", type=int, default=6)
    parser.add_argument("--square-mm", type=float, default=25.0)
    parser.add_argument("--min-frames", type=int, default=15)
    parser.add_argument("--output", default="generated/camera_calibration.json")
    args = parser.parse_args()

    objp = np.zeros((args.inner_cols * args.inner_rows, 3), dtype=np.float32)
    objp[:, :2] = np.mgrid[0 : args.inner_cols, 0 : args.inner_rows].T.reshape(-1, 2) * (args.square_mm / 1000.0)
    object_points: list[np.ndarray] = []
    image_points: list[np.ndarray] = []
    last_capture = 0.0
    last_frame = -1
    shown_found = False

    camera_source: int | str = args.url if args.url is not None else (args.camera if args.camera is not None else 0)
    with FrameGrabber(camera_source, args.width, args.height, args.fps) as grabber:
        print(f"Camera {grabber.width}x{grabber.height} @ {grabber.actual_fps:.1f} fps")
        print("SPACE capture when green | C calibrate/save | R reset | Q quit")
        try:
            while True:
                packet = grabber.get_latest(last_frame)
                if grabber.reader_error:
                    raise RuntimeError(grabber.reader_error)
                if packet is None:
                    continue
                last_frame = packet.frame_id
                gray = cv2.cvtColor(packet.frame, cv2.COLOR_BGR2GRAY)
                found, corners = find_corners(gray, args.inner_cols, args.inner_rows)
                shown_found = found
                shown = packet.frame.copy()
                if found and corners is not None:
                    cv2.drawChessboardCorners(shown, (args.inner_cols, args.inner_rows), corners, found)
                color = (40, 210, 40) if found else (40, 40, 230)
                cv2.rectangle(shown, (0, 0), (shown.shape[1], 42), color, -1)
                cv2.putText(
                    shown,
                    f"Chessboard {'FOUND' if found else 'NOT FOUND'} | captured {len(object_points)}/{args.min_frames} | SPACE  C  R  Q",
                    (12, 28),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.7,
                    (255, 255, 255),
                    2,
                    cv2.LINE_AA,
                )
                cv2.imshow("Camera intrinsic calibration", shown)
                key = cv2.waitKey(1) & 0xFF
                if key in (ord("q"), 27):
                    break
                if key == ord("r"):
                    object_points.clear()
                    image_points.clear()
                if key == ord(" ") and found and corners is not None and time.perf_counter() - last_capture > 0.35:
                    object_points.append(objp.copy())
                    image_points.append(corners.astype(np.float32).reshape(-1, 1, 2))
                    last_capture = time.perf_counter()
                    print(f"Captured {len(object_points)} frames")
                if key == ord("c"):
                    if len(object_points) < args.min_frames:
                        print(f"Need at least {args.min_frames} captures; currently {len(object_points)}")
                        continue
                    matrix, distortion, rms = calibrate(object_points, image_points, (grabber.width, grabber.height))
                    output = Path(args.output)
                    output.parent.mkdir(parents=True, exist_ok=True)
                    record = {
                        "camera_matrix": matrix.tolist(),
                        "distortion_coefficients": distortion.reshape(-1).tolist(),
                        "image_size": [grabber.width, grabber.height],
                        "rms_error_px": rms,
                        "frames_used": len(object_points),
                        "pattern_inner_corners": [args.inner_cols, args.inner_rows],
                        "square_size_m": args.square_mm / 1000.0,
                    }
                    with output.open("w", encoding="utf-8") as stream:
                        json.dump(record, stream, indent=2)
                    print(f"Saved {output}; RMS={rms:.4f}px from {len(object_points)} frames")
                    source_option = f"--url {args.url}" if args.url is not None else f"--camera {camera_source}"
                    print(f"Run: python run_tracker.py {source_option} --calibration {output}")
                    break
        finally:
            cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
