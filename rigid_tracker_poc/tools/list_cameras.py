#!/usr/bin/env python3
"""Probe local DirectShow indices, including installed virtual camera drivers."""

from __future__ import annotations

import argparse

import cv2
import numpy as np


def main() -> int:
    parser = argparse.ArgumentParser(description="List local OpenCV DirectShow camera indices")
    parser.add_argument("--max-index", type=int, default=9, help="highest DirectShow index to probe")
    args = parser.parse_args()
    found = 0
    for index in range(args.max_index + 1):
        cap = cv2.VideoCapture(index, cv2.CAP_DSHOW)
        if not cap.isOpened():
            cap.release()
            continue
        ok, frame = cap.read()
        width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        fps = float(cap.get(cv2.CAP_PROP_FPS))
        cap.release()
        if ok and frame is not None:
            mean, std = cv2.meanStdDev(frame)
            brightness, contrast = float(mean[0, 0]), float(std[0, 0])
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            lit_fraction = float(np.mean(gray > 10))
            if brightness < 1.0 and lit_fraction < 0.002:
                print(
                    f"index {index}: opened at {frame.shape[1]}x{frame.shape[0]}, but image is essentially black "
                    f"(mean={brightness:.2f}, lit pixels={lit_fraction * 100:.3f}%); check privacy shutter/driver/phone connection"
                )
            else:
                print(
                    f"index {index}: {frame.shape[1]}x{frame.shape[0]} usable image; "
                    f"reported {width}x{height} @ {fps:.1f} fps; mean={brightness:.1f}, contrast={contrast:.1f}"
                )
                found += 1
        else:
            print(f"index {index}: opened but frame read failed")
    if found == 0:
        print("No DirectShow source produced a usable non-black image.")
    return 0 if found else 1


if __name__ == "__main__":
    raise SystemExit(main())
