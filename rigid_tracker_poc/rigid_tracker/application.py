"""Numerical camera tracker loop independent from camera hardware in tests."""

from __future__ import annotations

import os
import time
from dataclasses import dataclass, replace
from pathlib import Path

import cv2
import numpy as np

from .camera_io import CameraCalibration, FrameGrabber, FramePacket
from .filtering import FilterSettings, PoseStabilizer
from .logging_io import CsvPoseLogger
from .markers import MarkerDetector
from .models import PoseResult
from .pose import RigidPoseEstimator, SolverSettings
from .profiling import measure
from .targets import TargetDefinition, load_target
from .visualization import draw_result


@dataclass
class RuntimeOptions:
    camera_source: int | str = 0
    width: int = 1280
    height: int = 720
    fps: float = 30.0
    fourcc: str = "MJPG"
    calibration_path: str | None = None
    record_csv: str | None = None
    filter_enabled: bool = True
    position_alpha: float = 0.35
    rotation_alpha: float = 0.25
    display: bool = True
    max_seconds: float | None = None
    snapshot_dir: str = "generated/snapshots"
    window_name: str = "Rigid Marker Tracker - Phase 1"


class TrackingApplication:
    def __init__(self, target: TargetDefinition, options: RuntimeOptions) -> None:
        self.target = target
        self.options = options
        self.detector = MarkerDetector(target.dictionary_name)
        self.filter_settings = FilterSettings(
            enabled=options.filter_enabled,
            position_alpha=options.position_alpha,
            rotation_alpha=options.rotation_alpha,
        )
        self.stabilizer = PoseStabilizer(self.filter_settings)
        self.last_processed_frame_id = -1
        self._last_tick_time = time.perf_counter()
        self._smoothed_fps = 0.0

    def process_packet(
        self,
        packet: FramePacket,
        calibration: CameraCalibration,
        estimator: RigidPoseEstimator,
        filter_enabled: bool,
    ) -> tuple[PoseResult, object]:
        with measure("detect.total"):
            detection_frame = self.detector.detect(packet.frame, self.target.marker_ids)
        with measure("pnp.total"):
            result = estimator.estimate(detection_frame.detections, packet.timestamp_s)
        if result.valid and result.raw is not None:
            if filter_enabled:
                result.filtered = self.stabilizer.update(result.raw, packet.timestamp_s)
            else:
                result.filtered = result.raw
                self.stabilizer.reset()
        elif not result.valid:
            # Do not update the filter with invented measurements. Its gap check
            # resets automatically if tracking returns after a long interruption.
            result.filtered = None
        return result, detection_frame

    def _update_fps(self) -> float:
        now = time.perf_counter()
        delta = max(now - self._last_tick_time, 1e-6)
        self._last_tick_time = now
        instantaneous = 1.0 / delta
        self._smoothed_fps = instantaneous if self._smoothed_fps == 0.0 else 0.9 * self._smoothed_fps + 0.1 * instantaneous
        return self._smoothed_fps

    def run(self) -> int:
        options = self.options
        started = time.perf_counter()
        calibrations: dict[tuple[int, int], CameraCalibration] = {}
        estimator: RigidPoseEstimator | None = None
        snapshot_index = 0
        processed = 0

        with FrameGrabber(options.camera_source, options.width, options.height, options.fps, options.fourcc) as grabber:
            source_description = f"URL {options.camera_source}" if grabber.is_network_stream else f"camera {options.camera_source}"
            print(f"Source {source_description}: {grabber.width}x{grabber.height} @ {grabber.actual_fps:.1f} fps (requested {options.width}x{options.height} @ {options.fps:.1f} for local cameras)")
            logger = CsvPoseLogger(options.record_csv) if options.record_csv else None
            if logger is not None:
                logger.open()
            try:
                while True:
                    if options.max_seconds is not None and time.perf_counter() - started >= options.max_seconds:
                        break
                    packet = grabber.get_latest(self.last_processed_frame_id)
                    if grabber.reader_error:
                        raise RuntimeError(grabber.reader_error)
                    if packet is None:
                        continue
                    self.last_processed_frame_id = packet.frame_id
                    h, w = packet.frame.shape[:2]
                    if (w, h) not in calibrations:
                        if options.calibration_path:
                            calibration = CameraCalibration.load(options.calibration_path, expected_size=(w, h))
                        else:
                            calibration = CameraCalibration.approximate(w, h)
                            print("WARNING: no --calibration supplied. XYZ is not metrically calibrated.")
                        calibrations[(w, h)] = calibration
                        estimator = RigidPoseEstimator(
                            self.target,
                            calibration.camera_matrix,
                            calibration.distortion_coefficients,
                            SolverSettings(),
                        )
                        print(
                            f"Calibration: {'CALIBRATED' if calibration.calibrated else 'UNCALIBRATED'} "
                            f"({calibration.source}; RMS={calibration.rms_error_px})"
                        )
                        print("Controls: Q/Esc quit, F toggle raw/filtered, S save snapshot")
                    calibration = calibrations[(w, h)]
                    assert estimator is not None
                    result, detection_frame = self.process_packet(
                        packet, calibration, estimator, options.filter_enabled
                    )
                    processed += 1
                    fps = self._update_fps()
                    if logger is not None:
                        with measure("csv.write"):
                            logger.write(result, options.filter_enabled)
                    if options.display:
                        with measure("hud.draw"):
                            display = draw_result(
                                packet.frame,
                                detection_frame,
                                result,
                                calibration,
                                self.target.name,
                                len(self.target.markers),
                                fps,
                                options.filter_enabled,
                            )
                        with measure("hud.present"):
                            cv2.imshow(options.window_name, display)
                            key = cv2.waitKey(1) & 0xFF
                        if key in (ord("q"), 27):
                            break
                        if key == ord("f"):
                            options.filter_enabled = not options.filter_enabled
                            self.stabilizer.reset()
                        if key == ord("s"):
                            snapshot_dir = Path(options.snapshot_dir)
                            snapshot_dir.mkdir(parents=True, exist_ok=True)
                            snapshot_index += 1
                            snapshot_path = snapshot_dir / f"snapshot_{time.strftime('%Y%m%d_%H%M%S')}_{snapshot_index:03d}.png"
                            cv2.imwrite(str(snapshot_path), display)
                            print(f"Snapshot: {snapshot_path}")
            except KeyboardInterrupt:
                pass
            finally:
                if logger is not None:
                    logger.close()
                if options.display:
                    cv2.destroyAllWindows()
        print(f"Processed {processed} frames" + (f", CSV: {options.record_csv}" if options.record_csv else ""))
        return 0


def run_from_cli(target_path: str, options: RuntimeOptions) -> int:
    target = load_target(target_path)
    print(f"Target '{target.name}': IDs {list(target.marker_ids)}, marker {target.marker_size_m * 1000:.2f} mm")
    return TrackingApplication(target, options).run()
