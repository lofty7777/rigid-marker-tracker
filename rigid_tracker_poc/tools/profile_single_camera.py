"""Profile the production single-camera pipeline without changing its solver.

Real MJPEG/USB frames are processed by the same MarkerDetector,
MultiTargetPoseTracker/filter, HUD and CSV classes used by the web workbench.
The optional refinement ablation replays saved real frames with the same
OpenCV detector parameters except CORNER_REFINE_NONE; it is an ablation
estimate, not a second production tracker.
"""

from __future__ import annotations

import argparse
import csv
import ctypes
import json
import os
import platform
import statistics
import sys
import time
from collections import defaultdict
from datetime import datetime, timezone
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from rigid_tracker.camera_io import CameraCalibration, FrameGrabber
from rigid_tracker.filtering import FilterSettings
from rigid_tracker.geometry import rotation_angle_deg
from rigid_tracker.logging_io import CsvPoseLogger
from rigid_tracker.markers import MarkerDetector
from rigid_tracker.multi_target import MultiTargetPoseTracker
from rigid_tracker.profiling import begin_frame, end_frame, measure
from rigid_tracker.targets import load_target
from rigid_tracker.visualization import draw_result


def _stats(values: list[float]) -> dict[str, float | int | None]:
    clean = [float(value) for value in values if value is not None and np.isfinite(value)]
    if not clean:
        return {"n": 0, "mean": None, "p50": None, "p95": None, "max": None}
    return {
        "n": len(clean), "mean": float(statistics.fmean(clean)),
        "p50": float(np.percentile(clean, 50)), "p95": float(np.percentile(clean, 95)),
        "max": float(max(clean)),
    }


class _CpuSampler:
    """Cumulative process CPU seconds and machine busy/total time on Windows."""

    def __init__(self) -> None:
        self.windows = os.name == "nt"
        if self.windows:
            class FILETIME(ctypes.Structure):
                _fields_ = [("low", ctypes.c_uint32), ("high", ctypes.c_uint32)]

            self.FILETIME = FILETIME
            self.process = ctypes.windll.kernel32.GetCurrentProcess
            self.get_process = ctypes.windll.kernel32.GetProcessTimes
            self.get_system = ctypes.windll.kernel32.GetSystemTimes
            self.process.restype = ctypes.c_void_p
            from ctypes import wintypes
            time_pointer = ctypes.POINTER(FILETIME)
            self.get_process.argtypes = [ctypes.c_void_p, time_pointer, time_pointer, time_pointer, time_pointer]
            self.get_process.restype = wintypes.BOOL
            self.get_system.argtypes = [time_pointer, time_pointer, time_pointer]
            self.get_system.restype = wintypes.BOOL

    @staticmethod
    def _integer(filetime: object) -> int:
        return (int(filetime.high) << 32) | int(filetime.low)

    def sample(self) -> tuple[float, float, float] | None:
        if not self.windows:
            return None
        creation, exit_time, kernel, user = (self.FILETIME() for _ in range(4))
        if not self.get_process(self.process(), ctypes.byref(creation), ctypes.byref(exit_time), ctypes.byref(kernel), ctypes.byref(user)):
            return None
        idle, system_kernel, system_user = (self.FILETIME() for _ in range(3))
        if not self.get_system(ctypes.byref(idle), ctypes.byref(system_kernel), ctypes.byref(system_user)):
            return None
        process_s = (self._integer(kernel) + self._integer(user)) / 10_000_000.0
        idle_s = self._integer(idle) / 10_000_000.0
        total_s = (self._integer(system_kernel) + self._integer(system_user)) / 10_000_000.0
        return process_s, idle_s, total_s


def _cpu_delta(before: tuple[float, float, float] | None, after: tuple[float, float, float] | None, wall_s: float) -> tuple[float | None, float | None, float]:
    if before is None or after is None or wall_s <= 0.0:
        return None, None, max(0.0, time.process_time() if before is None else 0.0)
    process_s = max(0.0, after[0] - before[0])
    total_s = after[2] - before[2]
    idle_s = after[1] - before[1]
    process_percent = process_s / wall_s * 100.0
    system_percent = None if total_s <= 0.0 else max(0.0, min(100.0, (total_s - idle_s) / total_s * 100.0))
    return process_percent, system_percent, process_s


def _refinement_ablation(detector: MarkerDetector, frames: list[np.ndarray], repetitions: int) -> dict[str, object] | None:
    if not frames or not hasattr(detector.detector, "getDetectorParameters"):
        return None
    configured_parameters = detector.detector.getDetectorParameters()
    raw_parameters = detector.detector.getDetectorParameters()
    raw_parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_NONE
    raw_detector = cv2.aruco.ArucoDetector(detector.dictionary, raw_parameters)
    configured_detector = cv2.aruco.ArucoDetector(detector.dictionary, configured_parameters)
    raw_ms: list[float] = []
    configured_ms: list[float] = []
    raw_marker_counts: list[int] = []
    configured_marker_counts: list[int] = []
    # One untimed warmup on the first frame.
    configured_detector.detectMarkers(frames[0]); raw_detector.detectMarkers(frames[0])
    for repetition in range(max(1, repetitions)):
        for index, frame in enumerate(frames):
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            order = ((raw_detector, raw_ms, raw_marker_counts), (configured_detector, configured_ms, configured_marker_counts))
            if (index + repetition) % 2:
                order = tuple(reversed(order))
            for active_detector, timings, counts in order:
                started = time.perf_counter()
                _, ids, _ = active_detector.detectMarkers(gray)
                timings.append((time.perf_counter() - started) * 1000.0)
                counts.append(0 if ids is None else int(len(ids)))
    increments = [configured - raw for configured, raw in zip(configured_ms, raw_ms)]
    return {
        "method": "Paired replay of real recorded frames; same parameters except cornerRefinementMethod. Increment is an ablation estimate, not an isolated OpenCV internal stage.",
        "frames": len(frames), "repetitions": repetitions,
        "raw_detection_ms": _stats(raw_ms), "configured_detection_ms": _stats(configured_ms),
        "refinement_increment_ms": _stats(increments),
        "raw_markers_per_frame_mean": float(statistics.fmean(raw_marker_counts)),
        "configured_markers_per_frame_mean": float(statistics.fmean(configured_marker_counts)),
        "frames_with_different_marker_count": int(sum(a != b for a, b in zip(raw_marker_counts, configured_marker_counts))),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", required=True, help="http://PHONE_IP:8080/video or numeric USB camera index")
    parser.add_argument("--target", default=str(ROOT / "configs/demo_target.json"))
    parser.add_argument("--calibration", default=None)
    parser.add_argument("--seconds", type=float, default=30.0, help="measurement duration after warmup")
    parser.add_argument("--warmup", type=float, default=3.0)
    parser.add_argument("--filter", action="store_true", help="run with the existing LERP/SLERP filter (default raw)")
    parser.add_argument("--require-marker", action="store_true", help="do not start measurement until a valid pose is seen")
    parser.add_argument("--wait-marker-seconds", type=float, default=90.0)
    parser.add_argument("--name", required=True)
    parser.add_argument("--output-dir", default=str(ROOT / "audit/runs"))
    parser.add_argument("--ablation-frames", type=int, default=24)
    parser.add_argument("--ablation-repeats", type=int, default=3)
    parser.add_argument("--no-hud", action="store_true")
    parser.add_argument("--no-csv", action="store_true")
    args = parser.parse_args()
    source: int | str = int(args.url) if args.url.isdigit() else args.url
    target = load_target(args.target)
    output_dir = Path(args.output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    frames_path = output_dir / f"{args.name}_frames.csv"
    summary_path = output_dir / f"{args.name}_summary.json"
    metadata_path = output_dir / f"{args.name}_metadata.json"

    # Estimate the cost of the timing calls themselves. This is reported in
    # metadata so microsecond-scale stage values can be interpreted honestly.
    begin_frame(0)
    empty_started = time.perf_counter_ns()
    for _ in range(20000):
        with measure("clock_probe"):
            pass
    clock_probe_ns = (time.perf_counter_ns() - empty_started) / 20000.0
    end_frame()

    cpu = _CpuSampler()
    rows: list[dict[str, object]] = []
    profiles: list[object] = []
    ablation_frames: list[np.ndarray] = []
    measurement_started_s: float | None = None
    measurement_started_ns: int | None = None
    measurement_cpu_before = None
    logger: CsvPoseLogger | None = None
    csv_path = output_dir / f"{args.name}_poses.csv"
    processed_for_fps = 0
    smoothed_fps = 0.0
    last_processing_start_s: float | None = None
    dropped_between_processed = 0
    previous_processed_id: int | None = None
    valid_seen_during_warmup = False
    started = time.perf_counter()
    calibration: CameraCalibration | None = None
    calibration_summary: dict[str, object] = {}
    detector: MarkerDetector | None = None
    tracker: MultiTargetPoseTracker | None = None
    grabber: FrameGrabber | None = None
    last_frame_id = -1

    try:
        with FrameGrabber(source) as grabber:
            h, w = grabber.height, grabber.width
            if args.calibration:
                calibration = CameraCalibration.load(args.calibration, expected_size=(w, h))
            else:
                calibration = CameraCalibration.approximate(w, h)
            calibration_summary = {"source": calibration.source, "calibrated": calibration.calibrated, "rms_px": calibration.rms_error_px, "image_size": [w, h]}
            detector = MarkerDetector(target.dictionary_name)
            settings = FilterSettings(enabled=bool(args.filter))
            tracker = MultiTargetPoseTracker({"A": target}, calibration.camera_matrix, calibration.distortion_coefficients, settings)
            while True:
                now = time.perf_counter()
                if measurement_started_s is None:
                    warm = now - started >= args.warmup
                    marker_ready = valid_seen_during_warmup or not args.require_marker
                    if warm and marker_ready:
                        measurement_started_s = now
                        measurement_started_ns = time.perf_counter_ns()
                        measurement_cpu_before = cpu.sample()
                        if not args.no_csv:
                            logger = CsvPoseLogger(csv_path); logger.open()
                    elif args.require_marker and now - started >= args.warmup + args.wait_marker_seconds:
                        raise RuntimeError(f"no valid pose within {args.warmup + args.wait_marker_seconds:.0f}s; no real PnP timing was recorded")
                elif now - measurement_started_s >= args.seconds:
                    break

                acquire_started_s = time.perf_counter()
                packet = grabber.get_latest(last_frame_id, timeout_s=0.25)
                acquire_ms = (time.perf_counter() - acquire_started_s) * 1000.0
                if grabber.reader_error:
                    raise RuntimeError(grabber.reader_error)
                if packet is None:
                    continue
                last_frame_id = packet.frame_id
                processing_started_s = time.perf_counter()
                processing_started_ns = time.perf_counter_ns()
                cpu_before = cpu.sample()
                frame_age_ms = (processing_started_s - packet.timestamp_s) * 1000.0
                profile = begin_frame(packet.frame_id, processing_started_ns)
                try:
                    assert detector is not None and tracker is not None and calibration is not None
                    with measure("detect.total"):
                        detection_frame = detector.detect(packet.frame, target.marker_ids)
                    with measure("pnp.total"):
                        results = tracker.estimate(["A"], detection_frame.detections, packet.timestamp_s)
                    result = results["A"]
                    processed_for_fps += 1
                    if last_processing_start_s is not None:
                        smoothed_fps = 1.0 / max(processing_started_s - last_processing_start_s, 1e-6)
                    last_processing_start_s = processing_started_s
                    display = None
                    if not args.no_hud:
                        with measure("hud.draw"):
                            display = draw_result(packet.frame, detection_frame, result, calibration, target.name, len(target.markers), smoothed_fps, bool(args.filter))
                        with measure("web.preview_jpeg_encode"):
                            cv2.imencode(".jpg", display, [cv2.IMWRITE_JPEG_QUALITY, 82])
                    if logger is not None:
                        with measure("csv.write"):
                            logger.write(result, bool(args.filter))
                finally:
                    finished_profile = end_frame()
                processing_finished_s = time.perf_counter()
                cpu_after = cpu.sample()
                process_percent, system_percent, process_cpu_s = _cpu_delta(cpu_before, cpu_after, processing_finished_s - processing_started_s)

                valid_now = bool(result.valid)
                if measurement_started_s is None:
                    valid_seen_during_warmup = valid_seen_during_warmup or valid_now
                    continue
                assert finished_profile is not None and measurement_started_ns is not None
                if previous_processed_id is not None and packet.frame_id > previous_processed_id + 1:
                    dropped_between_processed += packet.frame_id - previous_processed_id - 1
                previous_processed_id = packet.frame_id
                if args.ablation_frames > 0 and valid_now and len(ablation_frames) < args.ablation_frames:
                    ablation_frames.append(packet.frame.copy())
                row: dict[str, object] = {
                    "frame_id": packet.frame_id,
                    "start_offset_s": (processing_started_ns - measurement_started_ns) / 1e9,
                    "packet_timestamp_s": packet.timestamp_s,
                    "frame_age_ms": frame_age_ms,
                    "acquire_wait_ms": acquire_ms,
                    "processing_total_ms": (finished_profile.ended_ns - finished_profile.started_ns) / 1e6 if finished_profile.ended_ns else None,
                    "processed_interval_ms": None if last_processing_start_s is None else None,
                    "arrival_interval_ms": packet.arrival_interval_s * 1000.0,
                    "source_read_ms": packet.source_read_s * 1000.0,
                    "jpeg_decode_ms": packet.jpeg_decode_s * 1000.0,
                    "process_cpu_percent_one_core": process_percent,
                    "system_cpu_percent": system_percent,
                    "process_cpu_ms": process_cpu_s * 1000.0,
                    "valid": int(valid_now), "visible_ids": " ".join(map(str, result.visible_marker_ids)),
                    "reason": result.reason,
                    "candidate_count": result.raw.candidate_count if result.raw else "",
                    "rmse_px": result.raw.reprojection_rmse_px if result.raw else "",
                }
                for stage_name, duration_ns in finished_profile.stages_ns.items():
                    row[f"stage.{stage_name}_ms"] = duration_ns / 1e6
                rows.append(row); profiles.append(finished_profile)

            measurement_finished_s = time.perf_counter()
            measurement_cpu_after = cpu.sample()
            if logger is not None:
                logger.close(); logger = None
            if measurement_started_s is None or measurement_started_ns is None or not rows:
                raise RuntimeError("measurement produced no frames")
            measurement_wall_s = measurement_finished_s - measurement_started_s
            overall_process_percent, overall_system_percent, overall_process_cpu_s = _cpu_delta(measurement_cpu_before, measurement_cpu_after, measurement_wall_s)

            # Inter-process start interval must be computed after rows exist.
            previous_offset = None
            for row in rows:
                offset = float(row["start_offset_s"])
                row["processed_interval_ms"] = None if previous_offset is None else (offset - previous_offset) * 1000.0
                previous_offset = offset
            stage_names = sorted({name for profile in profiles for name in profile.stages_ns})
            fieldnames = list(rows[0].keys())
            for stage_name in stage_names:
                key = f"stage.{stage_name}_ms"
                if key not in fieldnames:
                    fieldnames.append(key)
            with frames_path.open("w", newline="", encoding="utf-8") as stream:
                writer = csv.DictWriter(stream, fieldnames=fieldnames); writer.writeheader(); writer.writerows(rows)

            stage_summary: dict[str, object] = {}
            for stage_name in stage_names:
                values = [profile.stages_ns[stage_name] / 1e6 for profile in profiles if stage_name in profile.stages_ns]
                calls = [profile.calls.get(stage_name, 0) for profile in profiles if stage_name in profile.calls]
                stats = _stats(values)
                stats.update({"frames_with_stage": len(values), "frames_total": len(profiles), "calls_total": int(sum(calls)), "calls_per_active_frame_mean": float(statistics.fmean(calls)) if calls else 0.0, "mean_ms_per_call": float(sum(values) / sum(calls)) if sum(calls) else None})
                stage_summary[stage_name] = stats

            valid_rows = [row for row in rows if row["valid"]]
            first, last = rows[0], rows[-1]
            frame_span_s = float(last["packet_timestamp_s"]) - float(first["packet_timestamp_s"])
            source_fps = None if len(rows) < 2 or frame_span_s <= 0.0 else (int(last["frame_id"]) - int(first["frame_id"])) / frame_span_s
            summary = {
                "name": args.name,
                "measurement_wall_s": measurement_wall_s,
                "processed_frames": len(rows), "valid_frames": len(valid_rows), "valid_percent": len(valid_rows) / len(rows) * 100.0,
                "processed_fps": len(rows) / measurement_wall_s, "source_arrival_fps": source_fps,
                "decoded_frames_skipped_between_processed": dropped_between_processed,
                "camera": {
                    "source_read_ms_per_decoded_frame": _stats([float(row["source_read_ms"]) for row in rows]),
                    "jpeg_decode_ms": _stats([float(row["jpeg_decode_ms"]) for row in rows]),
                    "arrival_interval_ms": _stats([float(row["arrival_interval_ms"]) for row in rows if row["arrival_interval_ms"] is not None]),
                    "acquire_wait_ms": _stats([float(row["acquire_wait_ms"]) for row in rows]),
                    "frame_age_at_processing_ms": _stats([float(row["frame_age_ms"]) for row in rows]),
                },
                "processing": {
                    "total_ms": _stats([float(row["processing_total_ms"]) for row in rows]),
                    "processed_start_interval_ms": _stats([float(row["processed_interval_ms"]) for row in rows if row["processed_interval_ms"] is not None]),
                },
                "cpu": {
                    "process_percent_of_one_core_overall": overall_process_percent,
                    "process_percent_of_one_core_per_frame": _stats([float(row["process_cpu_percent_one_core"]) for row in rows if row["process_cpu_percent_one_core"] is not None]),
                    "system_busy_percent_overall": overall_system_percent,
                    "system_busy_percent_per_frame": _stats([float(row["system_cpu_percent"]) for row in rows if row["system_cpu_percent"] is not None]),
                    "process_cpu_seconds_overall": overall_process_cpu_s, "logical_cpu_count": os.cpu_count(),
                },
                "stages": stage_summary,
                "notes": [
                    "All durations are monotonic wall-clock milliseconds in this Python process.",
                    "source_read is HTTP read/blocking time in the background reader; JPEG decode also runs in that reader and is not added to processing_total.",
                    "frame_age is measured from PC-side JPEG decode completion to processing start. Exposure, phone encoding and network transit time are unavailable, so this is not sensor-to-output or glass-to-glass latency.",
                    "detect.aruco_including_refinement is one OpenCV ArucoDetector call. Internal raw detection and subpixel refinement cannot be separated without changing that call; see refinement_ablation for real-frame paired replay.",
                    "reprojection RMSE is image-plane fit error, not true 3D position error.",
                ],
            }
            if not args.no_hud or True:
                ablation = _refinement_ablation(detector, ablation_frames, args.ablation_repeats)
                summary["refinement_ablation"] = ablation
            summary["clock_probe_ms_per_measurement"] = clock_probe_ns / 1e6
            summary_path.write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
            metadata = {
                "generated_utc": datetime.now(timezone.utc).isoformat(),
                "argv": sys.argv, "source": str(source), "filter_enabled": bool(args.filter),
                "seconds_requested": args.seconds, "warmup_seconds": args.warmup,
                "require_marker": args.require_marker, "hud_enabled": not args.no_hud, "csv_enabled": not args.no_csv,
                "calibration": calibration_summary,
                "target": {"name": target.name, "ids": list(target.marker_ids), "marker_size_m": target.marker_size_m, "min_visible_markers": target.min_visible_markers, "max_reproj_error_px": target.max_reproj_error_px},
                "filter_settings": {"position_alpha": 0.35, "rotation_alpha": 0.25, "reset_gap_s": 0.5},
                "python": sys.version, "platform": platform.platform(), "opencv": cv2.__version__, "numpy": np.__version__,
                "files": {"frames_csv": str(frames_path), "summary_json": str(summary_path), "poses_csv": None if args.no_csv else str(csv_path)},
            }
            metadata_path.write_text(json.dumps(metadata, ensure_ascii=False, indent=2), encoding="utf-8")
            print(json.dumps({"frames": len(rows), "valid": len(valid_rows), "processed_fps": summary["processed_fps"], "source_fps": source_fps, "summary": str(summary_path), "frames_csv": str(frames_path)}, ensure_ascii=False))
            return 0
    except Exception as error:
        if logger is not None:
            logger.close()
        print(f"PROFILE_ERROR: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
