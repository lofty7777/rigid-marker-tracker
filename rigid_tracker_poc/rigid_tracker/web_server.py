"""Local browser control surface for preview, calibration and tracking.

Only Python's standard HTTP server is used. The browser receives annotated JPEG
frames through an MJPEG endpoint and controls the existing vision modules through
small JSON endpoints.
"""

from __future__ import annotations

import json
import mimetypes
import os
import re
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any
from urllib.parse import unquote, urlparse

import cv2
import numpy as np

from .camera_io import CameraCalibration, FrameGrabber, FramePacket
from .camera_discovery import discover_cameras
from .calibration_utils import calibrate, find_corners, object_grid
from .filtering import FilterSettings, PoseStabilizer
from .logging_io import CsvPoseLogger, MultiTargetCsvLogger
from .markers import MarkerDetector
from .models import PoseResult
from .multi_target import MultiTargetPoseTracker
from .stereo_runtime import StereoTrackerRuntime
from .pose import RigidPoseEstimator, SolverSettings
from .targets import load_target
from .visualization import draw_multi_result, draw_result
from experiment_analysis.report import AnalysisConfig, run_analysis
from experiment_analysis.accuracy import AccuracyInputError
from experiment_analysis.schema import SchemaError, load_experiment_csv


class WebTrackerRuntime:
    def __init__(self, project_root: str | Path) -> None:
        self.root = Path(project_root).resolve()
        self.target = load_target(self.root / "configs" / "demo_target.json")
        self.targets = {
            "A": self.target,
            "B": load_target(self.root / "configs" / "demo_target_b.json"),
        }
        self.target_names = {"A": "Target 1 / IDs 10-13", "B": "Target 2 / IDs 20-23"}
        self.active_target_keys: list[str] = ["A", "B"]
        self.calibration_path = self.root / "generated" / "camera_calibration.json"
        self.control_lock = threading.Lock()
        self.lock = threading.RLock()
        self.frame_condition = threading.Condition(self.lock)

        self.grabber: FrameGrabber | None = None
        self.worker: threading.Thread | None = None
        self.running = False
        self.mode = "stopped"
        self.error: str | None = None
        self.source_label = ""
        self.source_width = 0
        self.source_height = 0
        self.source_fps = 0.0

        self.latest_jpeg: bytes | None = None
        self.latest_sequence = 0
        self.processed_fps = 0.0
        self.processing_ms = 0.0
        self._fps_since = time.perf_counter()
        self._fps_frames = 0

        self.cal_columns = 9
        self.cal_rows = 6
        self.cal_square_mm = 25.0
        self.cal_found = False
        self.cal_corners: np.ndarray | None = None
        self.cal_frame: np.ndarray | None = None
        self.cal_captures: list[np.ndarray] = []
        self.cal_capture_size: tuple[int, int] | None = None
        self.saved_calibration_rms: float | None = None
        self.saved_calibration_path: str | None = None

        self.detector = MarkerDetector(self.target.dictionary_name)
        self.multi_tracker: MultiTargetPoseTracker | None = None
        self.estimator: RigidPoseEstimator | None = None
        self.stabilizer: PoseStabilizer | None = None
        self.active_calibration: CameraCalibration | None = None
        # Raw PnP is the default for the interactive low-latency view. The
        # optional smoothing is still available with a fast-alpha setting.
        self.filter_enabled = False
        self.tracking_snapshot: dict[str, Any] = {"valid": False, "reason": "尚未开始追踪"}
        self.target_snapshots: dict[str, dict[str, Any]] = {}
        self.latest_detected_ids: tuple[int, ...] = ()

        self.recorder: CsvPoseLogger | None = None
        self.recorder_mode = "single"
        self.record_path: str | None = None
        self.record_label: str | None = None
        self.record_frames = 0

    # ----------------------------- camera lifecycle -----------------------------

    def _stop_camera_locked(self) -> None:
        with self.lock:
            self.running = False
            grabber = self.grabber
            worker = self.worker
            self._close_recorder_locked()
        if grabber is not None:
            grabber.close()
        if worker is not None and worker is not threading.current_thread():
            worker.join(timeout=2.0)
        with self.lock:
            self.grabber = None
            self.worker = None
            self.mode = "stopped"
            self.estimator = None
            self.stabilizer = None
            self.multi_tracker = None
            self.active_calibration = None
            self.latest_jpeg = None
            self.frame_condition.notify_all()

    def stop_camera(self) -> dict[str, Any]:
        with self.control_lock:
            self._stop_camera_locked()
        return self.status()

    def start_camera(self, payload: dict[str, Any]) -> dict[str, Any]:
        with self.control_lock:
            self._stop_camera_locked()
            source_type = str(payload.get("source_type", "url"))
            if source_type == "url":
                url = str(payload.get("url", "")).strip()
                parsed = urlparse(url)
                if parsed.scheme not in ("http", "https", "rtsp", "rtmp") or not parsed.netloc:
                    raise ValueError("请输入完整的手机流地址，例如 http://192.168.31.88:8080/video")
                source: int | str = url
            elif source_type == "device":
                source = int(payload.get("camera_index", 0))
                if source < 0:
                    raise ValueError("本机相机编号不能为负数")
            else:
                raise ValueError("未知的输入类型")
            width = int(payload.get("width", 1280))
            height = int(payload.get("height", 720))
            fps = float(payload.get("fps", 30.0))
            if not (160 <= width <= 4096 and 120 <= height <= 2160 and 1 <= fps <= 120):
                raise ValueError("分辨率或帧率超出合理范围")
            grabber = FrameGrabber(source, width, height, fps)
            with self.lock:
                self.grabber = grabber
                self.running = True
                self.mode = "preview"
                self.error = None
                self.source_label = url if source_type == "url" else f"本机相机 {source}"
                self.source_width = grabber.width
                self.source_height = grabber.height
                self.source_fps = grabber.actual_fps
                self.processed_fps = 0.0
                self.processing_ms = 0.0
                self._fps_since = time.perf_counter()
                self._fps_frames = 0
                self.latest_jpeg = None
                self.latest_sequence = 0
                self.tracking_snapshot = {"valid": False, "reason": "实时预览"}
                self.target_snapshots = {}
                self.latest_detected_ids = ()
                self.worker = threading.Thread(target=self._worker_loop, name="web-tracker-worker", daemon=True)
                self.worker.start()
            return self.status()

    # ------------------------------ mode changes --------------------------------

    def set_mode(self, mode: str) -> dict[str, Any]:
        if mode not in ("preview", "calibration", "tracking"):
            raise ValueError("未知模式")
        with self.control_lock:
            with self.lock:
                if not self.running or self.grabber is None:
                    raise RuntimeError("请先打开摄像头画面")
                width, height = self.grabber.width, self.grabber.height
                if mode == "tracking":
                    if self.calibration_path.exists():
                        calibration = CameraCalibration.load(self.calibration_path, expected_size=(width, height))
                    else:
                        calibration = CameraCalibration.approximate(width, height)
                    self.active_calibration = calibration
                    selected = {key: self.targets[key] for key in self.active_target_keys}
                    self.multi_tracker = MultiTargetPoseTracker(
                        selected,
                        calibration.camera_matrix,
                        calibration.distortion_coefficients,
                        FilterSettings(enabled=self.filter_enabled, position_alpha=0.65, rotation_alpha=0.60),
                        SolverSettings(),
                    )
                    self.estimator = self.multi_tracker.states["A"].estimator if "A" in self.active_target_keys else None
                    self.stabilizer = self.multi_tracker.states["A"].stabilizer if "A" in self.active_target_keys else None
                    self.tracking_snapshot = {"valid": False, "reason": "等待目标进入画面"}
                    self.target_snapshots = {key: {"valid": False, "reason": "等待目标进入画面"} for key in self.active_target_keys}
                else:
                    self.estimator = None
                    self.stabilizer = None
                    self.multi_tracker = None
                    self.active_calibration = None
                    self.target_snapshots = {}
                if mode != "tracking":
                    self._close_recorder_locked()
                if mode == "calibration":
                    self.cal_captures.clear()
                    self.cal_capture_size = None
                    self.cal_found = False
                    self.cal_corners = None
                self.mode = mode
                self.error = None
            return self.status()

    def set_active_targets(self, target_keys: list[str] | tuple[str, ...]) -> dict[str, Any]:
        keys = [str(key).upper() for key in target_keys]
        if not keys or len(keys) != len(set(keys)):
            raise ValueError("target keys must be a non-empty unique list")
        unknown = [key for key in keys if key not in self.targets]
        if unknown:
            raise ValueError("unknown target keys: " + ", ".join(unknown))
        with self.control_lock:
            with self.lock:
                if self.recorder is not None:
                    raise RuntimeError("stop recording before changing active targets")
                self.active_target_keys = keys
                if self.mode == "tracking" and self.active_calibration is not None:
                    selected = {key: self.targets[key] for key in keys}
                    self.multi_tracker = MultiTargetPoseTracker(
                        selected,
                        self.active_calibration.camera_matrix,
                        self.active_calibration.distortion_coefficients,
                        FilterSettings(enabled=self.filter_enabled, position_alpha=0.65, rotation_alpha=0.60),
                        SolverSettings(),
                    )
                    self.estimator = self.multi_tracker.states["A"].estimator if "A" in keys else None
                    self.stabilizer = self.multi_tracker.states["A"].stabilizer if "A" in keys else None
                    self.tracking_snapshot = {"valid": False, "reason": "等待目标进入画面"}
                    self.target_snapshots = {key: {"valid": False, "reason": "等待目标进入画面"} for key in keys}
            return self.status()

    # ------------------------------ calibration ---------------------------------

    def configure_calibration(self, payload: dict[str, Any]) -> dict[str, Any]:
        columns = int(payload.get("columns", self.cal_columns))
        rows = int(payload.get("rows", self.cal_rows))
        square_mm = float(payload.get("square_mm", self.cal_square_mm))
        if not (3 <= columns <= 20 and 3 <= rows <= 20 and 2.0 <= square_mm <= 200.0):
            raise ValueError("棋盘内角点或方格尺寸超出范围")
        with self.lock:
            self.cal_columns, self.cal_rows, self.cal_square_mm = columns, rows, square_mm
            self.cal_captures.clear()
            self.cal_capture_size = None
        return self.status()

    def capture_calibration(self) -> dict[str, Any]:
        with self.lock:
            if self.mode != "calibration":
                raise RuntimeError("请先进入“棋盘标定”模式")
            if not self.cal_found or self.cal_corners is None or self.cal_frame is None:
                raise RuntimeError("当前帧没有检测到完整棋盘")
            if len(self.cal_captures) >= 60:
                raise RuntimeError("已采满 60 帧，请直接标定或重置")
            corners = np.asarray(self.cal_corners, dtype=np.float32).reshape(-1, 1, 2).copy()
            self.cal_captures.append(corners)
            if self.cal_capture_size is None:
                self.cal_capture_size = (int(self.cal_frame.shape[1]), int(self.cal_frame.shape[0]))
            return self.status()

    def reset_calibration(self) -> dict[str, Any]:
        with self.lock:
            self.cal_captures.clear()
            self.cal_capture_size = None
        return self.status()

    def run_calibration(self) -> dict[str, Any]:
        with self.lock:
            if self.mode != "calibration":
                raise RuntimeError("请先进入“棋盘标定”模式")
            captures = [item.copy() for item in self.cal_captures]
            size = self.cal_capture_size
            columns, rows, square_mm = self.cal_columns, self.cal_rows, self.cal_square_mm
        if size is None or len(captures) < 8:
            raise RuntimeError("至少需要 8 个不同姿态的棋盘样本，推荐 20–30 个")
        grid = object_grid(columns, rows, square_mm / 1000.0)
        objects = [grid.copy() for _ in captures]
        matrix, distortion, rms = calibrate(objects, captures, size)
        output = self.calibration_path
        output.parent.mkdir(parents=True, exist_ok=True)
        record = {
            "camera_matrix": matrix.tolist(),
            "distortion_coefficients": distortion.reshape(-1).tolist(),
            "image_size": [int(size[0]), int(size[1])],
            "rms_error_px": rms,
            "frames_used": len(captures),
            "pattern_inner_corners": [columns, rows],
            "square_size_m": square_mm / 1000.0,
            "saved_by": "web_ui",
        }
        output.write_text(json.dumps(record, indent=2), encoding="utf-8")
        with self.lock:
            self.saved_calibration_rms = rms
            self.saved_calibration_path = str(output.relative_to(self.root))
        return self.status()

    # ------------------------------- tracking -----------------------------------

    def set_filter_enabled(self, enabled: bool) -> dict[str, Any]:
        with self.lock:
            self.filter_enabled = bool(enabled)
            if self.multi_tracker is not None:
                self.multi_tracker.set_filter_enabled(self.filter_enabled)
                self.stabilizer = self.multi_tracker.states["A"].stabilizer if "A" in self.multi_tracker.states else None
        return self.status()

    def start_recording(self, label: str) -> dict[str, Any]:
        safe_label = re.sub(r"[^A-Za-z0-9_-]+", "_", label.strip())[:40] or "test"
        with self.control_lock:
            with self.lock:
                if self.mode != "tracking":
                    raise RuntimeError("请先开始实时追踪")
                if self.recorder is not None:
                    raise RuntimeError("已经在记录，先停止当前记录")
                stamp = time.strftime("%Y%m%d_%H%M%S")
                path = self.root / "logs" / f"web_{stamp}_{safe_label}.csv"
                if tuple(self.active_target_keys) == ("A",):
                    logger = CsvPoseLogger(path)
                    self.recorder_mode = "single"
                else:
                    logger = MultiTargetCsvLogger(path, tuple(self.active_target_keys))
                    self.recorder_mode = "multi"
                logger.open()
                self.recorder = logger
                self.record_path = str(path.relative_to(self.root))
                self.record_label = label.strip() or safe_label
                self.record_frames = 0
            return self.status()

    def _close_recorder_locked(self) -> None:
        if self.recorder is not None:
            self.recorder.close()
        self.recorder = None
        self.record_path = None
        self.record_label = None
        self.record_frames = 0

    def stop_recording(self) -> dict[str, Any]:
        with self.lock:
            path = self.record_path
            self._close_recorder_locked()
        result = self.status()
        result["last_record_path"] = path
        return result

    # ------------------------------- worker -------------------------------------

    def _update_fps(self) -> float:
        self._fps_frames += 1
        now = time.perf_counter()
        elapsed = now - self._fps_since
        if elapsed >= 0.5:
            self.processed_fps = self._fps_frames / elapsed
            self._fps_frames = 0
            self._fps_since = now
        return self.processed_fps

    def _publish(self, frame_bgr: np.ndarray) -> None:
        ok, encoded = cv2.imencode(".jpg", frame_bgr, [cv2.IMWRITE_JPEG_QUALITY, 82])
        if not ok:
            raise RuntimeError("无法编码网页预览画面")
        with self.frame_condition:
            self.latest_jpeg = encoded.tobytes()
            self.latest_sequence += 1
            self.frame_condition.notify_all()

    def _worker_loop(self) -> None:
        last_frame_id = -1
        while True:
            with self.lock:
                if not self.running or self.grabber is None:
                    return
                grabber = self.grabber
                mode = self.mode
            packet = grabber.get_latest(last_frame_id, timeout_s=0.5)
            if grabber.reader_error:
                with self.lock:
                    self.error = grabber.reader_error
                return
            if packet is None:
                continue
            last_frame_id = packet.frame_id
            processing_started = time.perf_counter()
            try:
                if mode == "preview":
                    self._process_preview(packet)
                elif mode == "calibration":
                    self._process_calibration(packet)
                elif mode == "tracking":
                    self._process_tracking(packet)
                else:
                    continue
                with self.lock:
                    self._update_fps()
                    self.processing_ms = (time.perf_counter() - processing_started) * 1000.0
            except Exception as error:  # Keep the web UI alive and show the fault.
                with self.lock:
                    self.error = f"处理画面失败: {error}"
                time.sleep(0.2)

    def _process_preview(self, packet: FramePacket) -> None:
        display = packet.frame.copy()
        cv2.putText(
            display,
            "LIVE PREVIEW",
            (24, 42),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.9,
            (70, 235, 120),
            2,
            cv2.LINE_AA,
        )
        self._publish(display)

    def _process_calibration(self, packet: FramePacket) -> None:
        with self.lock:
            columns, rows = self.cal_columns, self.cal_rows
        gray = cv2.cvtColor(packet.frame, cv2.COLOR_BGR2GRAY)
        found, corners = find_corners(gray, columns, rows)
        display = packet.frame.copy()
        if found and corners is not None:
            cv2.drawChessboardCorners(display, (columns, rows), corners, found)
        color = (45, 215, 70) if found else (50, 70, 235)
        cv2.rectangle(display, (0, 0), (display.shape[1], 50), color, -1)
        cv2.putText(
            display,
            f"CALIBRATION | chessboard {'FOUND' if found else 'NOT FOUND'} | move board, click Capture",
            (14, 32),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.66,
            (255, 255, 255),
            2,
            cv2.LINE_AA,
        )
        with self.lock:
            if self.mode == "calibration":
                self.cal_found = found
                self.cal_corners = None if corners is None else corners.copy()
                self.cal_frame = packet.frame.copy()
        self._publish(display)

    def _result_snapshot(self, result: PoseResult, calibration: CameraCalibration) -> dict[str, Any]:
        snapshot: dict[str, Any] = {
            "valid": result.valid,
            "reason": result.reason,
            "visible_ids": list(result.visible_marker_ids),
            "missing_ids": list(result.missing_marker_ids),
            "calibrated": calibration.calibrated,
            "calibration_source": calibration.source,
            "calibration_rms_px": calibration.rms_error_px,
        }
        if result.raw is not None and result.displayed is not None:
            shown = result.displayed
            snapshot.update(
                {
                    "position_mm": (shown.translation_m * 1000.0).tolist(),
                    "quaternion_xyzw": shown.quaternion_xyzw.tolist(),
                    "rpy_deg": shown.euler_xyz_deg.tolist(),
                    "corner_count": result.raw.used_corner_count,
                    "used_ids": list(result.raw.used_marker_ids),
                    "rmse_px": result.raw.reprojection_rmse_px,
                    "max_error_px": result.raw.reprojection_max_px,
                }
            )
        return snapshot

    def _process_tracking(self, packet: FramePacket) -> None:
        with self.lock:
            tracker = self.multi_tracker
            active_keys = tuple(self.active_target_keys)
            calibration = self.active_calibration
            filter_enabled = self.filter_enabled
        if tracker is None or calibration is None:
            return
        allowed_ids = tuple(marker_id for key in active_keys for marker_id in self.targets[key].marker_ids)
        detection_frame = self.detector.detect(packet.frame, allowed_ids)
        results = tracker.estimate(list(active_keys), detection_frame.detections, packet.timestamp_s)
        fps = self._update_fps()
        if active_keys == ("A",):
            display = draw_result(
                packet.frame,
                detection_frame,
                results["A"],
                calibration,
                self.target.name,
                len(self.target.markers),
                fps,
                filter_enabled,
            )
        else:
            display = draw_multi_result(
                packet.frame,
                detection_frame,
                results,
                active_keys,
                calibration,
                {key: self.targets[key].name for key in active_keys},
                fps,
                filter_enabled,
            )
        snapshots = {key: self._result_snapshot(result, calibration) for key, result in results.items()}
        detected_ids = tuple(detection.marker_id for detection in detection_frame.detections)
        with self.lock:
            self.tracking_snapshot = snapshots[active_keys[0]]
            self.target_snapshots = snapshots
            self.latest_detected_ids = detected_ids
            if self.recorder is not None:
                if self.recorder_mode == "single":
                    self.recorder.write(results["A"], filter_enabled)
                else:
                    self.recorder.write(packet.timestamp_s, detected_ids, results, filter_enabled)
                self.record_frames += 1
        self._publish(display)

    def wait_for_frame(self, after_sequence: int, timeout_s: float = 2.0) -> tuple[int, bytes] | None:
        deadline = time.perf_counter() + timeout_s
        with self.frame_condition:
            while self.latest_jpeg is None or self.latest_sequence <= after_sequence:
                remaining = deadline - time.perf_counter()
                if remaining <= 0.0:
                    return None
                self.frame_condition.wait(remaining)
            return self.latest_sequence, self.latest_jpeg

    def save_snapshot(self) -> dict[str, Any]:
        with self.frame_condition:
            if self.latest_jpeg is None:
                raise RuntimeError("当前没有可保存的画面")
            jpeg = self.latest_jpeg
        directory = self.root / "generated" / "snapshots"
        directory.mkdir(parents=True, exist_ok=True)
        path = directory / f"web_{time.strftime('%Y%m%d_%H%M%S')}_{int(time.time() * 1000) % 1000:03d}.jpg"
        path.write_bytes(jpeg)
        return {"path": str(path.relative_to(self.root))}

    def analyze_recording(self, payload: dict[str, Any]) -> dict[str, Any]:
        """Run the independent read-only analyzer and expose its report locally."""

        raw_path = str(payload.get("csv_path", "")).strip()
        if not raw_path:
            raise ValueError("missing csv_path")
        candidate = Path(raw_path)
        csv_path = (candidate if candidate.is_absolute() else self.root / candidate).resolve()
        logs_root = (self.root / "logs").resolve()
        try:
            csv_path.relative_to(logs_root)
        except ValueError as error:
            raise ValueError("analysis is restricted to CSV files under this project's logs directory") from error
        label = re.sub(r"[^A-Za-z0-9_-]+", "_", str(payload.get("label", "trial")))[:48] or "trial"
        output_dir = self.root / "reports" / "web_experiments" / f"{time.strftime('%Y%m%d_%H%M%S')}_{int(time.time()*1000)%1000:03d}_{label}"
        config = AnalysisConfig(
            output_dir=output_dir,
            experiment_type=str(payload.get("experiment_type", "mixed")),
            condition=str(payload.get("condition", "")),
            actual_distance_mm=None if payload.get("actual_distance_mm") is None else float(payload["actual_distance_mm"]),
            position_axis=str(payload.get("position_axis", "x")),
            actual_rotation_deg=None if payload.get("actual_rotation_deg") is None else float(payload["actual_rotation_deg"]),
            rotation_axis=str(payload.get("rotation_axis", "z")),
            rotation_frame=str(payload.get("rotation_frame", "target")),
            baseline_samples=int(payload.get("baseline_samples", 15)),
            end_samples=int(payload.get("end_samples", 15)),
            loss_threshold_s=float(payload.get("loss_threshold_s", 0.5)),
            max_lag_ms=float(payload.get("max_lag_ms", 300.0)),
        )
        try:
            data = load_experiment_csv(csv_path)
            output, result = run_analysis(data, config)
        except (SchemaError, AccuracyInputError, ValueError, OSError) as error:
            raise RuntimeError(f"analysis failed: {error}") from error
        relative = output.relative_to(self.root / "reports").as_posix()
        base_url = f"/reports/{relative}"
        return {
            "output_dir": str(output.relative_to(self.root)),
            "report_url": f"{base_url}/report.md",
            "json_url": f"{base_url}/analysis.json",
            "summary_csv_url": f"{base_url}/statistics_summary.csv",
            "figures": {name: f"{base_url}/figures/{name}" for name in result["outputs"]["figures"]},
            "result": result,
        }

    # -------------------------------- status ------------------------------------

    def status(self) -> dict[str, Any]:
        with self.lock:
            saved_exists = self.calibration_path.exists()
            saved_rms = self.saved_calibration_rms
            saved_path = self.saved_calibration_path
            if saved_exists and saved_rms is None:
                try:
                    raw = json.loads(self.calibration_path.read_text(encoding="utf-8"))
                    saved_rms = float(raw.get("rms_error_px", 0.0))
                except Exception:
                    saved_rms = None
                saved_path = str(self.calibration_path.relative_to(self.root))
            return {
                "camera": {
                    "started": bool(self.running and self.grabber is not None and self.grabber.width > 0),
                    "mode": self.mode,
                    "source": self.source_label,
                    "width": self.source_width,
                    "height": self.source_height,
                    "fps": self.source_fps,
                    "processed_fps": self.processed_fps,
                    "processing_ms": self.processing_ms,
                    "error": self.error,
                    "reconnecting": bool(self.grabber is not None and self.grabber.http_reconnecting),
                    "reconnects": int(self.grabber.http_reconnect_count) if self.grabber is not None else 0,
                },
                "calibration": {
                    "found": self.cal_found,
                    "captured": len(self.cal_captures),
                    "minimum": 8,
                    "recommended": 25,
                    "columns": self.cal_columns,
                    "rows": self.cal_rows,
                    "square_mm": self.cal_square_mm,
                    "saved": saved_exists,
                    "saved_path": saved_path if saved_exists else None,
                    "saved_rms_px": saved_rms if saved_exists else None,
                },
                "tracking": dict(self.tracking_snapshot),
                "active_targets": list(self.active_target_keys),
                "target_info": {
                    key: {"name": self.targets[key].name, "marker_ids": list(self.targets[key].marker_ids)}
                    for key in self.active_target_keys
                },
                "targets": {key: dict(value) for key, value in self.target_snapshots.items()},
                "filter_enabled": self.filter_enabled,
                "recording": {
                    "active": self.recorder is not None,
                    "label": self.record_label,
                    "path": self.record_path,
                    "frames": self.record_frames,
                    "format": self.recorder_mode if self.recorder is not None else None,
                },
            }

    def shutdown(self) -> None:
        with self.control_lock:
            self._stop_camera_locked()


class WebHandler(BaseHTTPRequestHandler):
    server_version = "RigidTrackerWeb/1.0"

    @property
    def runtime(self) -> WebTrackerRuntime:
        return self.server.runtime  # type: ignore[attr-defined]

    def log_message(self, format: str, *args: object) -> None:
        return

    def _send_json(self, data: dict[str, Any], status: int = 200) -> None:
        body = json.dumps(data, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _read_json(self) -> dict[str, Any]:
        length = int(self.headers.get("Content-Length", "0"))
        if length <= 0:
            return {}
        if length > 1_000_000:
            raise ValueError("请求过大")
        value = json.loads(self.rfile.read(length).decode("utf-8"))
        if not isinstance(value, dict):
            raise ValueError("JSON 请求必须是对象")
        return value

    def _static_file(self, name: str, content_type: str) -> None:
        path = self.runtime.root / "web" / name
        if not path.is_file():
            self.send_error(404)
            return
        data = path.read_bytes()
        self.send_response(200)
        self.send_header("Content-Type", content_type)
        self.send_header("Cache-Control", "no-cache")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self) -> None:
        path = urlparse(self.path).path
        if path == "/":
            self._static_file("index.html", "text/html; charset=utf-8")
        elif path == "/app.js":
            self._static_file("app.js", "application/javascript; charset=utf-8")
        elif path == "/phone_discovery.js":
            self._static_file("phone_discovery.js", "application/javascript; charset=utf-8")
        elif path == "/style.css":
            self._static_file("style.css", "text/css; charset=utf-8")
        elif path in ("/experiments", "/experiments/"):
            self._static_file("experiments.html", "text/html; charset=utf-8")
        elif path == "/experiment.js":
            self._static_file("experiment.js", "application/javascript; charset=utf-8")
        elif path == "/experiment.css":
            self._static_file("experiment.css", "text/css; charset=utf-8")
        elif path in ("/stereo", "/stereo/"):
            self._static_file("stereo.html", "text/html; charset=utf-8")
        elif path == "/stereo.js":
            self._static_file("stereo.js", "application/javascript; charset=utf-8")
        elif path == "/stereo.css":
            self._static_file("stereo.css", "text/css; charset=utf-8")
        elif path == "/stereo/video/1.mjpg":
            self._stream_stereo(1)
        elif path == "/stereo/video/2.mjpg":
            self._stream_stereo(2)
        elif path == "/api/stereo/status":
            self._send_json(self.server.stereo.status())
        elif path in ("/api/cameras/discover", "/api/stereo/discover"):
            preferred = list(self.server.stereo.source_urls.values())
            self._send_json(discover_cameras(preferred_urls=preferred))
        elif path.startswith("/reports/"):
            self._serve_report(path[len("/reports/") :])
        elif path == "/api/status":
            self._send_json(self.runtime.status())
        elif path == "/video.mjpg":
            self._stream_mjpeg()
        elif path == "/favicon.ico":
            self.send_response(204)
            self.end_headers()
        else:
            self.send_error(404)

    def _serve_report(self, relative_path: str) -> None:
        reports_root = (self.runtime.root / "reports").resolve()
        requested = (reports_root / unquote(relative_path)).resolve()
        try:
            requested.relative_to(reports_root)
        except ValueError:
            self.send_error(403)
            return
        if not requested.is_file():
            self.send_error(404)
            return
        content_type = mimetypes.guess_type(str(requested))[0] or "application/octet-stream"
        if requested.suffix == ".md":
            content_type = "text/markdown; charset=utf-8"
        elif requested.suffix == ".json":
            content_type = "application/json; charset=utf-8"
        elif requested.suffix == ".csv":
            content_type = "text/csv; charset=utf-8"
        data = requested.read_bytes()
        self.send_response(200)
        self.send_header("Content-Type", content_type)
        self.send_header("Cache-Control", "no-cache")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def _stream_mjpeg(self) -> None:
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=webframe")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "close")
        self.end_headers()
        sequence = -1
        try:
            while True:
                item = self.runtime.wait_for_frame(sequence, timeout_s=2.0)
                if item is None:
                    continue
                sequence, jpeg = item
                self.wfile.write(b"--webframe\r\nContent-Type: image/jpeg\r\nContent-Length: ")
                self.wfile.write(str(len(jpeg)).encode("ascii"))
                self.wfile.write(b"\r\n\r\n")
                self.wfile.write(jpeg)
                self.wfile.write(b"\r\n")
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
            return

    def _stream_stereo(self, index: int) -> None:
        stereo = self.server.stereo
        worker = stereo.workers.get(index)
        if worker is None:
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=stereoframe")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "close")
        self.end_headers()
        sequence = -1
        try:
            while True:
                item = worker.wait(sequence, timeout_s=2.0)
                if item is None:
                    if not worker.running:
                        break
                    continue
                sequence, jpeg = item
                self.wfile.write(b"--stereoframe\r\nContent-Type: image/jpeg\r\nContent-Length: ")
                self.wfile.write(str(len(jpeg)).encode("ascii"))
                self.wfile.write(b"\r\n\r\n")
                self.wfile.write(jpeg)
                self.wfile.write(b"\r\n")
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
            return

    def do_POST(self) -> None:
        path = urlparse(self.path).path
        try:
            body = self._read_json()
            if path == "/api/camera/start":
                self.server.stereo.stop()
                result = self.runtime.start_camera(body)
            elif path == "/api/camera/stop":
                result = self.runtime.stop_camera()
            elif path == "/api/mode":
                result = self.runtime.set_mode(str(body.get("mode", "")))
            elif path == "/api/calibration/configure":
                result = self.runtime.configure_calibration(body)
            elif path == "/api/calibration/capture":
                result = self.runtime.capture_calibration()
            elif path == "/api/calibration/reset":
                result = self.runtime.reset_calibration()
            elif path == "/api/calibration/run":
                result = self.runtime.run_calibration()
            elif path == "/api/targets":
                result = self.runtime.set_active_targets(body.get("targets", ["A"]))
            elif path == "/api/tracking/filter":
                result = self.runtime.set_filter_enabled(bool(body.get("enabled", True)))
            elif path == "/api/recording/start":
                result = self.runtime.start_recording(str(body.get("label", "test")))
            elif path == "/api/recording/stop":
                result = self.runtime.stop_recording()
            elif path == "/api/snapshot":
                result = self.runtime.save_snapshot()
            elif path == "/api/analyze":
                result = self.runtime.analyze_recording(body)
            elif path == "/api/stereo/start":
                self.runtime.stop_camera()
                result = self.server.stereo.start(body)
            elif path == "/api/stereo/stop":
                result = self.server.stereo.stop()
            elif path == "/api/stereo/mode":
                result = self.server.stereo.set_mode(str(body.get("mode", "")))
            elif path == "/api/stereo/targets":
                result = self.server.stereo.set_targets(body.get("targets", ["A"]))
            elif path == "/api/stereo/filter":
                result = self.server.stereo.set_filter(bool(body.get("enabled", False)))
            elif path == "/api/stereo/stability/reset":
                result = self.server.stereo.reset_stability()
            elif path == "/api/stereo/calibration/configure":
                result = self.server.stereo.configure_calibration(body)
            elif path == "/api/stereo/calibration/capture":
                result = self.server.stereo.capture_pair()
            elif path == "/api/stereo/calibration/reset":
                result = self.server.stereo.reset_calibration()
            elif path == "/api/stereo/calibration/run":
                result = self.server.stereo.run_calibration()
            elif path == "/api/stereo/recording/start":
                result = self.server.stereo.start_recording(str(body.get("label", "stereo")))
            elif path == "/api/stereo/recording/stop":
                result = self.server.stereo.stop_recording()
            else:
                self._send_json({"ok": False, "error": "未知接口"}, 404)
                return
            self._send_json({"ok": True, "data": result})
        except (ValueError, RuntimeError, OSError, cv2.error) as error:
            message = str(error).strip() or error.__class__.__name__
            self._send_json({"ok": False, "error": message}, 400)
        except Exception as error:
            self._send_json({"ok": False, "error": f"服务器内部错误: {error}"}, 500)


class TrackerWebServer(ThreadingHTTPServer):
    daemon_threads = True
    # On Windows SO_REUSEADDR lets two processes bind the same port; requests
    # are then split unpredictably between old and new code. Disable address
    # sharing there so a duplicate launcher fails instead of serving stale UI.
    allow_reuse_address = os.name != "nt"

    def __init__(self, address: tuple[str, int], runtime: WebTrackerRuntime) -> None:
        self.runtime = runtime
        self.stereo = StereoTrackerRuntime(runtime.root)
        super().__init__(address, WebHandler)
