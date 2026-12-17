"""Two-phone stereo experiment runtime: capture, calibration and world comparison."""

from __future__ import annotations

import csv
import ipaddress
import json
import re
import subprocess
import threading
import time
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import Any, TextIO
from urllib.parse import urlparse

import cv2
import numpy as np

from .calibration_utils import calibrate, find_corners, object_grid
from .camera_io import CameraCalibration, FrameGrabber, FramePacket
from .filtering import FilterSettings
from .logging_io import _pose_fields
from .markers import MarkerDetector
from .models import MarkerDetection, PoseEstimate, PoseResult
from .multi_target import MultiTargetPoseTracker
from .stereo_fusion import JointBoardPoseSolver, summarize_raw_stability
from .targets import TargetDefinition, load_target
from .visualization import draw_multi_result
from .geometry import euler_xyz_deg_from_matrix, quaternion_from_matrix


def _mac_for_ipv4(host: str) -> str | None:
    """Return the LAN adapter MAC for a private IPv4 address when available."""
    try:
        address = ipaddress.ip_address(host)
    except ValueError:
        return None
    if address.version != 4 or not address.is_private or address.is_loopback:
        return None
    try:
        completed = subprocess.run(
            ["arp", "-a", host], capture_output=True, text=True, timeout=1.0,
            encoding="utf-8", errors="replace", check=False,
        )
    except (OSError, subprocess.SubprocessError):
        return None
    match = re.search(
        re.escape(host) + r"\s+([0-9a-fA-F]{2}(?:[-:][0-9a-fA-F]{2}){5})\b",
        completed.stdout,
    )
    return None if match is None else match.group(1).lower().replace("-", ":")


def _urls_share_physical_device(url1: str, url2: str) -> bool:
    """Detect two IP aliases of one phone without conflating one proxy host/ports."""
    host1 = urlparse(url1).hostname
    host2 = urlparse(url2).hostname
    if not host1 or not host2 or host1 == host2:
        return False
    mac1, mac2 = _mac_for_ipv4(host1), _mac_for_ipv4(host2)
    return bool(mac1 and mac2 and mac1 == mac2)


@dataclass
class StereoObservation:
    camera_index: int
    timestamp_s: float
    frame_id: int
    results: dict[str, PoseResult]
    detections: tuple[MarkerDetection, ...] = ()


class StereoCsvLogger:
    """Master-camera rows paired with latest secondary observation; raw+filtered world poses."""

    def __init__(self, path: Path, target_keys: tuple[str, ...]) -> None:
        self.path = path
        self.target_keys = target_keys
        self._stream: TextIO | None = None
        self._writer: csv.writer | None = None
        self.header = ["time_cam1_s", "time_cam2_s", "time_skew_ms", "frame_cam1", "frame_cam2", "filter_enabled"]
        for key in target_keys:
            prefix = f"target_{key.lower()}"
            for camera in ("cam1", "cam2_world"):
                self.header.extend([f"{prefix}_{camera}_valid", f"{prefix}_{camera}_raw_x_m", f"{prefix}_{camera}_raw_y_m", f"{prefix}_{camera}_raw_z_m", f"{prefix}_{camera}_raw_qx", f"{prefix}_{camera}_raw_qy", f"{prefix}_{camera}_raw_qz", f"{prefix}_{camera}_raw_qw", f"{prefix}_{camera}_raw_roll_deg", f"{prefix}_{camera}_raw_pitch_deg", f"{prefix}_{camera}_raw_yaw_deg", f"{prefix}_{camera}_raw_reproj_rmse_px", f"{prefix}_{camera}_raw_reproj_max_px", f"{prefix}_{camera}_filtered_x_m", f"{prefix}_{camera}_filtered_y_m", f"{prefix}_{camera}_filtered_z_m", f"{prefix}_{camera}_filtered_qx", f"{prefix}_{camera}_filtered_qy", f"{prefix}_{camera}_filtered_qz", f"{prefix}_{camera}_filtered_qw", f"{prefix}_{camera}_filtered_roll_deg", f"{prefix}_{camera}_filtered_pitch_deg", f"{prefix}_{camera}_filtered_yaw_deg"])
            self.header.extend([f"{prefix}_delta_position_mm", f"{prefix}_delta_rotation_deg"])
            self.header.extend([
                f"{prefix}_fused_valid", f"{prefix}_fused_raw_x_m", f"{prefix}_fused_raw_y_m", f"{prefix}_fused_raw_z_m",
                f"{prefix}_fused_raw_qx", f"{prefix}_fused_raw_qy", f"{prefix}_fused_raw_qz", f"{prefix}_fused_raw_qw",
                f"{prefix}_fused_raw_roll_deg", f"{prefix}_fused_raw_pitch_deg", f"{prefix}_fused_raw_yaw_deg",
                f"{prefix}_fused_reproj_rmse_px", f"{prefix}_fused_reproj_max_px", f"{prefix}_fused_cam1_rmse_px",
                f"{prefix}_fused_cam2_rmse_px", f"{prefix}_fused_cam1_corners", f"{prefix}_fused_cam2_corners",
            ])

    def open(self) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._stream = self.path.open("w", newline="", encoding="utf-8")
        self._writer = csv.writer(self._stream)
        self._writer.writerow(self.header)

    @staticmethod
    def _prefix_pose(prefix: str, result: PoseResult | None, world: dict[str, Any] | None) -> list[Any]:
        if result is None or not result.valid or result.raw is None or world is None:
            return [0, *([""] * 22)]
        raw = result.raw
        row: list[Any] = [
            1,
            *world["raw_position_m"], *world["raw_quaternion_xyzw"], *world["raw_rpy_deg"],
            raw.reprojection_rmse_px, raw.reprojection_max_px,
        ]
        if result.filtered is not None and world.get("filtered_position_m") is not None:
            row.extend([*world["filtered_position_m"], *world["filtered_quaternion_xyzw"], *world["filtered_rpy_deg"]])
        else:
            row.extend([""] * 10)
        return row

    def write(self, obs1: StereoObservation, obs2: StereoObservation | None, active_keys: tuple[str, ...], filter_enabled: bool, world1: dict[str, Any] | None = None, world2: dict[str, Any] | None = None, comparisons: dict[str, dict[str, Any]] | None = None, fused_world: dict[str, dict[str, Any]] | None = None) -> None:
        if self._writer is None or self._stream is None:
            return
        skew = abs(obs1.timestamp_s - obs2.timestamp_s) * 1000.0 if obs2 is not None else None
        row: list[Any] = [obs1.timestamp_s, obs2.timestamp_s if obs2 else "", skew if skew is not None else "", obs1.frame_id, obs2.frame_id if obs2 else "", int(filter_enabled)]
        for key in self.target_keys:
            r1 = None if world1 is None else world1["results"].get(key)
            r2 = None if world2 is None else world2["results"].get(key)
            row.extend(self._prefix_pose("", r1, None if world1 is None else world1["world"].get(key)))
            row.extend(self._prefix_pose("", r2, None if world2 is None else world2["world"].get(key)))
            comp = (comparisons or {}).get(key, {})
            row.extend([comp.get("delta_position_mm") if comp.get("delta_position_mm") is not None else "", comp.get("delta_rotation_deg") if comp.get("delta_rotation_deg") is not None else ""])
            fused = (fused_world or {}).get(key)
            if fused is None:
                row.extend([0, *([""] * 16)])
            else:
                row.extend([
                    1, *fused["raw_position_m"], *fused["raw_quaternion_xyzw"], *fused["raw_rpy_deg"],
                    fused["reprojection_rmse_px"], fused["reprojection_max_px"], fused["cam1_rmse_px"],
                    fused["cam2_rmse_px"], fused["cam1_corners"], fused["cam2_corners"],
                ])
        self._writer.writerow(row)
        self._stream.flush()

    def close(self) -> None:
        if self._stream is not None:
            self._stream.close()
        self._stream = None
        self._writer = None


class StereoCameraWorker:
    def __init__(self, runtime: "StereoTrackerRuntime", index: int, grabber: FrameGrabber) -> None:
        self.runtime = runtime
        self.index = index
        self.grabber = grabber
        self.detector = runtime.detector
        self.running = True
        self.condition = threading.Condition()
        self.latest_jpeg: bytes | None = None
        self.sequence = 0
        self.last_frame_id: int | None = None
        self.last_frame_time_s: float | None = None
        self.thread = threading.Thread(target=self._loop, name=f"stereo-camera-{index}", daemon=True)

    def publish(self, frame: np.ndarray) -> None:
        ok, jpeg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 82])
        if not ok:
            return
        with self.condition:
            self.latest_jpeg = jpeg.tobytes()
            self.sequence += 1
            self.condition.notify_all()

    def wait(self, after: int, timeout_s: float = 2.0) -> tuple[int, bytes] | None:
        deadline = time.perf_counter() + timeout_s
        with self.condition:
            while self.running and (self.latest_jpeg is None or self.sequence <= after):
                remaining = deadline - time.perf_counter()
                if remaining <= 0:
                    return None
                self.condition.wait(remaining)
            return None if not self.running or self.latest_jpeg is None else (self.sequence, self.latest_jpeg)

    def stop(self) -> None:
        self.running = False
        with self.condition:
            self.condition.notify_all()

    def _loop(self) -> None:
        last_id = -1
        while self.running:
            packet = self.grabber.get_latest(last_id, timeout_s=0.5)
            if self.grabber.reader_error:
                self.runtime.set_error(f"Camera {self.index}: {self.grabber.reader_error}")
                return
            if packet is None:
                continue
            last_id = packet.frame_id
            # Preview and calibration frames do not produce tracking
            # observations, but the status page still needs to show that the
            # phone is delivering fresh frames.
            self.last_frame_id = packet.frame_id
            self.last_frame_time_s = packet.timestamp_s
            try:
                with self.runtime.lock:
                    mode = self.runtime.mode
                    tracker = self.runtime.trackers.get(self.index)
                    calibration = self.runtime.calibrations.get(self.index)
                    active = tuple(self.runtime.active_targets)
                    columns, rows = self.runtime.board_columns, self.runtime.board_rows
                if mode == "preview":
                    display = packet.frame.copy()
                    self.runtime._draw_camera_label(display, self.index, "PREVIEW")
                    self.publish(display)
                elif mode == "calibration":
                    gray = cv2.cvtColor(packet.frame, cv2.COLOR_BGR2GRAY)
                    found, corners = find_corners(gray, columns, rows)
                    display = packet.frame.copy()
                    if found and corners is not None:
                        cv2.drawChessboardCorners(display, (columns, rows), corners, found)
                    self.runtime._draw_camera_label(display, self.index, f"CALIBRATION {'FOUND' if found else 'SEARCHING'}", found)
                    with self.runtime.lock:
                        self.runtime.calibration_live[self.index] = {
                            "found": bool(found),
                            "corners": None if corners is None else corners.astype(np.float32).reshape(-1, 1, 2).copy(),
                            "timestamp_s": packet.timestamp_s,
                            "frame_id": packet.frame_id,
                            "image_size": (packet.frame.shape[1], packet.frame.shape[0]),
                        }
                    self.publish(display)
                elif mode == "tracking" and tracker is not None and calibration is not None:
                    allowed = tuple(mid for key in active for mid in self.runtime.targets[key].marker_ids)
                    detections = self.detector.detect(packet.frame, allowed)
                    results = tracker.estimate(list(active), detections.detections, packet.timestamp_s)
                    display = draw_multi_result(packet.frame, detections, results, active, calibration, {k: self.runtime.target_names[k] for k in active}, self.runtime.processed_fps, self.runtime.filter_enabled)
                    self.runtime._draw_camera_label(display, self.index, "TRACKING")
                    self.publish(display)
                    self.runtime.on_observation(
                        StereoObservation(self.index, packet.timestamp_s, packet.frame_id, results, tuple(detections.detections))
                    )
            except Exception as error:
                self.runtime.set_error(f"Camera {self.index} processing failed: {error}")
                time.sleep(0.1)


class StereoTrackerRuntime:
    def __init__(self, root: Path) -> None:
        self.root = root.resolve()
        self.targets: dict[str, TargetDefinition] = {
            "A": load_target(self.root / "configs/demo_target.json"),
            "B": load_target(self.root / "configs/demo_target_b.json"),
        }
        self.target_names = {"A": "Target 1 IDs 10-13", "B": "Target 2 IDs 20-23"}
        self.active_targets: list[str] = ["A"]
        self.detector = MarkerDetector(self.targets["A"].dictionary_name)
        self.lock = threading.RLock()
        self.control_lock = threading.Lock()
        self.workers: dict[int, StereoCameraWorker] = {}
        self.trackers: dict[int, MultiTargetPoseTracker] = {}
        self.calibrations: dict[int, CameraCalibration] = {}
        self.observations: dict[int, StereoObservation] = {}
        self.mode = "stopped"
        self.error: str | None = None
        self.source_urls: dict[int, str] = {}
        self.filter_enabled = False
        self.processed_fps = 0.0
        self.processing_ms = 0.0
        self._fps_since = time.perf_counter()
        self._fps_frames = 0
        self.board_columns, self.board_rows, self.board_square_mm = 9, 6, 25.0
        self.calibration_live: dict[int, dict[str, Any]] = {}
        self.calibration_pairs: list[tuple[np.ndarray, np.ndarray, float]] = []
        self.calibration_image_size: tuple[int, int] | None = None
        self.stereo_path = self.root / "generated/stereo_calibration.json"
        self.stereo_rms: float | None = None
        self.stereo_frames = 0
        self.rotation12: np.ndarray | None = None
        self.translation12_m: np.ndarray | None = None
        self.joint_solvers: dict[str, JointBoardPoseSolver] = {}
        self.fused_world: dict[str, dict[str, Any]] = {}
        self.fusion_reasons: dict[str, str] = {}
        self.stability_samples: dict[str, dict[str, deque[tuple[np.ndarray, np.ndarray]]]] = {}
        self._reset_stability_locked()
        self.recorder: StereoCsvLogger | None = None
        self.record_path: str | None = None
        self.record_frames = 0

    def _draw_camera_label(self, frame: np.ndarray, index: int, text: str, good: bool = True) -> None:
        color = (50, 220, 80) if good else (50, 100, 240)
        label = f"CAMERA {index}  |  {text}"
        (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.65, 2)
        cv2.rectangle(frame, (8, 8), (24 + tw, 22 + th), color, -1)
        cv2.putText(frame, label, (16, 14 + th), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 2, cv2.LINE_AA)

    def set_error(self, message: str) -> None:
        with self.lock:
            self.error = message

    def _reset_stability_locked(self) -> None:
        self.stability_samples = {
            key: {method: deque(maxlen=2400) for method in ("cam1", "cam2", "fused")}
            for key in self.targets
        }

    def reset_stability(self) -> dict[str, Any]:
        with self.lock:
            self._reset_stability_locked()
        return self.status()

    def _make_joint_solver_locked(self, key: str) -> JointBoardPoseSolver:
        if self.rotation12 is None or self.translation12_m is None:
            raise RuntimeError("stereo calibration is not active")
        return JointBoardPoseSolver(
            self.targets[key],
            self.calibrations[1].camera_matrix, self.calibrations[1].distortion_coefficients,
            self.calibrations[2].camera_matrix, self.calibrations[2].distortion_coefficients,
            self.rotation12, self.translation12_m,
        )

    def start(self, payload: dict[str, Any]) -> dict[str, Any]:
        urls = [str(payload.get("url1", "")).strip(), str(payload.get("url2", "")).strip()]
        if any(not url.startswith(("http://", "https://")) for url in urls):
            raise ValueError("请输入两个手机 MJPEG URL")
        if urls[0] == urls[1]:
            raise ValueError("Camera 1 和 Camera 2 URL 不能相同")
        with self.control_lock:
            self.stop_locked()
            g1: FrameGrabber | None = None
            try:
                g1 = FrameGrabber(urls[0])
                g2 = FrameGrabber(urls[1])
            except Exception:
                if g1 is not None:
                    g1.close()
                raise
            if (g1.width, g1.height) != (g2.width, g2.height):
                g1.close(); g2.close()
                raise ValueError(f"两路分辨率必须一致：Camera1 {g1.width}x{g1.height}, Camera2 {g2.width}x{g2.height}")
            if _urls_share_physical_device(urls[0], urls[1]):
                g1.close(); g2.close()
                raise ValueError("Camera 1 和 Camera 2 指向同一台手机，请在第二台手机上打开 Marker Phone Camera 并填入它显示的另一个地址")
            with self.lock:
                self.workers = {1: StereoCameraWorker(self, 1, g1), 2: StereoCameraWorker(self, 2, g2)}
                self.source_urls = {1: urls[0], 2: urls[1]}
                self.mode = "preview"; self.error = None
                for worker in self.workers.values(): worker.thread.start()
            return self.status()

    def stop_locked(self) -> None:
        with self.lock:
            workers = list(self.workers.values())
            self.workers = {}; self.trackers = {}; self.observations = {}; self.calibration_live = {}
            self.joint_solvers = {}; self.fused_world = {}; self.fusion_reasons = {}
            self._reset_stability_locked()
            self.mode = "stopped"; self._close_recorder_locked()
        for worker in workers:
            worker.stop(); worker.grabber.close(); worker.thread.join(timeout=2.0)

    def stop(self) -> dict[str, Any]:
        with self.control_lock:
            self.stop_locked()
        return self.status()

    def set_mode(self, mode: str) -> dict[str, Any]:
        if mode not in ("preview", "calibration", "tracking"):
            raise ValueError("unknown stereo mode")
        with self.control_lock:
            with self.lock:
                if len(self.workers) != 2:
                    raise RuntimeError("请先打开两个手机画面")
                if mode == "tracking":
                    if not self.stereo_path.exists():
                        raise RuntimeError("尚无 stereo_calibration.json，请先采集双摄标定棋盘对")
                    record = json.loads(self.stereo_path.read_text(encoding="utf-8"))
                    size = tuple(int(v) for v in record["image_size"])
                    w, h = self.workers[1].grabber.width, self.workers[1].grabber.height
                    if size != (w, h):
                        raise RuntimeError(f"标定分辨率{size}与相机{w}x{h}不一致")
                    self.calibrations = {
                        1: CameraCalibration(np.asarray(record["camera1"]["camera_matrix"], float), np.asarray(record["camera1"]["distortion_coefficients"], float).reshape(-1, 1), size, float(record.get("rms_error_px")), str(self.stereo_path), True),
                        2: CameraCalibration(np.asarray(record["camera2"]["camera_matrix"], float), np.asarray(record["camera2"]["distortion_coefficients"], float).reshape(-1, 1), size, float(record.get("rms_error_px")), str(self.stereo_path), True),
                    }
                    selected = {key: self.targets[key] for key in self.active_targets}
                    self.trackers = {index: MultiTargetPoseTracker(selected, cal.camera_matrix, cal.distortion_coefficients, FilterSettings(enabled=self.filter_enabled)) for index, cal in self.calibrations.items()}
                    self.rotation12 = np.asarray(record["R_camera1_to_camera2"], dtype=np.float64).reshape(3, 3)
                    self.translation12_m = np.asarray(record["t_camera1_to_camera2_m"], dtype=np.float64).reshape(3)
                    self.joint_solvers = {key: self._make_joint_solver_locked(key) for key in self.active_targets}
                    self.observations = {}; self.fused_world = {}; self.fusion_reasons = {}
                    self._reset_stability_locked()
                    self.stereo_rms = float(record.get("rms_error_px")); self.stereo_frames = int(record.get("frames_used", 0))
                else:
                    self.trackers = {}; self.observations = {}; self.joint_solvers = {}; self.fused_world = {}; self.fusion_reasons = {}
                    self._reset_stability_locked(); self._close_recorder_locked()
                if mode == "calibration":
                    self.calibration_pairs.clear(); self.calibration_live = {}
                self.mode = mode; self.error = None
            return self.status()

    def set_targets(self, keys: list[str]) -> dict[str, Any]:
        normalized = [str(k).upper() for k in keys]
        if not normalized or any(k not in self.targets for k in normalized) or len(normalized) != len(set(normalized)):
            raise ValueError("invalid target list")
        with self.lock:
            if self.recorder is not None:
                raise RuntimeError("stop recording before changing targets")
            self.active_targets = normalized
            if self.mode == "tracking":
                selected = {key: self.targets[key] for key in normalized}
                self.trackers = {index: MultiTargetPoseTracker(selected, cal.camera_matrix, cal.distortion_coefficients, FilterSettings(enabled=self.filter_enabled)) for index, cal in self.calibrations.items()}
                self.joint_solvers = {key: self._make_joint_solver_locked(key) for key in normalized}
                self.observations = {}; self.fused_world = {}; self.fusion_reasons = {}; self._reset_stability_locked()
        return self.status()

    def set_filter(self, enabled: bool) -> dict[str, Any]:
        with self.lock:
            self.filter_enabled = bool(enabled)
            for tracker in self.trackers.values(): tracker.set_filter_enabled(self.filter_enabled)
        return self.status()

    def configure_calibration(self, payload: dict[str, Any]) -> dict[str, Any]:
        columns, rows, square = int(payload.get("columns", 9)), int(payload.get("rows", 6)), float(payload.get("square_mm", 25.0))
        if not (3 <= columns <= 20 and 3 <= rows <= 20 and 2 <= square <= 200): raise ValueError("invalid checkerboard parameters")
        with self.lock:
            self.board_columns, self.board_rows, self.board_square_mm = columns, rows, square
            self.calibration_pairs.clear()
        return self.status()

    def capture_pair(self) -> dict[str, Any]:
        with self.lock:
            if self.mode != "calibration": raise RuntimeError("not in calibration mode")
            one, two = self.calibration_live.get(1), self.calibration_live.get(2)
            if not one or not two or not one["found"] or not two["found"]: raise RuntimeError("两个手机必须同时识别完整棋盘")
            if one["image_size"] != two["image_size"]: raise ValueError("two cameras have different image sizes")
            self.calibration_pairs.append((one["corners"].copy(), two["corners"].copy(), abs(one["timestamp_s"] - two["timestamp_s"]) * 1000.0))
            self.calibration_image_size = one["image_size"]
            if len(self.calibration_pairs) > 40: self.calibration_pairs.pop(0)
        return self.status()

    def reset_calibration(self) -> dict[str, Any]:
        with self.lock: self.calibration_pairs.clear(); self.calibration_image_size = None
        return self.status()

    def run_calibration(self) -> dict[str, Any]:
        with self.lock:
            pairs = list(self.calibration_pairs); size = self.calibration_image_size; cols, rows, sq = self.board_columns, self.board_rows, self.board_square_mm
        if size is None or len(pairs) < 10: raise RuntimeError("至少采集10对棋盘，推荐15–25对")
        grid = object_grid(cols, rows, sq / 1000.0)
        objects = [grid.copy() for _ in pairs]
        points1, points2 = [p[0] for p in pairs], [p[1] for p in pairs]
        ok1, k1, d1, _, _ = cv2.calibrateCamera(objects, points1, size, None, None)
        ok2, k2, d2, _, _ = cv2.calibrateCamera(objects, points2, size, None, None)
        if not ok1 or not ok2:
            raise RuntimeError("single-camera intrinsic initialization failed; check chessboard coverage")
        rms, k1, d1, k2, d2, R, T, E, F = cv2.stereoCalibrate(
            objects, points1, points2, k1, d1, k2, d2, size,
            flags=cv2.CALIB_USE_INTRINSIC_GUESS,
        )
        record = {"image_size": list(size), "rms_error_px": float(rms), "frames_used": len(pairs), "pattern_inner_corners": [cols, rows], "square_size_m": sq / 1000.0, "camera1": {"camera_matrix": k1.tolist(), "distortion_coefficients": d1.reshape(-1).tolist()}, "camera2": {"camera_matrix": k2.tolist(), "distortion_coefficients": d2.reshape(-1).tolist()}, "R_camera1_to_camera2": R.tolist(), "t_camera1_to_camera2_m": T.reshape(-1).tolist(), "convention": "p_camera2 = R * p_camera1 + t"}
        self.stereo_path.parent.mkdir(parents=True, exist_ok=True); self.stereo_path.write_text(json.dumps(record, indent=2), encoding="utf-8")
        with self.lock: self.stereo_rms = float(rms); self.stereo_frames = len(pairs); self.calibration_pairs.clear()
        return self.status()

    def on_observation(self, observation: StereoObservation) -> None:
        with self.lock:
            self.observations[observation.camera_index] = observation
            if observation.camera_index == 1:
                # Camera 1 is the timing master. Fuse its new frame with the
                # latest Camera 2 frame and add one stability sample per pair.
                self._update_fusion_locked(record_sample=True)
            self._fps_frames += 1; now = time.perf_counter()
            if now - self._fps_since >= 0.5:
                self.processed_fps = self._fps_frames / (now - self._fps_since); self._fps_frames = 0; self._fps_since = now
            if observation.camera_index == 1 and self.recorder is not None:
                obs1 = observation; obs2 = self.observations.get(2)
                world1, world2, comparisons = self._world_snapshot_locked()
                self.recorder.write(obs1, obs2, tuple(self.active_targets), self.filter_enabled, world1, world2, comparisons, self.fused_world)
                self.record_frames += 1

    def _update_fusion_locked(self, record_sample: bool) -> None:
        if self.mode != "tracking" or self.rotation12 is None or self.translation12_m is None:
            return
        obs1, obs2 = self.observations.get(1), self.observations.get(2)
        for key in self.active_targets:
            result1 = obs1.results.get(key) if obs1 is not None else None
            result2 = obs2.results.get(key) if obs2 is not None else None
            if result1 is None or result2 is None:
                self.fused_world.pop(key, None); self.fusion_reasons[key] = "等待两路都收到目标画面"; continue
            if not result1.valid or not result2.valid or result1.raw is None or result2.raw is None:
                self.fused_world.pop(key, None); self.fusion_reasons[key] = "需要两路同时得到有效的单目标 PnP"; continue
            solver = self.joint_solvers.get(key)
            if solver is None:
                self.fused_world.pop(key, None); self.fusion_reasons[key] = "联合求解器尚未初始化"; continue
            raw1, raw2 = result1.raw, result2.raw
            rotation_world2 = self.rotation12.T @ raw2.rotation_matrix
            translation_world2 = self.rotation12.T @ (raw2.translation_m - self.translation12_m)
            joint = solver.solve(
                obs1.detections if obs1 is not None else (),
                obs2.detections if obs2 is not None else (),
                ((raw1.rotation_matrix, raw1.translation_m), (rotation_world2, translation_world2)),
            )
            if joint is None:
                self.fused_world.pop(key, None); self.fusion_reasons[key] = "联合重投影未通过，请检查标定与两路可见标记"; continue
            fused = {
                "raw_position_m": joint.translation_m.tolist(),
                "raw_quaternion_xyzw": joint.quaternion_xyzw.tolist(),
                "raw_rpy_deg": joint.euler_xyz_deg.tolist(),
                "reprojection_rmse_px": joint.reprojection_rmse_px,
                "reprojection_max_px": joint.reprojection_max_px,
                "cam1_rmse_px": joint.cam1_rmse_px,
                "cam2_rmse_px": joint.cam2_rmse_px,
                "cam1_corners": joint.cam1_corners,
                "cam2_corners": joint.cam2_corners,
                "iterations": joint.iterations,
                "initializations": 2,
            }
            self.fused_world[key] = fused; self.fusion_reasons.pop(key, None)
            if record_sample:
                buckets = self.stability_samples[key]
                buckets["cam1"].append((raw1.translation_m.copy(), raw1.quaternion_xyzw.copy()))
                buckets["cam2"].append((translation_world2.copy(), quaternion_from_matrix(rotation_world2).copy()))
                buckets["fused"].append((joint.translation_m.copy(), joint.quaternion_xyzw.copy()))

    def _world_snapshot_locked(self) -> tuple[dict[str, Any], dict[str, Any], dict[str, dict[str, Any]]]:
        obs1, obs2 = self.observations.get(1), self.observations.get(2)
        try:
            record = json.loads(self.stereo_path.read_text(encoding="utf-8"))
            R12 = np.asarray(record["R_camera1_to_camera2"], dtype=float)
            t12 = np.asarray(record["t_camera1_to_camera2_m"], dtype=float).reshape(3)
            Rw = R12.T; tw = -Rw @ t12
        except Exception:
            Rw = np.eye(3); tw = np.zeros(3)
        def make_world(obs: StereoObservation | None, index: int) -> dict[str, Any]:
            output: dict[str, Any] = {"results": {}, "world": {}}
            if obs is None: return output
            for key, result in obs.results.items():
                output["results"][key] = result
                if result.valid and result.raw is not None and result.displayed is not None:
                    shown = result.displayed
                    raw = result.raw
                    Rraw = raw.rotation_matrix if index == 1 else Rw @ raw.rotation_matrix
                    traw = raw.translation_m if index == 1 else Rw @ raw.translation_m + tw
                    Rf = shown.rotation_matrix if index == 1 else Rw @ shown.rotation_matrix
                    tf = shown.translation_m if index == 1 else Rw @ shown.translation_m + tw
                    output["world"][key] = {"raw_position_m": traw.tolist(), "raw_quaternion_xyzw": quaternion_from_matrix(Rraw).tolist(), "raw_rpy_deg": euler_xyz_deg_from_matrix(Rraw).tolist(), "filtered_position_m": tf.tolist(), "filtered_quaternion_xyzw": quaternion_from_matrix(Rf).tolist(), "filtered_rpy_deg": euler_xyz_deg_from_matrix(Rf).tolist()}
            return output
        w1, w2 = make_world(obs1, 1), make_world(obs2, 2)
        comparisons: dict[str, dict[str, Any]] = {}
        for key in self.active_targets:
            p1, p2 = w1["world"].get(key), w2["world"].get(key)
            if p1 and p2:
                q1, q2 = np.asarray(p1["raw_quaternion_xyzw"]), np.asarray(p2["raw_quaternion_xyzw"])
                delta = float(np.linalg.norm(np.asarray(p1["raw_position_m"]) - np.asarray(p2["raw_position_m"])) * 1000.0)
                comparisons[key] = {"delta_position_mm": delta, "delta_rotation_deg": float(np.degrees(2 * np.arccos(np.clip(abs(np.dot(q1, q2)), 0, 1))))}
        return w1, w2, comparisons

    def start_recording(self, label: str) -> dict[str, Any]:
        with self.lock:
            if self.mode != "tracking": raise RuntimeError("start tracking first")
            if self.recorder is not None: raise RuntimeError("already recording")
            safe = "".join(c for c in label if c.isalnum() or c in "-_" )[:36] or "stereo"
            path = self.root / "logs" / f"stereo_{time.strftime('%Y%m%d_%H%M%S')}_{safe}.csv"
            self.recorder = StereoCsvLogger(path, tuple(self.active_targets)); self.recorder.open(); self.record_path = str(path.relative_to(self.root)); self.record_frames = 0
        return self.status()

    def _close_recorder_locked(self) -> None:
        if self.recorder is not None: self.recorder.close()
        self.recorder = None; self.record_path = None; self.record_frames = 0

    def stop_recording(self) -> dict[str, Any]:
        with self.lock:
            old = self.record_path; self._close_recorder_locked()
        result = self.status(); result["last_record_path"] = old; return result

    def _camera_world_pose_locked(self, index: int) -> tuple[np.ndarray, np.ndarray] | None:
        if index == 1:
            return np.eye(3, dtype=np.float64), np.zeros(3, dtype=np.float64)
        if index == 2 and self.rotation12 is not None and self.translation12_m is not None:
            rotation_world_from_camera = self.rotation12.T
            return rotation_world_from_camera, -rotation_world_from_camera @ self.translation12_m
        return None

    def _scene_description_locked(self) -> dict[str, Any]:
        cameras: dict[str, Any] = {}
        for index in (1, 2):
            pose = self._camera_world_pose_locked(index)
            if pose is not None:
                rotation, translation = pose
                cameras[str(index)] = {
                    "position_m": translation.tolist(),
                    "rotation_world_from_camera": rotation.tolist(),
                }
        targets: dict[str, Any] = {}
        for key in self.active_targets:
            target = self.targets[key]
            all_corners = target.all_corners_in_target()
            margin = 0.006
            left, right = float(all_corners[:, 0].min()) - margin, float(all_corners[:, 0].max()) + margin
            top, bottom = float(all_corners[:, 1].min()) - margin, float(all_corners[:, 1].max()) + margin
            targets[key] = {
                "name": target.name,
                "board_corners_m": [[left, top, 0.0], [right, top, 0.0], [right, bottom, 0.0], [left, bottom, 0.0]],
                "markers": [
                    {"id": marker.marker_id, "corners_m": target.corners_in_target(marker).tolist()}
                    for marker in target.markers
                ],
            }
        return {
            "world_frame": "Camera 1 optical center; +X right, +Y down, +Z forward",
            "length_unit": "m",
            "cameras": cameras,
            "targets": targets,
        }

    def status(self) -> dict[str, Any]:
        with self.lock:
            obs1, obs2 = self.observations.get(1), self.observations.get(2)
            w1, w2, comparisons = self._world_snapshot_locked()
            cameras = {}
            for index, worker in self.workers.items():
                g = worker.grabber
                cameras[str(index)] = {"url": self.source_urls.get(index), "width": g.width, "height": g.height, "frame_id": worker.last_frame_id, "time_s": worker.last_frame_time_s, "connected": bool(g.http_connected), "reconnecting": bool(g.http_reconnecting), "reconnects": int(g.http_reconnect_count)}
            targets: dict[str, Any] = {}
            for key in self.active_targets:
                r1 = obs1.results.get(key) if obs1 else None; r2 = obs2.results.get(key) if obs2 else None
                fused = self.fused_world.get(key)
                fused_status = {"valid": True, **fused} if fused is not None else {"valid": False, "reason": self.fusion_reasons.get(key, "两路有效追踪后自动开始联合估计")}
                targets[key] = {"cam1": self._pose_status(r1, w1["world"].get(key)), "cam2_world": self._pose_status(r2, w2["world"].get(key)), "delta_position_mm": comparisons.get(key, {}).get("delta_position_mm"), "delta_rotation_deg": comparisons.get(key, {}).get("delta_rotation_deg"), "fused": fused_status}
            skew = abs(obs1.timestamp_s - obs2.timestamp_s) * 1000.0 if obs1 and obs2 else None
            stability = {
                key: {method: summarize_raw_stability(list(self.stability_samples[key][method])) for method in ("cam1", "cam2", "fused")}
                for key in self.active_targets
            } if self.mode == "tracking" else {}
            return {"active": len(self.workers) == 2, "mode": self.mode, "error": self.error, "active_targets": list(self.active_targets), "filter_enabled": self.filter_enabled, "processed_fps": self.processed_fps, "processing_ms": self.processing_ms, "cameras": cameras, "skew_ms": skew, "targets": targets, "stability": stability, "scene": self._scene_description_locked(), "calibration": {"found1": self.calibration_live.get(1, {}).get("found", False), "found2": self.calibration_live.get(2, {}).get("found", False), "captured": len(self.calibration_pairs), "stereo_saved": self.stereo_path.exists(), "rms_px": self.stereo_rms, "frames": self.stereo_frames}, "recording": {"active": self.recorder is not None, "path": self.record_path, "frames": self.record_frames}}

    @staticmethod
    def _pose_status(result: PoseResult | None, world: dict[str, Any] | None) -> dict[str, Any]:
        if result is None: return {"valid": False, "reason": "waiting for camera frame"}
        output = {"valid": bool(result.valid and world), "reason": result.reason, "visible_ids": list(result.visible_marker_ids)}
        if result.valid and result.raw is not None and world:
            output.update({"raw_position_m": world["raw_position_m"], "raw_quaternion_xyzw": world["raw_quaternion_xyzw"], "raw_rpy_deg": world["raw_rpy_deg"], "filtered_position_m": world["filtered_position_m"], "filtered_quaternion_xyzw": world["filtered_quaternion_xyzw"], "corner_count": result.raw.used_corner_count, "rmse_px": result.raw.reprojection_rmse_px})
        return output

    def shutdown(self) -> None:
        with self.control_lock: self.stop_locked()
