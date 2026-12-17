"""USB camera capture, calibration records and timestamped frame delivery."""

from __future__ import annotations

import http.client
import json
import os
import socket
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from urllib.parse import urlparse

import cv2
import numpy as np


@dataclass(frozen=True)
class CameraCalibration:
    camera_matrix: np.ndarray
    distortion_coefficients: np.ndarray
    image_size: tuple[int, int] | None
    rms_error_px: float | None
    source: str
    calibrated: bool

    @staticmethod
    def approximate(width: int, height: int) -> "CameraCalibration":
        focal = 0.85 * float(max(width, height))
        matrix = np.array(
            [[focal, 0.0, (width - 1) / 2.0], [0.0, focal, (height - 1) / 2.0], [0.0, 0.0, 1.0]],
            dtype=np.float64,
        )
        return CameraCalibration(
            camera_matrix=matrix,
            distortion_coefficients=np.zeros((5, 1), dtype=np.float64),
            image_size=(int(width), int(height)),
            rms_error_px=None,
            source="approximate pinhole (not calibrated)",
            calibrated=False,
        )

    @staticmethod
    def load(path: str | Path, expected_size: tuple[int, int] | None = None) -> "CameraCalibration":
        calibration_path = Path(path)
        with calibration_path.open("r", encoding="utf-8") as stream:
            raw = json.load(stream)
        matrix = np.asarray(raw["camera_matrix"], dtype=np.float64).reshape(3, 3)
        distortion = np.asarray(raw["distortion_coefficients"], dtype=np.float64).reshape(-1, 1)
        size_raw = raw.get("image_size", raw.get("resolution"))
        image_size = (int(size_raw[0]), int(size_raw[1])) if size_raw is not None else None
        if expected_size is not None and image_size is not None and tuple(image_size) != tuple(expected_size):
            raise ValueError(
                f"calibration is for {image_size[0]}x{image_size[1]}, "
                f"but camera supplied {expected_size[0]}x{expected_size[1]}"
            )
        return CameraCalibration(
            camera_matrix=matrix,
            distortion_coefficients=distortion,
            image_size=image_size,
            rms_error_px=float(raw["rms_error_px"]) if raw.get("rms_error_px") is not None else None,
            source=str(calibration_path),
            calibrated=True,
        )


@dataclass(frozen=True)
class FramePacket:
    frame_id: int
    timestamp_s: float
    frame: np.ndarray
    # Audit metadata. Defaults preserve existing construction in tests and
    # callers. On HTTP MJPEG timestamp_s is the PC-side decode completion
    # time, not the phone sensor exposure timestamp.
    source_read_s: float = 0.0
    jpeg_decode_s: float = 0.0
    arrival_interval_s: float = 0.0


class FrameGrabber:
    """Continuously retain only the newest camera frame to bound latency."""

    def __init__(
        self,
        source: int | str = 0,
        width: int = 1280,
        height: int = 720,
        fps: float = 30.0,
        fourcc: str = "MJPG",
    ) -> None:
        self.source = source
        self.is_network_stream = isinstance(source, str) and "://" in source
        parsed = urlparse(str(source)) if self.is_network_stream else None
        # Direct HTTP multipart parsing avoids FFmpeg's demux/decode buffering.
        # Other network schemes such as RTSP keep the FFmpeg fallback below.
        self.is_http_mjpeg = parsed is not None and parsed.scheme == "http" and bool(parsed.netloc)
        self.cap: cv2.VideoCapture | None = None
        self._http_connection: http.client.HTTPConnection | None = None
        self._condition = threading.Condition()
        self._latest: FramePacket | None = None
        self._running = True
        self._reader_error: str | None = None
        self._stop_event = threading.Event()
        self._http_connected = False
        self._http_reconnecting = False
        self._http_reconnect_count = 0
        if self.is_http_mjpeg:
            self.width = 0
            self.height = 0
            self.actual_fps = 0.0
            self._thread = threading.Thread(target=self._http_mjpeg_reader, name="http-mjpeg-grabber", daemon=True)
            self._thread.start()
            deadline = time.perf_counter() + 5.0
            with self._condition:
                while self._latest is None and self._reader_error is None and self._running:
                    remaining = deadline - time.perf_counter()
                    if remaining <= 0.0:
                        self._reader_error = "timed out waiting for first MJPEG frame"
                        break
                    self._condition.wait(remaining)
            if self._latest is None:
                error = self._reader_error or "MJPEG stream opened but supplied no frames"
                self.close()
                raise RuntimeError(error)
            self.width = int(self._latest.frame.shape[1])
            self.height = int(self._latest.frame.shape[0])
            return
        if self.is_network_stream:
            self.cap = cv2.VideoCapture(str(source), cv2.CAP_FFMPEG)
        else:
            backend = cv2.CAP_DSHOW if os.name == "nt" else cv2.CAP_ANY
            self.cap = cv2.VideoCapture(int(source), backend)
        if not self.cap.isOpened():
            self.cap.release()
            label = f"network stream {source}" if self.is_network_stream else f"USB camera index {source}"
            raise RuntimeError(f"could not open {label}")
        if not self.is_network_stream:
            self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, float(width))
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, float(height))
            self.cap.set(cv2.CAP_PROP_FPS, float(fps))
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1.0)
        self.width = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        self.height = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        self.actual_fps = float(self.cap.get(cv2.CAP_PROP_FPS))
        self._thread = threading.Thread(target=self._reader, name="usb-camera-grabber", daemon=True)
        self._thread.start()

    @property
    def reader_error(self) -> str | None:
        with self._condition:
            return self._reader_error

    @property
    def http_connected(self) -> bool:
        with self._condition:
            return self._http_connected

    @property
    def http_reconnecting(self) -> bool:
        with self._condition:
            return self._http_reconnecting

    @property
    def http_reconnect_count(self) -> int:
        with self._condition:
            return self._http_reconnect_count

    def _reader(self) -> None:
        frame_id = 0
        failures = 0
        previous_arrival_s: float | None = None
        while self._running:
            read_start_s = time.perf_counter()
            try:
                ok, frame = self.cap.read()
                read_s = time.perf_counter() - read_start_s
            except cv2.error as error:
                with self._condition:
                    self._reader_error = f"capture backend stopped: {error}"
                    self._condition.notify_all()
                return
            if not ok:
                failures += 1
                if failures >= 10:
                    with self._condition:
                        self._reader_error = "camera returned 10 consecutive read failures"
                        self._condition.notify_all()
                    return
                time.sleep(0.005)
                continue
            failures = 0
            frame_id += 1
            arrival_s = time.perf_counter()
            interval_s = 0.0 if previous_arrival_s is None else arrival_s - previous_arrival_s
            previous_arrival_s = arrival_s
            packet = FramePacket(frame_id, arrival_s, frame, read_s, 0.0, interval_s)
            with self._condition:
                self._latest = packet
                self._condition.notify_all()

    def _http_mjpeg_reader(self) -> None:
        """Read multipart MJPEG directly and decode only complete JPEG frames."""
        parsed = urlparse(str(self.source))
        request_path = parsed.path or "/"
        if parsed.query:
            request_path += "?" + parsed.query
        frame_id = 0
        received_frame = False
        retry_delay_s = 0.20
        previous_arrival_s: float | None = None
        while self._running:
            connection: http.client.HTTPConnection | None = None
            try:
                connection = http.client.HTTPConnection(parsed.hostname, parsed.port or 80, timeout=4.0)
                self._http_connection = connection
                connection.request(
                    "GET",
                    request_path,
                    headers={
                        "Accept": "multipart/x-mixed-replace, */*",
                        "Connection": "close",
                        "Cache-Control": "no-cache",
                    },
                )
                response = connection.getresponse()
                if response.status != 200:
                    raise RuntimeError(f"MJPEG server returned HTTP {response.status} {response.reason}")
                buffer = bytearray()
                pending_transport_read_s = 0.0
                pending_jpeg_decode_s = 0.0
                while self._running:
                    read_start_s = time.perf_counter()
                    chunk = response.read(4096)
                    pending_transport_read_s += time.perf_counter() - read_start_s
                    if not chunk:
                        raise RuntimeError("MJPEG server closed the stream")
                    buffer.extend(chunk)
                    while self._running:
                        start = buffer.find(b"\xff\xd8")
                        if start < 0:
                            # Keep one byte in case an SOI marker straddles chunks.
                            if len(buffer) > 1:
                                del buffer[:-1]
                            break
                        if start:
                            del buffer[:start]
                        end = buffer.find(b"\xff\xd9", 2)
                        if end < 0:
                            if len(buffer) > 12_000_000:
                                raise RuntimeError("MJPEG frame exceeds 12 MB without JPEG end marker")
                            break
                        jpeg = bytes(buffer[: end + 2])
                        del buffer[: end + 2]
                        decode_start_s = time.perf_counter()
                        frame = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
                        pending_jpeg_decode_s += time.perf_counter() - decode_start_s
                        if frame is None:
                            continue
                        frame_id += 1
                        received_frame = True
                        retry_delay_s = 0.20
                        arrival_s = time.perf_counter()
                        interval_s = 0.0 if previous_arrival_s is None else arrival_s - previous_arrival_s
                        previous_arrival_s = arrival_s
                        packet = FramePacket(
                            frame_id, arrival_s, frame,
                            pending_transport_read_s, pending_jpeg_decode_s, interval_s,
                        )
                        pending_transport_read_s = 0.0
                        pending_jpeg_decode_s = 0.0
                        with self._condition:
                            self._latest = packet
                            self.width = int(frame.shape[1])
                            self.height = int(frame.shape[0])
                            self._http_connected = True
                            self._http_reconnecting = False
                            self._reader_error = None
                            self._condition.notify_all()
            except (OSError, http.client.HTTPException, RuntimeError, ValueError) as error:
                if not self._running:
                    break
                with self._condition:
                    self._http_connected = False
                    if not received_frame:
                        self._reader_error = f"MJPEG connection failed: {error}"
                        self._condition.notify_all()
                if not received_frame:
                    break
                with self._condition:
                    self._http_reconnecting = True
                    self._http_reconnect_count += 1
                    self._condition.notify_all()
            finally:
                if self._http_connection is connection:
                    self._http_connection = None
                if connection is not None:
                    try:
                        connection.close()
                    except OSError:
                        pass
            if self._running and received_frame and self._stop_event.wait(retry_delay_s):
                break
            retry_delay_s = min(retry_delay_s * 2.0, 2.0)

    def get_latest(self, after_frame_id: int = -1, timeout_s: float = 1.0) -> FramePacket | None:
        deadline = time.perf_counter() + timeout_s
        with self._condition:
            while self._running and (self._latest is None or self._latest.frame_id <= after_frame_id):
                remaining = deadline - time.perf_counter()
                if remaining <= 0.0:
                    return None
                self._condition.wait(remaining)
            return None if self._latest is None else self._latest

    def close(self) -> None:
        self._running = False
        self._stop_event.set()
        with self._condition:
            self._condition.notify_all()
        if self._http_connection is not None:
            try:
                raw_socket = self._http_connection.sock
                if raw_socket is not None:
                    raw_socket.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                self._http_connection.close()
            except OSError:
                pass
        if self.cap is not None:
            self.cap.release()
        if self._thread.is_alive():
            self._thread.join(timeout=1.0)

    def __enter__(self) -> "FrameGrabber":
        return self

    def __exit__(self, *_: object) -> None:
        self.close()
