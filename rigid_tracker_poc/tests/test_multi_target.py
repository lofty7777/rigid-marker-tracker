from __future__ import annotations

import csv
import json
import shutil
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np
import pytest
from rigid_tracker.camera_io import FrameGrabber

from rigid_tracker.filtering import FilterSettings
from rigid_tracker.geometry import rotation_angle_deg, rotation_from_rpy_deg
from rigid_tracker.calibration_utils import object_grid
from rigid_tracker.logging_io import MultiTargetCsvLogger, multi_target_columns
from rigid_tracker.markers import MarkerDetector
from rigid_tracker.multi_target import MultiTargetPoseTracker, validate_targets
from rigid_tracker.printable import render_target_board
from rigid_tracker.targets import load_target
from rigid_tracker import stereo_runtime
from rigid_tracker.stereo_runtime import StereoTrackerRuntime
from rigid_tracker.stereo_fusion import JointBoardPoseSolver


K = np.array([[850.0, 0.0, 640.0], [0.0, 850.0, 360.0], [0.0, 0.0, 1.0]], dtype=np.float64)
D = np.zeros((5, 1), dtype=np.float64)
ALL_IDS = (10, 11, 12, 13, 20, 21, 22, 23)


def test_stereo_detects_two_ip_aliases_of_one_phone(monkeypatch):
    monkeypatch.setattr(stereo_runtime, "_mac_for_ipv4", lambda host: {"192.168.31.88": "0e:cb:00:1a:14:56", "192.168.31.145": "0e:cb:00:1a:14:56", "192.168.31.35": "20:0b:cf:42:6e:85"}[host])
    assert stereo_runtime._urls_share_physical_device("http://192.168.31.88:8080/video", "http://192.168.31.145:8080/video")
    assert not stereo_runtime._urls_share_physical_device("http://192.168.31.145:8080/video", "http://192.168.31.35:8080/video")
    assert not stereo_runtime._urls_share_physical_device("http://127.0.0.1:9001/video", "http://127.0.0.1:9002/video")


def test_joint_solver_recovers_one_board_pose_from_both_views():
    from rigid_tracker.models import MarkerDetection

    target = _configs()["A"]
    rotation_world = rotation_from_rpy_deg(14.0, -21.0, 27.0)
    translation_world = np.array([0.045, -0.025, 0.73])
    rotation12 = rotation_from_rpy_deg(-2.0, 4.0, -7.0)
    translation12 = np.array([-0.072, 0.012, 0.018])
    detections1, detections2 = [], []
    for marker in target.markers:
        corners = target.corners_in_target(marker)
        world = corners @ rotation_world.T + translation_world
        camera2 = world @ rotation12.T + translation12
        rvec1, _ = cv2.Rodrigues(rotation_world)
        rvec2, _ = cv2.Rodrigues(rotation12 @ rotation_world)
        pixels1, _ = cv2.projectPoints(corners, rvec1, translation_world, K, D)
        pixels2, _ = cv2.projectPoints(corners, rvec2, rotation12 @ translation_world + translation12, K, D)
        detections1.append(MarkerDetection(marker.marker_id, pixels1.reshape(4, 2).astype(np.float32)))
        detections2.append(MarkerDetection(marker.marker_id, pixels2.reshape(4, 2).astype(np.float32)))
    solver = JointBoardPoseSolver(target, K, D, K, D, rotation12, translation12)
    result = solver.solve(
        detections1, detections2,
        ((rotation_from_rpy_deg(12.0, -19.0, 25.0), translation_world + [0.004, -0.002, 0.006]),
         (rotation_from_rpy_deg(15.0, -22.0, 29.0), translation_world + [-0.003, 0.002, -0.005])),
    )
    assert result is not None
    np.testing.assert_allclose(result.translation_m, translation_world, atol=2e-6)
    assert rotation_angle_deg(result.rotation_matrix, rotation_world) < 2e-4
    assert result.reprojection_rmse_px < 1e-3
    assert result.cam1_corners == result.cam2_corners == 16


def _configs():
    root = Path(__file__).parents[1]
    return {"A": load_target(root / "configs" / "demo_target.json"), "B": load_target(root / "configs" / "demo_target_b.json")}


def composite(poses):
    output = np.full((720, 1280, 3), 230, dtype=np.uint8)
    for target, rotation, translation in poses:
        board = render_target_board(target)
        h, w = board.texture.shape[:2]
        us = np.array([0.0, w - 1.0, w - 1.0, 0.0])
        vs = np.array([0.0, 0.0, h - 1.0, h - 1.0])
        xs = board.left_bound_m + us / board.pixels_per_meter
        ys = board.top_bound_m + vs / board.pixels_per_meter
        points = np.column_stack([xs, ys, np.zeros(4)]) @ rotation.T + translation
        pixels = (K @ points.T).T
        pixels = pixels[:, :2] / pixels[:, 2:3]
        homography = cv2.getPerspectiveTransform(np.column_stack([us, vs]).astype(np.float32), pixels.astype(np.float32))
        texture = cv2.warpPerspective(board.texture, homography, (1280, 720))
        mask = cv2.warpPerspective(np.full((h, w), 255, np.uint8), homography, (1280, 720))
        output[mask > 240] = texture[mask > 240]
    return output


def test_target_configs_are_disjoint_and_b_uses_new_ids():
    targets = _configs()
    validate_targets(targets)
    assert targets["A"].marker_ids == (10, 11, 12, 13)
    assert targets["B"].marker_ids == (20, 21, 22, 23)
    broken = {"A": targets["A"], "B": load_target(Path(__file__).parents[1] / "configs" / "demo_target.json")}
    with pytest.raises(ValueError, match="assigned to both"):
        validate_targets(broken)


def test_one_frame_recovers_two_independent_target_poses():
    targets = _configs()
    pose_a = (targets["A"], rotation_from_rpy_deg(0, 0, -5), np.array([-0.11, 0.0, 0.65]))
    pose_b = (targets["B"], rotation_from_rpy_deg(2, -3, 7), np.array([0.11, 0.0, 0.68]))
    frame = composite([pose_a, pose_b])
    detection = MarkerDetector(targets["A"].dictionary_name).detect(frame, ALL_IDS)
    assert [item.marker_id for item in detection.detections] == list(ALL_IDS)
    tracker = MultiTargetPoseTracker(targets, K, D, FilterSettings(enabled=False))
    results = tracker.estimate(["A", "B"], detection.detections, 1.0)
    for key, truth in (("A", pose_a), ("B", pose_b)):
        result = results[key]
        assert result.valid and result.raw is not None
        assert result.raw.used_marker_ids == targets[key].marker_ids
        assert result.raw.used_corner_count == 16
        assert np.linalg.norm(result.raw.translation_m - truth[2]) < 0.003
        assert rotation_angle_deg(result.raw.rotation_matrix, truth[1]) < 1.0
        assert result.raw.reprojection_rmse_px < 0.8


def test_losing_a_does_not_reset_or_invalidate_b():
    targets = _configs()
    detector = MarkerDetector(targets["A"].dictionary_name)
    pose_b = (targets["B"], rotation_from_rpy_deg(2, -3, 7), np.array([0.11, 0.0, 0.68]))
    pose_a0 = (targets["A"], rotation_from_rpy_deg(0, 0, -5), np.array([-0.11, 0.0, 0.65]))
    pose_a1 = (targets["A"], rotation_from_rpy_deg(4, -2, 8), np.array([-0.07, 0.02, 0.67]))
    frame0 = composite([pose_a0, pose_b])
    frame1 = composite([pose_a1, pose_b])
    detections0 = detector.detect(frame0, ALL_IDS).detections
    detections1 = detector.detect(frame1, ALL_IDS).detections
    tracker = MultiTargetPoseTracker(targets, K, D, FilterSettings(enabled=False))
    result0 = tracker.estimate(["A", "B"], detections0, 1.0)
    result1 = tracker.estimate(["A", "B"], detections1, 1.033)
    assert result1["A"].valid and result1["B"].valid
    assert np.linalg.norm(result1["A"].raw.translation_m - result0["A"].raw.translation_m) > 0.02
    assert np.linalg.norm(result1["B"].raw.translation_m - result0["B"].raw.translation_m) < 2e-5
    assert rotation_angle_deg(result1["B"].raw.rotation_matrix, result0["B"].raw.rotation_matrix) < 0.01
    only_b = [item for item in detections1 if item.marker_id >= 20]
    result_lost = tracker.estimate(["A", "B"], only_b, 1.066)
    assert not result_lost["A"].valid and result_lost["A"].visible_marker_ids == ()
    assert result_lost["B"].valid
    result_recovered = tracker.estimate(["A", "B"], detections1, 1.1)
    assert result_recovered["A"].valid and result_recovered["B"].valid


def test_multi_target_logger_has_fixed_wide_schema(tmp_path):
    targets = _configs()
    frame = composite([(targets["A"], np.eye(3), np.array([-0.11, 0.0, 0.65])), (targets["B"], np.eye(3), np.array([0.11, 0.0, 0.68]))])
    detections = MarkerDetector(targets["A"].dictionary_name).detect(frame, ALL_IDS).detections
    results = MultiTargetPoseTracker(targets, K, D).estimate(["A", "B"], detections, 1.0)
    path = tmp_path / "dual.csv"
    with MultiTargetCsvLogger(path, ("A", "B")) as logger:
        logger.write(1.0, tuple(item.marker_id for item in detections), results, False)
    with path.open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    assert tuple(rows[0].keys()) == tuple(multi_target_columns(("A", "B")))
    assert len(rows) == 1 and rows[0]["a_valid"] == "1" and rows[0]["b_valid"] == "1"
    assert rows[0]["a_used_ids"] == "10 11 12 13"
    assert rows[0]["b_used_ids"] == "20 21 22 23"
    assert float(rows[0]["a_raw_x_m"]) == pytest.approx(-0.11, abs=0.002)
    assert float(rows[0]["b_raw_x_m"]) == pytest.approx(0.11, abs=0.002)


def _start_jpeg_server(jpeg: bytes):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            return

        def do_GET(self):
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=test")
            self.end_headers()
            try:
                while True:
                    self.wfile.write(b"--test\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(jpeg)).encode() + b"\r\n\r\n" + jpeg + b"\r\n")
                    self.wfile.flush()
                    time.sleep(0.033)
            except OSError:
                pass

    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server, f"http://127.0.0.1:{server.server_port}/video"


def test_http_mjpeg_client_reconnects_after_transient_disconnect():
    jpeg_array = np.full((48, 64, 3), 180, dtype=np.uint8)
    ok, encoded = cv2.imencode(".jpg", jpeg_array)
    assert ok
    jpeg = encoded.tobytes()
    connections = []

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            return

        def do_GET(self):
            connections.append(1)
            connection_number = len(connections)
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=test")
            self.end_headers()
            try:
                while True:
                    self.wfile.write(b"--test\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(jpeg)).encode() + b"\r\n\r\n" + jpeg + b"\r\n")
                    self.wfile.flush()
                    if connection_number == 1:
                        return
                    time.sleep(0.02)
            except OSError:
                pass

    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        with FrameGrabber(f"http://127.0.0.1:{server.server_port}/video") as grabber:
            deadline = time.time() + 5
            latest = None
            while time.time() < deadline:
                packet = grabber.get_latest(-1, timeout_s=0.3)
                if packet is not None and packet.frame_id >= 3 and grabber.http_reconnect_count >= 1 and not grabber.http_reconnecting:
                    latest = packet
                    break
            assert latest is not None
            assert latest.frame.shape == (48, 64, 3)
            assert grabber.reader_error is None and grabber.http_connected
            assert len(connections) >= 2
    finally:
        server.shutdown()
        server.server_close()


def test_stereo_runtime_maps_second_camera_to_first_camera_world_and_records(tmp_path):
    targets = _configs()
    project = tmp_path / "project"
    shutil.copytree(Path(__file__).parents[1] / "configs", project / "configs")
    (project / "generated").mkdir()
    rotation = rotation_from_rpy_deg(0, 0, -20)
    translation1 = np.array([-0.11, 0.0, 0.65])
    R12 = np.eye(3)
    t12 = np.array([-0.03, 0.0, 0.0])  # p_camera2 = R12*p_camera1 + t12
    translation2 = R12 @ translation1 + t12
    frame1 = composite([(targets["A"], rotation, translation1)])
    frame2 = composite([(targets["A"], R12 @ rotation, translation2)])
    ok1, jpeg1 = cv2.imencode(".jpg", frame1, [cv2.IMWRITE_JPEG_QUALITY, 95])
    ok2, jpeg2 = cv2.imencode(".jpg", frame2, [cv2.IMWRITE_JPEG_QUALITY, 95])
    assert ok1 and ok2
    calibration = {
        "image_size": [1280, 720],
        "rms_error_px": 0.0,
        "frames_used": 1,
        "camera1": {"camera_matrix": K.tolist(), "distortion_coefficients": D.reshape(-1).tolist()},
        "camera2": {"camera_matrix": K.tolist(), "distortion_coefficients": D.reshape(-1).tolist()},
        "R_camera1_to_camera2": R12.tolist(),
        "t_camera1_to_camera2_m": t12.tolist(),
    }
    (project / "generated/stereo_calibration.json").write_text(json.dumps(calibration), encoding="utf-8")
    server1, url1 = _start_jpeg_server(jpeg1.tobytes())
    server2, url2 = _start_jpeg_server(jpeg2.tobytes())
    runtime = StereoTrackerRuntime(project)
    try:
        runtime.start({"url1": url1, "url2": url2})
        runtime.set_mode("tracking")
        deadline = time.time() + 8
        status = runtime.status()
        while time.time() < deadline:
            status = runtime.status()
            if status["targets"].get("A", {}).get("delta_position_mm") is not None:
                break
            time.sleep(0.1)
        target = status["targets"]["A"]
        assert target["cam1"]["valid"] and target["cam2_world"]["valid"]
        np.testing.assert_allclose(target["cam1"]["raw_position_m"], translation1, atol=0.003)
        np.testing.assert_allclose(target["cam2_world"]["raw_position_m"], translation1, atol=0.003)
        assert target["delta_position_mm"] < 4.0
        assert target["delta_rotation_deg"] < 1.5
        assert target["fused"]["valid"]
        np.testing.assert_allclose(target["fused"]["raw_position_m"], translation1, atol=0.003)
        assert target["fused"]["reprojection_rmse_px"] < 4.0
        assert status["stability"]["A"]["fused"]["samples"] >= 1
        assert status["scene"]["cameras"]["2"]["position_m"] == pytest.approx([0.03, 0.0, 0.0], abs=1e-9)
        runtime.start_recording("selftest")
        deadline = time.time() + 3
        while runtime.status()["recording"]["frames"] < 3 and time.time() < deadline:
            time.sleep(0.05)
        record_path = runtime.record_path
        runtime.stop_recording()
        with (project / record_path).open(newline="", encoding="utf-8") as stream:
            rows = list(csv.reader(stream))
        assert len(rows) >= 4 and all(len(row) == len(rows[0]) for row in rows)
        assert rows[0][0:6] == ["time_cam1_s", "time_cam2_s", "time_skew_ms", "frame_cam1", "frame_cam2", "filter_enabled"]
        assert "target_a_delta_position_mm" in rows[0]
        assert "target_a_fused_valid" in rows[0] and "target_a_fused_reproj_rmse_px" in rows[0]
    finally:
        runtime.shutdown()
        server1.shutdown(); server2.shutdown()
        server1.server_close(); server2.server_close()


def test_stereo_chessboard_pairs_are_jointly_calibrated(tmp_path):
    project = tmp_path / "project"
    shutil.copytree(Path(__file__).parents[1] / "configs", project / "configs")
    runtime = StereoTrackerRuntime(project)
    k1 = np.array([[820.0, 0, 640], [0, 820.0, 360], [0, 0, 1]])
    k2 = np.array([[810.0, 0, 632], [0, 810.0, 365], [0, 0, 1]])
    d = np.zeros(5)
    rotation12 = rotation_from_rpy_deg(1.5, -2.0, 3.0)
    translation12 = np.array([-0.08, 0.01, 0.02])
    grid = object_grid(9, 6, 0.025)
    poses = [
        ((-0.10, -0.05, 0.7), (25, -20, 15)), ((-0.05, 0.0, 0.75), (-20, 25, -20)),
        ((0.05, 0.04, 0.68), (30, 20, 25)), ((0.08, -0.03, 0.82), (-25, -15, 30)),
        ((-0.07, 0.05, 0.9), (15, 30, -25)), ((0.0, -0.04, 0.78), (-30, -20, -15)),
        ((0.06, 0.02, 0.72), (20, -30, 20)), ((-0.03, -0.02, 0.86), (-15, 20, 35)),
        ((0.02, 0.06, 0.8), (28, 18, -30)), ((-0.08, 0.01, 0.73), (-22, 28, 12)),
        ((0.09, -0.01, 0.88), (18, -24, 28)), ((0.0, 0.03, 0.69), (-28, -16, -22)),
    ]
    runtime.calibration_pairs = []
    for translation, rpy in poses:
        rotation = rotation_from_rpy_deg(*rpy)
        t1 = np.array(translation)
        rvec1, _ = cv2.Rodrigues(rotation)
        rvec2, _ = cv2.Rodrigues(rotation12 @ rotation)
        t2 = rotation12 @ t1 + translation12
        p1, _ = cv2.projectPoints(grid, rvec1, t1.reshape(3, 1), k1, d)
        p2, _ = cv2.projectPoints(grid, rvec2, t2.reshape(3, 1), k2, d)
        runtime.calibration_pairs.append((p1.astype(np.float32), p2.astype(np.float32), 0.0))
    runtime.calibration_image_size = (1280, 720)
    status = runtime.run_calibration()
    assert status["calibration"]["stereo_saved"]
    assert status["calibration"]["rms_px"] < 1e-4
    saved = json.loads(runtime.stereo_path.read_text(encoding="utf-8"))
    assert rotation_angle_deg(np.asarray(saved["R_camera1_to_camera2"]), rotation12) < 2e-4
    np.testing.assert_allclose(saved["t_camera1_to_camera2_m"], translation12, atol=1e-4)
    np.testing.assert_allclose(saved["camera1"]["camera_matrix"], k1, rtol=1e-3, atol=1.0)
    np.testing.assert_allclose(saved["camera2"]["camera_matrix"], k2, rtol=1e-3, atol=1.0)
