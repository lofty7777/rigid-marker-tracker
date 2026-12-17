"""OpenCV ArUco/AprilTag detection wrapper."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable

import cv2
import numpy as np

from .models import MarkerDetection
from .profiling import measure


@dataclass
class DetectionFrame:
    detections: list[MarkerDetection]
    ids: np.ndarray | None
    corners: tuple[np.ndarray, ...] | list[np.ndarray]


class MarkerDetector:
    """Detect every marker of one dictionary in a BGR or grayscale frame."""

    def __init__(self, dictionary_name: str) -> None:
        if not hasattr(cv2.aruco, dictionary_name):
            raise ValueError(f"Unknown OpenCV ArUco dictionary: {dictionary_name}")
        dictionary_id = int(getattr(cv2.aruco, dictionary_name))
        self.dictionary = cv2.aruco.getPredefinedDictionary(dictionary_id)
        parameters = cv2.aruco.DetectorParameters()
        parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        parameters.cornerRefinementWinSize = 5
        parameters.cornerRefinementMaxIterations = 30
        parameters.cornerRefinementMinAccuracy = 0.01
        parameters.adaptiveThreshWinSizeMin = 3
        parameters.adaptiveThreshWinSizeMax = 23
        parameters.adaptiveThreshWinSizeStep = 10
        parameters.adaptiveThreshConstant = 7.0
        parameters.minMarkerPerimeterRate = 0.02
        parameters.maxMarkerPerimeterRate = 4.0
        parameters.polygonalApproxAccuracyRate = 0.03
        parameters.errorCorrectionRate = 0.6
        self.detector = cv2.aruco.ArucoDetector(self.dictionary, parameters)

    def detect(self, frame: np.ndarray, ids_of_interest: Iterable[int] | None = None) -> DetectionFrame:
        if frame.ndim == 3:
            with measure("preprocess.grayscale"):
                gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        elif frame.ndim == 2:
            gray = frame
        else:
            raise ValueError("frame must be grayscale or BGR")
        with measure("detect.aruco_including_refinement"):
            raw_corners, ids, _ = self.detector.detectMarkers(gray)
        if ids is None:
            return DetectionFrame([], None, [])
        with measure("detect.route_ids"):
            wanted = None if ids_of_interest is None else set(int(value) for value in ids_of_interest)
            detections: list[MarkerDetection] = []
            for marker_corners, marker_id_array in zip(raw_corners, ids.reshape(-1)):
                marker_id = int(marker_id_array)
                if wanted is not None and marker_id not in wanted:
                    continue
                corners = np.asarray(marker_corners, dtype=np.float32).reshape(4, 2).copy()
                detections.append(MarkerDetection(marker_id, corners))
            detections.sort(key=lambda item: item.marker_id)
        return DetectionFrame(detections, ids, raw_corners)
