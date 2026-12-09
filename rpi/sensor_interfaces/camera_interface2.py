from __future__ import annotations

import math
import threading
import time
from collections.abc import Callable

import cv2
import cv2.aruco as aruco
import numpy as np
from picamera2 import Picamera2

try:
    from ..contracts import GoalObservation, PointCloud, PointTag
except ImportError:
    from contracts import (  # pyright: ignore[reportMissingImports]
        GoalObservation,
        PointCloud,
        PointTag,
    )

__all__ = ["CameraInterface"]

# --- DEFAULT PHYSICAL MOUNT GEOMETRY (UPDATE FOR ROBOT CHASSIS) ---
DEFAULT_CAM_HEIGHT_M = 0.095
DEFAULT_CAM_PITCH_RAD = math.radians(32.0)  # Positive = tilted downward
DEFAULT_CAM_ROLL_RAD = 0.0
DEFAULT_CAM_X_OFFSET_M = 0.0  # Forward offset from body center

# --- DEFAULT RED TAPE HSV & FLOOR SAMPLING ---
DEFAULT_RED_LOW_1 = np.array([0, 155, 70], dtype=np.uint8)
DEFAULT_RED_HIGH_1 = np.array([7, 255, 255], dtype=np.uint8)
DEFAULT_RED_LOW_2 = np.array([170, 155, 70], dtype=np.uint8)
DEFAULT_RED_HIGH_2 = np.array([179, 255, 255], dtype=np.uint8)
MIN_CONTOUR_AREA = 300
CONTOUR_STEP_PX = 8
FLOOR_GRID_RES_M = 0.02  # Downsample to evenly spaced 2 cm 2D floor points
MAX_RANGE_M = 1.20
MAX_LATERAL_M = 0.80

# --- VALIDATED FULL-FOV 640x480 CALIBRATION ---
MARKER_SIZE_M = 0.047
K = np.array(
    [[499.663236, 0.0, 314.070857], [0.0, 498.822798, 244.132566], [0.0, 0.0, 1.0]],
    dtype=np.float64,
)

DIST = np.array(
    [
        [
            0.1867478758101437,
            -0.4444158465621333,
            0.0005280167587947522,
            -0.0027565428945501617,
            0.2692717993665857,
        ]
    ],
    dtype=np.float64,
)

MARKER_PTS = np.array(
    [
        [-MARKER_SIZE_M / 2, MARKER_SIZE_M / 2, 0.0],
        [MARKER_SIZE_M / 2, MARKER_SIZE_M / 2, 0.0],
        [MARKER_SIZE_M / 2, -MARKER_SIZE_M / 2, 0.0],
        [-MARKER_SIZE_M / 2, -MARKER_SIZE_M / 2, 0.0],
    ],
    dtype=np.float32,
)


def _body_rotation(pitch_rad: float, roll_rad: float = 0.0) -> np.ndarray:
    """Right-hand rotation for body frame (+X fwd, +Y left, +Z up)."""
    cp, sp = math.cos(pitch_rad), math.sin(pitch_rad)
    cr, sr = math.cos(roll_rad), math.sin(roll_rad)
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    return rx @ ry


def _sample_contour_uniform(cnt: np.ndarray, step_px: int) -> list[tuple[int, int]]:
    pts = cnt.reshape(-1, 2).astype(np.float64)
    if len(pts) < 2:
        return []
    closed = np.vstack([pts, pts[0:1]])
    diffs = np.diff(closed, axis=0)
    seg_lens = np.hypot(diffs[:, 0], diffs[:, 1])
    cum_len = np.concatenate([[0.0], np.cumsum(seg_lens)])
    total_len = cum_len[-1]
    if total_len < step_px:
        return [(int(pts[0, 0]), int(pts[0, 1]))]
    targets = np.arange(0.0, total_len, step_px)
    idxs = np.searchsorted(cum_len, targets, side="right") - 1
    idxs = np.clip(idxs, 0, len(pts) - 1)
    return [(int(pts[i, 0]), int(pts[i, 1])) for i in idxs]


def _downsample_floor_grid(
    pts_xy: list[tuple[float, float]], grid_res_m: float
) -> list[tuple[float, float]]:
    """Keep at most one point per grid_res_m x grid_res_m floor cell."""
    seen: set[tuple[int, int]] = set()
    out: list[tuple[float, float]] = []
    for x_b, y_b in pts_xy:
        cell = (int(round(x_b / grid_res_m)), int(round(y_b / grid_res_m)))
        if cell not in seen:
            seen.add(cell)
            out.append((x_b, y_b))
    return out


class CameraInterface:
    """
    Non-blocking Task 4 Camera Interface submodule.

    Runs a background capture-and-process loop (5-10 Hz) that overwrites a single
    latest-result object in RAM. Outputs follow contracts.py:
      - Frame: +X forward, +Y left, +Z up (meters, radians, seconds)
      - Goal: GoalObservation(detected, x, y, marker_id, timestamp)
      - Boundary: PointCloud with (N, 4) float64 [x, y, PointTag.BOUNDARY, t]
    """

    def __init__(
        self,
        cam_height_m: float = DEFAULT_CAM_HEIGHT_M,
        cam_pitch_rad: float = DEFAULT_CAM_PITCH_RAD,
        cam_roll_rad: float = DEFAULT_CAM_ROLL_RAD,
        cam_x_offset_m: float = DEFAULT_CAM_X_OFFSET_M,
        target_marker_id: int | None = None,
        target_hz: float = 8.0,
        imu_provider: Callable[[], tuple[float, float]] | None = None,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self.cam_height_m = float(cam_height_m)
        self.cam_pitch_rad = float(cam_pitch_rad)
        self.cam_roll_rad = float(cam_roll_rad)
        self.cam_x_offset_m = float(cam_x_offset_m)
        self.target_marker_id = target_marker_id
        self.period_s = 1.0 / max(1.0, float(target_hz))
        self.imu_provider = imu_provider
        self.clock = clock

        self.red_low_1 = DEFAULT_RED_LOW_1.copy()
        self.red_high_1 = DEFAULT_RED_HIGH_1.copy()
        self.red_low_2 = DEFAULT_RED_LOW_2.copy()
        self.red_high_2 = DEFAULT_RED_HIGH_2.copy()
        self._open_kernel = np.ones((3, 3), np.uint8)
        self._close_kernel = np.ones((5, 5), np.uint8)

        aruco_dict = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
        self._detector = aruco.ArucoDetector(aruco_dict, aruco.DetectorParameters())

        # Thread-safe state (immutable contract objects)
        self._lock = threading.Lock()
        self._imu_roll_rad = 0.0
        self._imu_pitch_rad = 0.0
        self._latest_goal: GoalObservation = GoalObservation.not_detected(0.0)
        self._latest_boundary: PointCloud = PointCloud.empty(0.0)

        self._picam2: Picamera2 | None = None
        self._stop_event = threading.Event()
        self._first_frame_event = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self, timeout_s: float = 5.0) -> None:
        """Initialize PiCamera2, start background loop, and wait for the first processed frame."""
        if self._thread is not None and self._thread.is_alive():
            return
        self._picam2 = Picamera2()
        cfg = self._picam2.create_video_configuration(
            main={"size": (640, 480), "format": "RGB888"},
            sensor={"output_size": (1640, 1232)},
        )
        self._picam2.configure(cfg)
        self._picam2.start()
        time.sleep(0.5)

        self._stop_event.clear()
        self._first_frame_event.clear()
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

        if not self._first_frame_event.wait(timeout=timeout_s):
            self.stop()
            raise RuntimeError("CameraInterface timed out waiting for the first frame.")

    def stop(self) -> None:
        """Stop the background thread and release the camera cleanly."""
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        if self._picam2 is not None:
            self._picam2.stop()
            self._picam2.close()
            self._picam2 = None

    def __enter__(self) -> CameraInterface:
        self.start()
        return self

    def __exit__(self, exc_type: object, exc: object, tb: object) -> None:
        self.stop()

    def update_imu(self, roll_rad: float, pitch_rad: float) -> None:
        """Push latest IMU roll & pitch (rad) if not using an imu_provider callback."""
        with self._lock:
            self._imu_roll_rad = float(roll_rad)
            self._imu_pitch_rad = float(pitch_rad)

    def get_goal(self) -> GoalObservation:
        """Non-blocking: return latest ArUco GoalObservation."""
        with self._lock:
            return self._latest_goal

    def get_boundary_points(self) -> PointCloud:
        """Non-blocking: return latest boundary PointCloud."""
        with self._lock:
            return self._latest_boundary

    def get_latest(self) -> tuple[GoalObservation, PointCloud]:
        """Non-blocking: return (GoalObservation, PointCloud) atomically."""
        with self._lock:
            return self._latest_goal, self._latest_boundary

    def _get_tilt_rad(self) -> tuple[float, float]:
        if self.imu_provider is not None:
            imu_roll, imu_pitch = self.imu_provider()
        else:
            with self._lock:
                imu_roll = self._imu_roll_rad
                imu_pitch = self._imu_pitch_rad
        return self.cam_roll_rad + float(imu_roll), self.cam_pitch_rad + float(
            imu_pitch
        )

    def _detect_aruco(
        self, frame: np.ndarray, rot_mat: np.ndarray, ts: float
    ) -> GoalObservation:
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self._detector.detectMarkers(gray)
        if ids is None:
            return GoalObservation.not_detected(ts)

        flat_ids = ids.flatten()
        idx = 0
        if self.target_marker_id is not None:
            matches = np.where(flat_ids == self.target_marker_id)[0]
            if len(matches) == 0:
                return GoalObservation.not_detected(ts)
            idx = int(matches[0])

        ok, _, tvec = cv2.solvePnP(
            MARKER_PTS, corners[idx][0], K, DIST, flags=cv2.SOLVEPNP_IPPE_SQUARE
        )
        if not ok:
            return GoalObservation.not_detected(ts)

        # OpenCV (+X right, +Y down, +Z fwd) -> Body (+X fwd, +Y left, +Z up)
        v_level = np.array(
            [float(tvec[2][0]), -float(tvec[0][0]), -float(tvec[1][0])],
            dtype=np.float64,
        )
        rel_b = rot_mat @ v_level
        x_b = self.cam_x_offset_m + float(rel_b[0])
        y_b = float(rel_b[1])

        if not (math.isfinite(x_b) and math.isfinite(y_b)):
            return GoalObservation.not_detected(ts)

        return GoalObservation(
            detected=True,
            x=x_b,
            y=y_b,
            marker_id=int(flat_ids[idx]),
            timestamp=ts,
        )

    def _detect_boundary(
        self, frame: np.ndarray, rot_mat: np.ndarray, ts: float
    ) -> PointCloud:
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        m1 = cv2.inRange(hsv, self.red_low_1, self.red_high_1)
        m2 = cv2.inRange(hsv, self.red_low_2, self.red_high_2)
        raw_mask = cv2.bitwise_or(m1, m2)
        raw_mask = cv2.morphologyEx(raw_mask, cv2.MORPH_OPEN, self._open_kernel)
        raw_mask = cv2.morphologyEx(raw_mask, cv2.MORPH_CLOSE, self._close_kernel)

        contours, _ = cv2.findContours(
            raw_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE
        )
        uv_samples: list[tuple[int, int]] = []
        for cnt in contours:
            if cv2.contourArea(cnt) >= MIN_CONTOUR_AREA:
                uv_samples.extend(_sample_contour_uniform(cnt, CONTOUR_STEP_PX))

        if not uv_samples:
            return PointCloud.empty(ts)

        pts_arr = np.array(uv_samples, dtype=np.float32).reshape(-1, 1, 2)
        undist = cv2.undistortPoints(pts_arr, K, DIST).reshape(-1, 2)

        floor_xy: list[tuple[float, float]] = []
        for xn, yn in undist:
            ray = rot_mat @ np.array([1.0, -float(xn), -float(yn)], dtype=np.float64)
            if ray[2] >= -0.05:
                continue
            t = -self.cam_height_m / float(ray[2])
            x_b = self.cam_x_offset_m + t * float(ray[0])
            y_b = t * float(ray[1])
            if 0.05 <= x_b <= MAX_RANGE_M and abs(y_b) <= MAX_LATERAL_M:
                floor_xy.append((x_b, y_b))

        if not floor_xy:
            return PointCloud.empty(ts)

        evenly_spaced = _downsample_floor_grid(floor_xy, FLOOR_GRID_RES_M)
        return PointCloud.from_xy(evenly_spaced, PointTag.BOUNDARY, ts)

    def _loop(self) -> None:
        while not self._stop_event.is_set():
            t0 = time.monotonic()
            assert self._picam2 is not None
            frame = self._picam2.capture_array()
            ts = self.clock()

            roll_rad, pitch_rad = self._get_tilt_rad()
            rot_mat = _body_rotation(pitch_rad, roll_rad)

            goal = self._detect_aruco(frame, rot_mat, ts)
            boundary = self._detect_boundary(frame, rot_mat, ts)

            with self._lock:
                self._latest_goal = goal
                self._latest_boundary = boundary
            self._first_frame_event.set()

            elapsed = time.monotonic() - t0
            sleep_s = self.period_s - elapsed
            if sleep_s > 0.0:
                self._stop_event.wait(sleep_s)
