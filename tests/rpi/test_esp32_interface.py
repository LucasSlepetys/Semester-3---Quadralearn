from __future__ import annotations

import copy
import math
import threading
import time
import unittest
from collections import deque
from typing import Any
from unittest import mock

import numpy as np

from rpi.contracts import MotionCommand, PointCloud, PointTag
from rpi.esp32_comm.esp32_interface import (
    Esp32Interface,
    Esp32InterfaceConfig,
)
from rpi.point_memory.point_cloud_memory import ObstacleMemory, ObstacleMemoryConfig


class FakeClock:
    def __init__(self, start: float = 100.0) -> None:
        self.now = start

    def __call__(self) -> float:
        return self.now


class FakeRobotClient:
    """In-memory fake matching RobotClientProtocol and the ESP32 JSON wire contract."""

    def __init__(self) -> None:
        self.connected = False
        self.close_calls = 0
        self._lock = threading.Lock()
        self._next_id = 10
        self._imu_reply: dict[str, Any] = self._make_imu_reply(0.1, -0.05, 0.2)
        self._odom_reply: dict[str, Any] = self._make_odom_reply(
            x=0.0, y=0.0, yaw=0.0, sampled_at_us=1_000_000, reset_epoch=1
        )
        self._status: dict[str, Any] = {"state": "STATE_IDLE", "command": {}}
        self.reset_allowed = True
        self.prepare_reply_code = "COMM_OK"
        self.prepare_accepted = True
        self.confirm_allowed = True
        self.last_prepare_id: int | None = None

        self.start_reply: tuple[bool, str] = (True, "LOCO_OK")
        self.stop_reply: tuple[bool, str] = (True, "LOCO_OK")
        self.set_motion_reply: tuple[bool, str] = (True, "LOCO_OK")
        self.set_posture_reply: tuple[bool, str] = (True, "LOCO_OK")
        self.last_stop_id: int | None = None
        self.stop_requested = threading.Event()

        self.requests: list[tuple[str, str, dict[str, Any]]] = []
        self.motion_calls: list[dict[str, Any]] = []
        self._motion_cond = threading.Condition(self._lock)

        self._imu_poll_cond = threading.Condition()
        self.imu_poll_count = 0
        self._pause_on_imu = False
        self._imu_paused = threading.Event()
        self._imu_resume = threading.Event()
        self._imu_resume.set()

        self._luna_queue: deque[dict[str, Any]] = deque()
        self._luna_default_reply: dict[str, Any] = self._make_luna_reply([])
        self._luna_poll_cond = threading.Condition()
        self.luna_poll_count = 0
        self.luna_start_sweep_reply: tuple[bool, str] = (True, "COMM_OK")
        self.luna_stop_sweep_reply: tuple[bool, str] = (True, "COMM_OK")
        self.luna_set_angle_reply: tuple[bool, str] = (True, "COMM_OK")
        self.luna_angle_limits: tuple[float, float] = (-math.pi / 2.0, math.pi / 2.0)

    @staticmethod
    def _make_imu_reply(
        roll: float,
        pitch: float,
        yaw: float,
        quality: str = "VALID",
        age_us: int | None = 5_000,
    ) -> dict[str, Any]:
        return {
            "version": 1,
            "type": "reply",
            "id": 1,
            "module": "imu",
            "accepted": True,
            "code": "COMM_OK",
            "data": {
                "timestamp_us": 1_005_000,
                "frame": "B",
                "roll": {
                    "value_rad": roll,
                    "quality": quality,
                    "sampled_at_us": 1_000_000,
                    "age_us": age_us,
                },
                "pitch": {
                    "value_rad": pitch,
                    "quality": quality,
                    "sampled_at_us": 1_000_000,
                    "age_us": age_us,
                },
                "yaw": {
                    "value_rad": yaw,
                    "quality": quality,
                    "sampled_at_us": 1_000_000,
                    "age_us": age_us,
                },
                "gyro": {
                    "xyz_rad_s": [0.01, -0.02, 0.03],
                    "quality": quality,
                    "sampled_at_us": 1_000_000,
                    "age_us": age_us,
                },
                "reference_epoch": 1,
            },
        }

    @staticmethod
    def _make_odom_reply(
        x: float,
        y: float,
        yaw: float,
        sampled_at_us: int,
        reset_epoch: int,
        quality: str = "VALID",
        age_us: int | None = 4_000,
    ) -> dict[str, Any]:
        pose = (
            {
                "x_m": x,
                "y_m": y,
                "z_m": 0.15,
                "roll_rad": 0.0,
                "pitch_rad": 0.0,
                "yaw_rad": yaw,
            }
            if quality == "VALID"
            else None
        )
        return {
            "version": 1,
            "type": "reply",
            "id": 2,
            "module": "odometry",
            "accepted": True,
            "code": "COMM_OK",
            "data": {
                "timestamp_us": sampled_at_us + (age_us or 0),
                "frame": "O",
                "point": "foot_ball_center",
                "quality": quality,
                "status": "OK" if quality == "VALID" else "WAITING_FOR_FLOOR",
                "reset_epoch": reset_epoch,
                "sampled_at_us": sampled_at_us,
                "age_us": age_us,
                "pose": pose,
            },
        }

    @staticmethod
    def _make_luna_reply(
        points_xy_m: Any,
        quality: str = "VALID",
        status: str = "OK",
        age_us: int | None = 5_000,
        sampled_at_us: int = 1_000_000,
        servo_angle_rad: float | None = 0.0,
        sweeping: bool = False,
        accepted: bool = True,
        code: str = "COMM_OK",
    ) -> dict[str, Any]:
        return {
            "version": 1,
            "type": "reply",
            "id": 3,
            "module": "luna",
            "accepted": accepted,
            "code": code,
            "data": {
                "timestamp_us": sampled_at_us + (age_us or 0),
                "quality": quality,
                "status": status,
                "sampled_at_us": sampled_at_us,
                "age_us": age_us,
                "servo_angle_rad": servo_angle_rad,
                "sweeping": sweeping,
                "points_xy_m": points_xy_m,
            },
        }

    def set_imu(self, reply: dict[str, Any]) -> None:
        with self._lock:
            self._imu_reply = reply

    def set_odom(self, reply: dict[str, Any]) -> None:
        with self._lock:
            self._odom_reply = reply

    def set_luna(self, reply: dict[str, Any]) -> None:
        with self._lock:
            self._luna_default_reply = reply

    def push_luna_reply(self, reply: dict[str, Any]) -> None:
        with self._lock:
            self._luna_queue.append(reply)

    def wait_for_luna_polls(self, min_delta: int = 1, timeout_s: float = 1.0) -> bool:
        with self._luna_poll_cond:
            target = self.luna_poll_count + min_delta
            return self._luna_poll_cond.wait_for(
                lambda: self.luna_poll_count >= target, timeout=timeout_s
            )

    def set_prepare_outcome(
        self, request_id: int, result: str, code: str = "COMM_OK"
    ) -> None:
        with self._lock:
            self._status = {
                "state": (
                    "STATE_WAITING_FOR_FLOOR"
                    if result == "OP_COMPLETED"
                    else "STATE_IDLE"
                ),
                "command": {
                    "prepare": {
                        "latest": {
                            "request_id": request_id,
                            "result": result,
                            "code": code,
                        },
                        "last_finished": {
                            "request_id": request_id,
                            "result": result,
                            "code": code,
                        },
                    }
                },
            }

    def set_stop_outcome(
        self, request_id: int, result: str, code: str = "LOCO_OK"
    ) -> None:
        with self._lock:
            cmd_map = self._status.setdefault("command", {})
            cmd_map["stop"] = {
                "latest": {
                    "request_id": request_id,
                    "result": result,
                    "code": code,
                },
                "last_finished": {
                    "request_id": request_id,
                    "result": result,
                    "code": code,
                },
            }

    def requests_for(
        self, module: str, command: str
    ) -> list[tuple[str, str, dict[str, Any]]]:
        with self._lock:
            return [
                (m, c, copy.deepcopy(p))
                for m, c, p in self.requests
                if m == module and c == command
            ]

    def wait_for_motion_count(self, expected: int, timeout_s: float = 1.0) -> bool:
        with self._motion_cond:
            return self._motion_cond.wait_for(
                lambda: len(self.motion_calls) >= expected, timeout=timeout_s
            )

    def wait_for_imu_polls(self, min_delta: int = 2, timeout_s: float = 1.0) -> bool:
        with self._imu_poll_cond:
            target = self.imu_poll_count + min_delta
            return self._imu_poll_cond.wait_for(
                lambda: self.imu_poll_count >= target, timeout=timeout_s
            )

    def pause_next_imu(self, timeout_s: float = 1.0) -> bool:
        with self._lock:
            self._imu_paused.clear()
            self._imu_resume.clear()
            self._pause_on_imu = True
        return self._imu_paused.wait(timeout=timeout_s)

    def release_imu_pause(self) -> None:
        with self._lock:
            self._pause_on_imu = False
        self._imu_resume.set()

    def connect(self) -> None:
        self.connected = True

    def close(self) -> None:
        self.close_calls += 1
        self.release_imu_pause()
        self.connected = False

    def get_imu(self) -> dict[str, Any]:
        with self._lock:
            should_pause = self._pause_on_imu
            if should_pause:
                self._pause_on_imu = False
        if should_pause:
            self._imu_paused.set()
            self._imu_resume.wait(timeout=2.0)
        with self._imu_poll_cond:
            self.imu_poll_count += 1
            self._imu_poll_cond.notify_all()
        with self._lock:
            return self._imu_reply

    def latest_status(self) -> tuple[dict[str, Any], float]:
        with self._lock:
            return copy.deepcopy(self._status), 0.01

    def request(
        self, module: str, command: str, params: dict[str, Any] | None = None
    ) -> dict[str, Any]:
        params_copy = copy.deepcopy(params) if params is not None else {}
        with self._lock:
            self._next_id += 1
            req_id = self._next_id
            self.requests.append((module, command, params_copy))

            if module == "odometry" and command == "get_snapshot":
                return self._odom_reply
            if module == "odometry" and command == "reset":
                if not self.reset_allowed:
                    return {
                        "id": req_id,
                        "accepted": False,
                        "code": "ODOM_NOT_ON_FLOOR",
                    }
                next_epoch = int(self._odom_reply["data"]["reset_epoch"]) + 1
                self._odom_reply = self._make_odom_reply(
                    x=0.0,
                    y=0.0,
                    yaw=0.0,
                    sampled_at_us=2_000_000,
                    reset_epoch=next_epoch,
                )
                return self._odom_reply
            if module == "locomotion" and command == "prepare":
                self.last_prepare_id = req_id
                return {
                    "id": req_id,
                    "accepted": self.prepare_accepted,
                    "code": self.prepare_reply_code,
                }
            if module == "locomotion" and command == "confirm_on_floor":
                if not self.confirm_allowed:
                    return {
                        "id": req_id,
                        "accepted": False,
                        "code": "LOCO_NOT_WAITING_FOR_FLOOR",
                    }
                self._status["state"] = "STATE_STANDING"
                return {"id": req_id, "accepted": True, "code": "COMM_OK"}
            if module == "locomotion" and command == "start":
                accepted, code = self.start_reply
                return {"id": req_id, "accepted": accepted, "code": code}
            if module == "locomotion" and command == "stop":
                self.last_stop_id = req_id
                self.stop_requested.set()
                accepted, code = self.stop_reply
                return {"id": req_id, "accepted": accepted, "code": code}
            if module == "locomotion" and command == "set_motion":
                self.motion_calls.append(params_copy)
                self._motion_cond.notify_all()
                accepted, code = self.set_motion_reply
                return {"id": req_id, "accepted": accepted, "code": code}
            if module == "locomotion" and command == "set_posture":
                accepted, code = self.set_posture_reply
                return {"id": req_id, "accepted": accepted, "code": code}
            if module == "locomotion" and command == "disable_pwm":
                self._status["state"] = "STATE_IDLE"
                self._odom_reply = self._make_odom_reply(
                    x=0.0,
                    y=0.0,
                    yaw=0.0,
                    sampled_at_us=3_000_000,
                    reset_epoch=1,
                    quality="UNAVAILABLE",
                    age_us=None,
                )
                return {"id": req_id, "accepted": True, "code": "COMM_OK"}
            if module == "luna" and command == "get_snapshot":
                reply = (
                    self._luna_queue.popleft()
                    if self._luna_queue
                    else self._luna_default_reply
                )
                with self._luna_poll_cond:
                    self.luna_poll_count += 1
                    self._luna_poll_cond.notify_all()
                return reply
            if module == "luna" and command == "start_sweep":
                accepted, code = self.luna_start_sweep_reply
                return {"id": req_id, "accepted": accepted, "code": code}
            if module == "luna" and command == "stop_sweep":
                accepted, code = self.luna_stop_sweep_reply
                return {"id": req_id, "accepted": accepted, "code": code}
            if module == "luna" and command == "set_angle":
                angle = params_copy.get("angle_rad")
                lo, hi = self.luna_angle_limits
                if not isinstance(angle, (int, float)) or isinstance(angle, bool) or not (lo <= angle <= hi):
                    return {"id": req_id, "accepted": False, "code": "COMM_BAD_PARAMS"}
                accepted, code = self.luna_set_angle_reply
                return {"id": req_id, "accepted": accepted, "code": code}
            return {"id": req_id, "accepted": False, "code": "COMM_UNKNOWN_MODULE"}


def _wait_until(predicate, timeout_s: float = 1.0) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.005)
    return False


class TestEsp32Interface(unittest.TestCase):
    def test_imu_and_camera_tilt_fallback(self) -> None:
        fake = FakeRobotClient()
        clock = FakeClock(100.0)
        cfg = Esp32InterfaceConfig(poll_hz=100.0, max_cache_age_s=0.5)

        with Esp32Interface(fake, config=cfg, clock=clock) as esp:
            self.assertTrue(_wait_until(lambda: esp.get_imu() is not None))
            imu = esp.get_imu()
            assert imu is not None
            self.assertAlmostEqual(imu.roll, 0.1)
            self.assertAlmostEqual(imu.pitch, -0.05)
            self.assertEqual(esp.get_tilt_rad(), (0.1, -0.05))

            fake.set_imu(
                fake._make_imu_reply(
                    0.1, -0.05, 0.2, quality="UNAVAILABLE", age_us=None
                )
            )
            self.assertTrue(_wait_until(lambda: esp.get_imu() is None))
            self.assertEqual(esp.get_tilt_rad(), (0.0, 0.0))

    def test_odom_staleness_and_reset(self) -> None:
        fake = FakeRobotClient()
        clock = FakeClock(50.0)
        cfg = Esp32InterfaceConfig(poll_hz=100.0, max_cache_age_s=0.5)

        with Esp32Interface(fake, config=cfg, clock=clock) as esp:
            self.assertTrue(_wait_until(lambda: esp.get_odom() is not None))
            self.assertEqual(esp.odom_reset_epoch, 1)

            clock.now += 1.0
            self.assertIsNone(esp.get_odom())

            fake.reset_allowed = False
            ok, code = esp.request_odometry_reset()
            self.assertFalse(ok)
            self.assertEqual(code, "ODOM_NOT_ON_FLOOR")

            fake.reset_allowed = True
            ok, code = esp.request_odometry_reset()
            self.assertTrue(ok)
            self.assertEqual(code, "COMM_OK")
            self.assertEqual(esp.odom_reset_epoch, 2)
            zeroed = esp.get_odom()
            assert zeroed is not None
            self.assertAlmostEqual(zeroed.x, 0.0)
            self.assertAlmostEqual(zeroed.y, 0.0)

    def test_point_cloud_memory_shifts_with_esp32_odom(self) -> None:
        fake = FakeRobotClient()
        clock = FakeClock(200.0)
        cfg = Esp32InterfaceConfig(poll_hz=100.0, max_cache_age_s=1.0)
        memory = ObstacleMemory(ObstacleMemoryConfig(odometry_shifting=True))

        with Esp32Interface(fake, config=cfg, clock=clock) as esp:
            self.assertTrue(_wait_until(lambda: esp.get_odom() is not None))
            p0 = esp.get_odom()
            assert p0 is not None

            cam_cloud = PointCloud.from_xy([[0.50, 0.0]], PointTag.BOUNDARY, clock.now)
            memory.update(t_now=clock.now, odom_pose=p0, camera_points=cam_cloud)

            clock.now += 0.1
            fake.set_odom(
                fake._make_odom_reply(
                    x=0.10, y=0.0, yaw=0.0, sampled_at_us=1_100_000, reset_epoch=1
                )
            )
            self.assertTrue(
                _wait_until(
                    lambda: (o := esp.get_odom()) is not None
                    and math.isclose(o.x, 0.10)
                )
            )
            p1 = esp.get_odom()
            assert p1 is not None

            shifted = memory.update(t_now=clock.now, odom_pose=p1)
            self.assertEqual(len(shifted), 1)
            np.testing.assert_allclose(shifted.xy[0], [0.40, 0.0], atol=1e-6)

    def test_prepare_confirm_floor_and_disable_pwm(self) -> None:
        fake = FakeRobotClient()
        clock = FakeClock(300.0)
        cfg = Esp32InterfaceConfig(poll_hz=100.0, max_cache_age_s=1.0)

        with Esp32Interface(fake, config=cfg, clock=clock) as esp:
            self.assertTrue(_wait_until(lambda: esp.get_odom() is not None))

            # ALREADY_* reply returns immediately without waiting for async completion.
            fake.prepare_reply_code = "ALREADY_PREPARED"
            ok, code = esp.request_prepare(wait=True, timeout_s=0.1)
            self.assertTrue(ok)
            self.assertEqual(code, "ALREADY_PREPARED")

            # Normal prepare waits asynchronously until OP_COMPLETED appears in latest_status().
            fake.prepare_reply_code = "COMM_OK"

            def _complete_prepare_soon() -> None:
                _wait_until(lambda: fake.last_prepare_id is not None, timeout_s=0.5)
                time.sleep(0.03)
                assert fake.last_prepare_id is not None
                fake.set_prepare_outcome(
                    fake.last_prepare_id, "OP_COMPLETED", "COMM_OK"
                )

            # Use a fresh non-polling window so req_id matches prepare cleanly.
            fake.set_imu(fake._make_imu_reply(0.1, -0.05, 0.2))
            completer = threading.Thread(target=_complete_prepare_soon, daemon=True)
            completer.start()
            ok, code = esp.request_prepare(wait=True, timeout_s=1.0)
            completer.join()
            self.assertTrue(ok)
            self.assertEqual(code, "COMM_OK")

            # Wait timeout returns cleanly if OP_COMPLETED never arrives.
            ok, code = esp.request_prepare(wait=True, timeout_s=0.05)
            self.assertFalse(ok)
            self.assertEqual(code, "WAIT_TIMEOUT")

            # confirm_on_floor rejection & acceptance.
            fake.confirm_allowed = False
            self.assertEqual(
                esp.request_confirm_on_floor(), (False, "LOCO_NOT_WAITING_FOR_FLOOR")
            )
            fake.confirm_allowed = True
            self.assertEqual(esp.request_confirm_on_floor(), (True, "COMM_OK"))

            # disable_pwm clears cached odometry immediately.
            self.assertIsNotNone(esp.get_odom())
            self.assertEqual(esp.request_disable_pwm(), (True, "COMM_OK"))
            self.assertIsNone(esp.get_odom())

    def test_request_start_and_stop_lifecycle(self) -> None:
        fake = FakeRobotClient()
        clock = FakeClock(400.0)
        cfg = Esp32InterfaceConfig(
            poll_hz=200.0, enable_imu=True, enable_odometry=False
        )
        esp = Esp32Interface(fake, config=cfg, clock=clock)

        # Calling start/stop before connect returns NOT_CONNECTED without touching client.
        self.assertEqual(esp.request_start(), (False, "NOT_CONNECTED"))
        self.assertEqual(esp.request_stop(wait=True), (False, "NOT_CONNECTED"))
        self.assertEqual(fake.requests, [])

        with esp:
            # request_start: accepted, already active, and rejected paths.
            fake.start_reply = (True, "LOCO_OK")
            self.assertEqual(esp.request_start(), (True, "LOCO_OK"))

            fake.start_reply = (True, "LOCO_ALREADY_ACTIVE")
            self.assertEqual(esp.request_start(), (True, "LOCO_ALREADY_ACTIVE"))

            fake.start_reply = (False, "LOCO_NOT_READY")
            self.assertEqual(esp.request_start(), (False, "LOCO_NOT_READY"))

            start_calls = fake.requests_for("locomotion", "start")
            self.assertEqual(len(start_calls), 3)
            self.assertTrue(all(params == {} for _, _, params in start_calls))

            # request_stop(wait=True) waits for matching request_id OP_COMPLETED.
            fake.stop_reply = (True, "LOCO_OK")
            fake.stop_requested.clear()

            def _complete_stop() -> None:
                self.assertTrue(fake.stop_requested.wait(timeout=1.0))
                assert fake.last_stop_id is not None
                fake.set_stop_outcome(fake.last_stop_id, "OP_COMPLETED", "LOCO_OK")

            completer = threading.Thread(target=_complete_stop, daemon=True)
            completer.start()
            ok, code = esp.request_stop(wait=True, timeout_s=1.0)
            completer.join(timeout=1.0)
            self.assertEqual((ok, code), (True, "LOCO_OK"))

            # Short-circuit immediately when reply code contains ALREADY_.
            for already_code in ("LOCO_ALREADY_STOPPED", "LOCO_ALREADY_STOPPING"):
                with self.subTest(already_code=already_code):
                    fake.stop_reply = (True, already_code)
                    self.assertEqual(
                        esp.request_stop(wait=True, timeout_s=0.01),
                        (True, already_code),
                    )

            # OP_FAILED status returns (False, "OP_FAILED:<code_name>").
            fake.stop_reply = (True, "LOCO_OK")
            fake.stop_requested.clear()

            def _fail_stop() -> None:
                self.assertTrue(fake.stop_requested.wait(timeout=1.0))
                assert fake.last_stop_id is not None
                fake.set_stop_outcome(fake.last_stop_id, "OP_FAILED", "LOCO_FAULT")

            failer = threading.Thread(target=_fail_stop, daemon=True)
            failer.start()
            ok, code = esp.request_stop(wait=True, timeout_s=1.0)
            failer.join(timeout=1.0)
            self.assertEqual((ok, code), (False, "OP_FAILED:LOCO_FAULT"))

            stop_calls = fake.requests_for("locomotion", "stop")
            self.assertEqual(len(stop_calls), 4)
            self.assertTrue(all(params == {} for _, _, params in stop_calls))

        # After stop(), request_stop() returns NOT_CONNECTED cleanly.
        self.assertEqual(esp.request_stop(wait=True), (False, "NOT_CONNECTED"))

    def test_request_set_motion_and_set_posture_validation_and_wire_contract(
        self,
    ) -> None:
        fake = FakeRobotClient()
        clock = FakeClock(500.0)
        cfg = Esp32InterfaceConfig(
            poll_hz=200.0, enable_imu=True, enable_odometry=False
        )

        with Esp32Interface(fake, config=cfg, clock=clock) as esp:
            # First latch a motion error via a rejected async send_motion_command().
            fake.set_motion_reply = (False, "LOCO_RATE_LIMIT")
            esp.send_motion_command(MotionCommand(forward_m_s=0.010, turn_rad_s=0.0))
            self.assertTrue(fake.wait_for_motion_count(1))
            self.assertTrue(
                _wait_until(lambda: esp.last_motion_error == "LOCO_RATE_LIMIT")
            )

            # Synchronous request_set_motion sends exact wire params and clears last_motion_error.
            fake.set_motion_reply = (True, "LOCO_OK")
            ok, code = esp.request_set_motion(0.015, -0.060)
            self.assertEqual((ok, code), (True, "LOCO_OK"))
            self.assertIsNone(esp.last_motion_error)
            motion_calls = fake.requests_for("locomotion", "set_motion")
            self.assertEqual(
                motion_calls[-1][2],
                {"forward_m_s": 0.015, "yaw_rate_rad_s": -0.060},
            )

            # Synchronous request_set_posture sends exact wire params.
            fake.set_posture_reply = (True, "LOCO_OK")
            ok, code = esp.request_set_posture(0.150, 0.02, -0.03)
            self.assertEqual((ok, code), (True, "LOCO_OK"))
            posture_calls = fake.requests_for("locomotion", "set_posture")
            self.assertEqual(len(posture_calls), 1)
            self.assertEqual(
                posture_calls[0][2],
                {"height_m": 0.150, "roll_rad": 0.02, "pitch_rad": -0.03},
            )

            # Invalid arguments (NaN, +-inf, bool) rejected locally with zero client requests.
            before_motion = len(fake.requests_for("locomotion", "set_motion"))
            before_posture = len(fake.requests_for("locomotion", "set_posture"))
            bad_values: tuple[Any, ...] = (math.nan, math.inf, -math.inf, True, False)

            for bad in bad_values:
                with self.subTest(method="set_motion", bad=bad):
                    self.assertEqual(
                        esp.request_set_motion(bad, 0.0), (False, "INVALID_ARGUMENT")
                    )
                    self.assertEqual(
                        esp.request_set_motion(0.0, bad), (False, "INVALID_ARGUMENT")
                    )
                with self.subTest(method="set_posture", bad=bad):
                    self.assertEqual(
                        esp.request_set_posture(bad, 0.0, 0.0),
                        (False, "INVALID_ARGUMENT"),
                    )
                    self.assertEqual(
                        esp.request_set_posture(0.15, bad, 0.0),
                        (False, "INVALID_ARGUMENT"),
                    )
                    self.assertEqual(
                        esp.request_set_posture(0.15, 0.0, bad),
                        (False, "INVALID_ARGUMENT"),
                    )

            self.assertEqual(
                len(fake.requests_for("locomotion", "set_motion")), before_motion
            )
            self.assertEqual(
                len(fake.requests_for("locomotion", "set_posture")), before_posture
            )

    def test_send_motion_command_coalescing_dedup_and_exact_zero(self) -> None:
        fake = FakeRobotClient()
        self.addCleanup(fake.release_imu_pause)
        clock = FakeClock(600.0)
        cfg = Esp32InterfaceConfig(
            poll_hz=200.0, enable_imu=True, enable_odometry=False
        )

        with Esp32Interface(fake, config=cfg, clock=clock) as esp:
            # 1. Latest-wins coalescing while worker is deterministically parked in get_imu().
            self.assertTrue(fake.pause_next_imu())
            try:
                esp.send_motion_command(MotionCommand(forward_m_s=0.005, turn_rad_s=0.0))
                esp.send_motion_command(
                    MotionCommand(forward_m_s=0.010, turn_rad_s=0.020)
                )
                esp.send_motion_command(
                    MotionCommand(forward_m_s=0.015, turn_rad_s=-0.060)
                )
            finally:
                fake.release_imu_pause()

            self.assertTrue(fake.wait_for_motion_count(1))
            self.assertTrue(fake.wait_for_imu_polls(2))
            self.assertEqual(
                fake.motion_calls,
                [{"forward_m_s": 0.015, "yaw_rate_rad_s": -0.060}],
            )

            # 2. Deduplication within _MOTION_EPS (1e-4): exact repeat & small delta ignored.
            esp.send_motion_command(MotionCommand(forward_m_s=0.015, turn_rad_s=-0.060))
            esp.send_motion_command(
                MotionCommand(forward_m_s=0.015 + 5e-5, turn_rad_s=-0.060 - 5e-5)
            )
            self.assertTrue(fake.wait_for_imu_polls(2))
            self.assertEqual(len(fake.motion_calls), 1)

            # Delta > 1e-4 is NOT deduplicated and flushes promptly.
            esp.send_motion_command(
                MotionCommand(forward_m_s=0.015 + 2e-4, turn_rad_s=-0.060)
            )
            self.assertTrue(fake.wait_for_motion_count(2))
            self.assertAlmostEqual(fake.motion_calls[1]["forward_m_s"], 0.015 + 2e-4)

        # 3. Guaranteed exact-zero stop transition from tiny non-zero velocity (< _MOTION_EPS).
        fake_zero = FakeRobotClient()
        with Esp32Interface(fake_zero, config=cfg, clock=clock) as esp_zero:
            esp_zero.send_motion_command(
                MotionCommand(forward_m_s=5e-5, turn_rad_s=0.0)
            )
            self.assertTrue(fake_zero.wait_for_motion_count(1))
            self.assertEqual(
                fake_zero.motion_calls[0],
                {"forward_m_s": 5e-5, "yaw_rate_rad_s": 0.0},
            )

            # Transition to exact (0.0, 0.0) MUST bypass _MOTION_EPS deduplication.
            esp_zero.send_motion_command(MotionCommand(forward_m_s=0.0, turn_rad_s=0.0))
            self.assertTrue(fake_zero.wait_for_motion_count(2))
            self.assertEqual(
                fake_zero.motion_calls[1],
                {"forward_m_s": 0.0, "yaw_rate_rad_s": 0.0},
            )

            # Repeated exact zero IS deduplicated.
            esp_zero.send_motion_command(MotionCommand(forward_m_s=0.0, turn_rad_s=0.0))
            self.assertTrue(fake_zero.wait_for_imu_polls(2))
            self.assertEqual(len(fake_zero.motion_calls), 2)

    def test_send_motion_command_error_latching_cache_reset_and_stopped_noop(
        self,
    ) -> None:
        fake = FakeRobotClient()
        self.addCleanup(fake.release_imu_pause)
        clock = FakeClock(700.0)
        cfg = Esp32InterfaceConfig(
            poll_hz=200.0, enable_imu=True, enable_odometry=False
        )
        esp = Esp32Interface(fake, config=cfg, clock=clock)

        # 1. Safe no-op before start().
        esp.send_motion_command(MotionCommand(forward_m_s=0.015, turn_rad_s=-0.060))
        self.assertEqual(fake.motion_calls, [])

        with esp:
            # 2. Error latching & recovery without updating _last_sent_motion on failure.
            fake.set_motion_reply = (True, "LOCO_OK")
            esp.send_motion_command(MotionCommand(forward_m_s=0.010, turn_rad_s=0.0))
            self.assertTrue(fake.wait_for_motion_count(1))
            self.assertIsNone(esp.last_motion_error)

            fake.set_motion_reply = (False, "LOCO_RATE_LIMIT")
            esp.send_motion_command(MotionCommand(forward_m_s=0.015, turn_rad_s=0.0))
            self.assertTrue(fake.wait_for_motion_count(2))
            self.assertTrue(
                _wait_until(lambda: esp.last_motion_error == "LOCO_RATE_LIMIT")
            )

            # Re-sending the exact same rejected command is NOT deduplicated and clears error.
            fake.set_motion_reply = (True, "LOCO_OK")
            esp.send_motion_command(MotionCommand(forward_m_s=0.015, turn_rad_s=0.0))
            self.assertTrue(fake.wait_for_motion_count(3))
            self.assertTrue(_wait_until(lambda: esp.last_motion_error is None))
            self.assertEqual(
                fake.motion_calls[2],
                {"forward_m_s": 0.015, "yaw_rate_rad_s": 0.0},
            )

            # 3. Cache & pending-motion reset on request_stop() (without deadlocking paused worker).
            fake.stop_reply = (True, "LOCO_ALREADY_STOPPED")
            stop_result: list[tuple[bool, str]] = []

            self.assertTrue(fake.pause_next_imu())
            stop_thread = threading.Thread(
                target=lambda: stop_result.append(esp.request_stop(wait=False)),
                daemon=True,
            )
            try:
                esp.send_motion_command(
                    MotionCommand(forward_m_s=0.012, turn_rad_s=0.0)
                )
                stop_thread.start()
                self.assertTrue(
                    _wait_until(lambda: not esp._cmd_queue.empty(), timeout_s=1.0)
                )
            finally:
                fake.release_imu_pause()

            stop_thread.join(timeout=1.0)
            self.assertEqual(stop_result, [(True, "LOCO_ALREADY_STOPPED")])
            # Dropped pending (0.012, 0.0) must never have been sent.
            self.assertTrue(fake.wait_for_imu_polls(2))
            self.assertEqual(len(fake.motion_calls), 3)

            # Re-sending (0.015, 0.0) (same as last accepted before stop) is NOT deduplicated.
            esp.send_motion_command(MotionCommand(forward_m_s=0.015, turn_rad_s=0.0))
            self.assertTrue(fake.wait_for_motion_count(4))
            self.assertEqual(
                fake.motion_calls[3],
                {"forward_m_s": 0.015, "yaw_rate_rad_s": 0.0},
            )

            # 4. Cache reset on request_disable_pwm(): same velocity sends again.
            self.assertEqual(esp.request_disable_pwm(), (True, "COMM_OK"))
            esp.send_motion_command(MotionCommand(forward_m_s=0.015, turn_rad_s=0.0))
            self.assertTrue(fake.wait_for_motion_count(5))
            self.assertEqual(
                fake.motion_calls[4],
                {"forward_m_s": 0.015, "yaw_rate_rad_s": 0.0},
            )

        # 5. Safe no-op after stop().
        count_after_stop = len(fake.motion_calls)
        esp.send_motion_command(MotionCommand(forward_m_s=0.012, turn_rad_s=0.030))
        self.assertEqual(len(fake.motion_calls), count_after_stop)

    def test_timed_out_command_is_cancelled_and_never_dispatched(self) -> None:
        fake = FakeRobotClient()
        self.addCleanup(fake.release_imu_pause)
        clock = FakeClock(800.0)
        cfg = Esp32InterfaceConfig(
            poll_hz=100.0, enable_imu=True, enable_odometry=False
        )

        with Esp32Interface(fake, config=cfg, clock=clock) as esp:
            self.assertTrue(fake.pause_next_imu())
            try:
                ok, code = esp.request_set_motion(0.015, 0.0, timeout_s=0.02)
            finally:
                fake.release_imu_pause()

            self.assertEqual((ok, code), (False, "TIMEOUT"))
            self.assertTrue(fake.wait_for_imu_polls(2))
            self.assertEqual(fake.requests_for("locomotion", "set_motion"), [])

    def test_stop_unblocks_stalled_worker_and_clears_state(self) -> None:
        fake = FakeRobotClient()
        self.addCleanup(fake.release_imu_pause)
        clock = FakeClock(900.0)
        cfg = Esp32InterfaceConfig(
            poll_hz=100.0, enable_imu=True, enable_odometry=False
        )
        esp = Esp32Interface(fake, config=cfg, clock=clock)
        esp.start()

        self.assertTrue(fake.pause_next_imu())
        worker_thread = esp._thread
        self.assertIsNotNone(worker_thread)
        assert worker_thread is not None

        t0 = time.monotonic()
        esp.stop()
        elapsed = time.monotonic() - t0

        self.assertLess(elapsed, 1.5)
        self.assertGreaterEqual(fake.close_calls, 1)
        self.assertFalse(esp.is_healthy)
        self.assertIsNone(esp._thread)
        self.assertFalse(worker_thread.is_alive())

    def test_no_leaked_commands_across_stop_and_restart(self) -> None:
        fake = FakeRobotClient()
        self.addCleanup(fake.release_imu_pause)
        clock = FakeClock(1000.0)
        cfg = Esp32InterfaceConfig(
            poll_hz=100.0, enable_imu=True, enable_odometry=False
        )
        esp = Esp32Interface(fake, config=cfg, clock=clock)
        esp.start()
        self.addCleanup(esp.stop)

        self.assertTrue(fake.pause_next_imu())
        results: list[tuple[bool, str]] = []
        caller = threading.Thread(
            target=lambda: results.append(
                esp.request_set_motion(0.015, 0.0, timeout_s=2.0)
            ),
            daemon=True,
        )
        caller.start()
        self.assertTrue(_wait_until(lambda: not esp._cmd_queue.empty(), timeout_s=1.0))

        esp.stop()
        caller.join(timeout=1.5)
        self.assertEqual(results, [(False, "STOPPED")])
        self.assertTrue(esp._cmd_queue.empty())
        self.assertEqual(fake.requests_for("locomotion", "set_motion"), [])

        esp.start()
        self.assertTrue(fake.wait_for_imu_polls(2))
        self.assertEqual(fake.requests_for("locomotion", "set_motion"), [])

    def test_get_lidar_cloud_returns_none_when_luna_disabled(self) -> None:
        fake = FakeRobotClient()
        clock = FakeClock(1100.0)
        cfg = Esp32InterfaceConfig(
            poll_hz=100.0, enable_imu=True, enable_odometry=False, enable_luna=False
        )

        with Esp32Interface(fake, config=cfg, clock=clock) as esp:
            self.assertTrue(fake.wait_for_imu_polls(2))
            self.assertIsNone(esp.get_lidar_cloud())
            self.assertEqual(fake.requests_for("luna", "get_snapshot"), [])

    def test_luna_poll_divider_config_validation_and_pacing(self) -> None:
        self.assertEqual(Esp32InterfaceConfig().luna_poll_divider, 2)

        for bad_type in (True, False, 1.5, "2", None):
            with self.subTest(bad_type=bad_type):
                with self.assertRaises(TypeError):
                    Esp32InterfaceConfig(luna_poll_divider=bad_type)  # type: ignore[arg-type]

        for bad_val in (0, -1, -10):
            with self.subTest(bad_val=bad_val):
                with self.assertRaises(ValueError):
                    Esp32InterfaceConfig(luna_poll_divider=bad_val)

        fake = FakeRobotClient()
        clock = FakeClock(1200.0)
        cfg = Esp32InterfaceConfig(
            poll_hz=200.0,
            enable_imu=True,
            enable_odometry=False,
            enable_luna=True,
            luna_poll_divider=3,
        )
        with Esp32Interface(fake, config=cfg, clock=clock) as esp:
            self.assertTrue(fake.wait_for_imu_polls(12))
            self.assertIsNotNone(esp.get_lidar_cloud())
        # Snapshot counts after stop() so worker is no longer mutating them.
        expected_luna = (fake.imu_poll_count + 2) // 3
        self.assertLess(fake.luna_poll_count, fake.imu_poll_count)
        self.assertLessEqual(abs(fake.luna_poll_count - expected_luna), 1)

    def test_luna_lossless_multi_batch_inbox_per_batch_timestamps_and_cap(
        self,
    ) -> None:
        fake = FakeRobotClient()
        clock = FakeClock(100.10)
        cfg = Esp32InterfaceConfig(
            poll_hz=15.0,
            max_cache_age_s=0.80,
            enable_imu=False,
            enable_odometry=False,
            enable_luna=True,
        )
        esp = Esp32Interface(fake, config=cfg, clock=clock)

        # Batch 1 at t_rx=100.10, age_us=10_000 -> t_sample = 100.09.
        fake.push_luna_reply(
            fake._make_luna_reply([[0.50, 0.10], [0.60, -0.20]], age_us=10_000)
        )
        esp._poll_luna()

        # Batch 2 at t_rx=100.25, age_us=5_000 -> t_sample = 100.245.
        clock.now = 100.25
        fake.push_luna_reply(fake._make_luna_reply([[0.70, 0.30]], age_us=5_000))
        esp._poll_luna()

        # Non-destructive get_lidar_cloud() peeks only latest batch without emptying inbox.
        peek = esp.get_lidar_cloud()
        assert peek is not None
        self.assertEqual(len(peek), 1)
        np.testing.assert_allclose(peek.xy, [[0.70, 0.30]])
        self.assertAlmostEqual(peek.timestamp, 100.245)

        # take_lidar_cloud() drains all 3 points preserving exact per-batch t_sample in column 3.
        drained = esp.take_lidar_cloud()
        assert drained is not None
        self.assertEqual(len(drained), 3)
        np.testing.assert_allclose(
            drained.xy, [[0.50, 0.10], [0.60, -0.20], [0.70, 0.30]]
        )
        np.testing.assert_array_equal(
            drained.tags, [PointTag.OBSTACLE, PointTag.OBSTACLE, PointTag.OBSTACLE]
        )
        np.testing.assert_allclose(drained.timestamps, [100.09, 100.09, 100.245])
        self.assertAlmostEqual(drained.timestamp, 100.245)

        # Second take_lidar_cloud() sees fresh sensor with 0 queued points -> empty PointCloud.
        empty_after = esp.take_lidar_cloud()
        assert empty_after is not None
        self.assertEqual(len(empty_after), 0)
        self.assertAlmostEqual(empty_after.timestamp, 100.245)

        # Inbox bounded at 256 points keeping newest in oldest-to-newest order.
        clock.now = 100.30
        batch_a = [[float(i), 0.0] for i in range(150)]
        batch_b = [[float(i), 0.0] for i in range(150, 300)]
        fake.push_luna_reply(fake._make_luna_reply(batch_a, age_us=0))
        esp._poll_luna()
        clock.now = 100.35
        fake.push_luna_reply(fake._make_luna_reply(batch_b, age_us=0))
        esp._poll_luna()

        capped = esp.take_lidar_cloud()
        assert capped is not None
        self.assertEqual(len(capped), 256)
        self.assertAlmostEqual(capped.xy[0, 0], 44.0)
        self.assertAlmostEqual(capped.xy[-1, 0], 299.0)
        np.testing.assert_allclose(capped.timestamps[:106], 100.30)
        np.testing.assert_allclose(capped.timestamps[106:], 100.35)

    def test_luna_open_space_preserves_queued_points_and_empty_drain(self) -> None:
        fake = FakeRobotClient()
        clock = FakeClock(50.0)
        cfg = Esp32InterfaceConfig(
            max_cache_age_s=0.80,
            enable_imu=False,
            enable_odometry=False,
            enable_luna=True,
        )
        esp = Esp32Interface(fake, config=cfg, clock=clock)

        fake.push_luna_reply(fake._make_luna_reply([[0.40, 0.05]], age_us=0))
        esp._poll_luna()

        # Subsequent open-space reply (VALID, points_xy_m=[]) must NOT erase queued hits.
        clock.now = 50.10
        fake.push_luna_reply(fake._make_luna_reply([], age_us=0))
        esp._poll_luna()

        peek = esp.get_lidar_cloud()
        assert peek is not None
        self.assertEqual(len(peek), 0)
        self.assertAlmostEqual(peek.timestamp, 50.10)

        drained = esp.take_lidar_cloud()
        assert drained is not None
        self.assertEqual(len(drained), 1)
        np.testing.assert_allclose(drained.xy, [[0.40, 0.05]])
        np.testing.assert_allclose(drained.timestamps, [50.0])
        self.assertAlmostEqual(drained.timestamp, 50.10)

        # Next take with no new hits returns empty PointCloud stamped at 50.10.
        drained2 = esp.take_lidar_cloud()
        assert drained2 is not None
        self.assertEqual(len(drained2), 0)
        self.assertAlmostEqual(drained2.timestamp, 50.10)

    def test_luna_invalid_stale_and_malformed_replies_clear_inbox(self) -> None:
        fake = FakeRobotClient()
        clock = FakeClock(75.0)
        cfg = Esp32InterfaceConfig(
            max_esp_age_us=250_000,
            max_cache_age_s=0.50,
            enable_imu=False,
            enable_odometry=False,
            enable_luna=True,
        )
        esp = Esp32Interface(fake, config=cfg, clock=clock)

        bad_replies: list[tuple[str, dict[str, Any]]] = [
            ("unaccepted", fake._make_luna_reply([], accepted=False, code="COMM_UNKNOWN_MODULE")),
            ("missing_data", {"accepted": True, "code": "COMM_OK", "data": None}),
            (
                "unavailable",
                fake._make_luna_reply([], quality="UNAVAILABLE", status="NO_SIGNAL", age_us=None),
            ),
            (
                "hw_error",
                fake._make_luna_reply([], quality="READ_ERROR", status="HW_ERROR", age_us=1_000),
            ),
            ("stale_esp_age", fake._make_luna_reply([[0.5, 0.0]], age_us=250_001)),
            ("negative_age", fake._make_luna_reply([[0.5, 0.0]], age_us=-1)),
            ("points_not_list", fake._make_luna_reply("bad")),
            ("point_len_1", fake._make_luna_reply([[0.5]])),
            ("point_len_3", fake._make_luna_reply([[0.5, 0.1, 0.2]])),
            ("point_nan", fake._make_luna_reply([[math.nan, 0.0]])),
            ("point_inf", fake._make_luna_reply([[0.0, math.inf]])),
            ("point_bool_x", fake._make_luna_reply([[True, 0.0]])),
            ("point_bool_y", fake._make_luna_reply([[0.0, False]])),
            ("point_str", fake._make_luna_reply([["bad", 0.0]])),
            ("point_numeric_str", fake._make_luna_reply([["0.5", "0.1"]])),
        ]

        for label, bad_reply in bad_replies:
            with self.subTest(case=label):
                fake.push_luna_reply(fake._make_luna_reply([[0.50, 0.0]], age_us=0))
                esp._poll_luna()
                self.assertIsNotNone(esp.get_lidar_cloud())

                fake.push_luna_reply(bad_reply)
                esp._poll_luna()
                self.assertIsNone(esp.get_lidar_cloud())
                self.assertIsNone(esp.take_lidar_cloud())

        # Cache staleness (> max_cache_age_s) clears inbox and returns None.
        fake.push_luna_reply(fake._make_luna_reply([[0.60, 0.0]], age_us=0))
        esp._poll_luna()
        clock.now += 0.60
        self.assertIsNone(esp.get_lidar_cloud())
        self.assertIsNone(esp.take_lidar_cloud())
        self.assertEqual(len(esp._lidar_inbox), 0)

    def test_luna_sync_control_commands_and_validation(self) -> None:
        fake = FakeRobotClient()
        clock = FakeClock(1300.0)
        cfg = Esp32InterfaceConfig(
            poll_hz=200.0, enable_imu=True, enable_odometry=False, enable_luna=False
        )
        esp = Esp32Interface(fake, config=cfg, clock=clock)

        # Before start(): NOT_CONNECTED, except local INVALID_ARGUMENT for bad angle.
        self.assertEqual(esp.request_luna_start_sweep(), (False, "NOT_CONNECTED"))
        self.assertEqual(esp.request_luna_stop_sweep(), (False, "NOT_CONNECTED"))
        self.assertEqual(esp.request_luna_set_angle(0.2), (False, "NOT_CONNECTED"))
        self.assertEqual(
            esp.request_luna_set_angle(math.nan), (False, "INVALID_ARGUMENT")
        )
        self.assertEqual(fake.requests, [])

        with esp:
            fake.luna_start_sweep_reply = (True, "COMM_OK")
            self.assertEqual(esp.request_luna_start_sweep(), (True, "COMM_OK"))
            fake.luna_start_sweep_reply = (False, "LUNA_HW_ERROR")
            self.assertEqual(esp.request_luna_start_sweep(), (False, "LUNA_HW_ERROR"))

            fake.luna_stop_sweep_reply = (True, "COMM_OK")
            self.assertEqual(esp.request_luna_stop_sweep(), (True, "COMM_OK"))
            fake.luna_stop_sweep_reply = (False, "LUNA_NOT_INITIALIZED")
            self.assertEqual(
                esp.request_luna_stop_sweep(), (False, "LUNA_NOT_INITIALIZED")
            )

            fake.luna_set_angle_reply = (True, "COMM_OK")
            self.assertEqual(esp.request_luna_set_angle(0.45), (True, "COMM_OK"))
            self.assertEqual(
                fake.requests_for("luna", "set_angle")[-1][2], {"angle_rad": 0.45}
            )

            # Out-of-bounds angle rejected by ESP32.
            self.assertEqual(esp.request_luna_set_angle(2.5), (False, "COMM_BAD_PARAMS"))

            # Locally invalid arguments never hit client.
            before_set = len(fake.requests_for("luna", "set_angle"))
            bad_angles: tuple[Any, ...] = (
                math.nan,
                math.inf,
                -math.inf,
                True,
                False,
                np.bool_(True),
                None,
                "0.1",
            )
            for bad in bad_angles:
                with self.subTest(bad_angle=bad):
                    self.assertEqual(
                        esp.request_luna_set_angle(bad), (False, "INVALID_ARGUMENT")
                    )
            self.assertEqual(len(fake.requests_for("luna", "set_angle")), before_set)

    def test_luna_end_to_end_obstacle_memory_odometry_shifting(self) -> None:
        fake = FakeRobotClient()
        clock = FakeClock(200.0)
        cfg = Esp32InterfaceConfig(
            poll_hz=200.0,
            max_cache_age_s=1.0,
            enable_imu=False,
            enable_odometry=True,
            enable_luna=True,
            luna_poll_divider=1,
        )
        memory = ObstacleMemory(ObstacleMemoryConfig(odometry_shifting=True))

        fake.push_luna_reply(fake._make_luna_reply([[0.50, 0.10]], age_us=5_000))
        fake.set_luna(fake._make_luna_reply([], age_us=5_000))

        with Esp32Interface(fake, config=cfg, clock=clock) as esp:
            self.assertTrue(_wait_until(lambda: esp.get_odom() is not None))
            self.assertTrue(fake.wait_for_luna_polls(1))
            p0 = esp.get_odom()
            lidar0 = esp.take_lidar_cloud()
            assert p0 is not None and lidar0 is not None
            self.assertEqual(len(lidar0), 1)

            snap0 = memory.update(
                t_now=clock.now, odom_pose=p0, lidar_points=lidar0
            )
            self.assertEqual(len(snap0), 1)
            self.assertEqual(snap0.tags[0], PointTag.OBSTACLE)

            # Advance robot +0.10 m along +X; stored obstacle shifts to [0.40, 0.10].
            clock.now += 0.1
            fake.set_odom(
                fake._make_odom_reply(
                    x=0.10, y=0.0, yaw=0.0, sampled_at_us=1_100_000, reset_epoch=1
                )
            )
            self.assertTrue(
                _wait_until(
                    lambda: (o := esp.get_odom()) is not None
                    and math.isclose(o.x, 0.10)
                )
            )
            p1 = esp.get_odom()
            lidar1 = esp.take_lidar_cloud()
            assert p1 is not None and lidar1 is not None
            self.assertEqual(len(lidar1), 0)

            shifted = memory.update(
                t_now=clock.now, odom_pose=p1, lidar_points=lidar1
            )
            self.assertEqual(len(shifted), 1)
            self.assertEqual(shifted.tags[0], PointTag.OBSTACLE)
            np.testing.assert_allclose(shifted.xy[0], [0.40, 0.10], atol=1e-6)

        # After stop(), cached lidar state and inbox are cleared.
        self.assertIsNone(esp.get_lidar_cloud())
        self.assertIsNone(esp.take_lidar_cloud())

    def test_luna_stale_inbox_rows_evicted_across_open_space_and_partial_aging(
        self,
    ) -> None:
        fake = FakeRobotClient()
        clock = FakeClock(10.0)
        cfg = Esp32InterfaceConfig(
            max_esp_age_us=250_000,
            max_cache_age_s=0.50,
            enable_imu=False,
            enable_odometry=False,
            enable_luna=True,
        )
        esp = Esp32Interface(fake, config=cfg, clock=clock)
        memory = ObstacleMemory(
            ObstacleMemoryConfig(t_decay_s=4.5, odometry_shifting=True)
        )

        # Batch arrives at t=10.0 (t_sample=9.995) and is not drained for 10 s.
        fake.push_luna_reply(fake._make_luna_reply([[0.50, 0.0]], age_us=5_000))
        esp._poll_luna()

        # Open-space reply arrives 10 s later: sensor is fresh, but old hit must be evicted.
        clock.now = 20.0
        fake.push_luna_reply(fake._make_luna_reply([], age_us=4_000))
        esp._poll_luna()

        drained = esp.take_lidar_cloud()
        assert drained is not None
        self.assertEqual(len(drained), 0)
        self.assertAlmostEqual(drained.timestamp, 19.996)

        snap = memory.update(t_now=20.0, lidar_points=drained)
        self.assertEqual(len(snap), 0)

        # Partial aging: older batch (> max_cache_age_s) evicted while newer batch survives.
        clock.now = 30.0
        fake.push_luna_reply(fake._make_luna_reply([[0.40, 0.0]], age_us=0))
        esp._poll_luna()

        clock.now = 30.4
        fake.push_luna_reply(fake._make_luna_reply([[0.60, 0.1]], age_us=0))
        esp._poll_luna()

        clock.now = 30.6
        partial = esp.take_lidar_cloud()
        assert partial is not None
        self.assertEqual(len(partial), 1)
        np.testing.assert_allclose(partial.xy, [[0.60, 0.1]])
        np.testing.assert_allclose(partial.timestamps, [30.4])
        self.assertAlmostEqual(partial.timestamp, 30.4)

    def test_interrupted_luna_command_is_cancelled_and_never_dispatched(self) -> None:
        fake = FakeRobotClient()
        self.addCleanup(fake.release_imu_pause)
        clock = FakeClock(1400.0)
        cfg = Esp32InterfaceConfig(
            poll_hz=100.0, enable_imu=True, enable_odometry=False, enable_luna=False
        )

        with Esp32Interface(fake, config=cfg, clock=clock) as esp:
            self.assertTrue(fake.pause_next_imu())
            try:
                with mock.patch.object(
                    threading.Event, "wait", side_effect=KeyboardInterrupt
                ):
                    with self.assertRaises(KeyboardInterrupt):
                        esp.request_luna_start_sweep(timeout_s=2.0)
            finally:
                fake.release_imu_pause()

            self.assertTrue(fake.wait_for_imu_polls(2))
            self.assertEqual(fake.requests_for("luna", "start_sweep"), [])

    def test_request_pause_in_place_waits_for_landing_without_stop_or_disable_pwm(
        self,
    ) -> None:
        fake = FakeRobotClient()
        clock = FakeClock(1500.0)
        cfg = Esp32InterfaceConfig(
            poll_hz=200.0, enable_imu=True, enable_odometry=False
        )
        # Stale pre-zero walking status (non-zero requested_motion) must be ignored even if legs are STANCE.
        fake._status = {
            "state": "STATE_WALKING",
            "start_active": True,
            "requested_motion": {"forward_m_s": 0.015, "yaw_rate_rad_s": 0.0},
            "leg": {
                k: {"phase": "STANCE"} for k in ("FL", "FR", "RL", "RR")
            },
        }

        def _land_after_zero() -> None:
            self.assertTrue(fake.wait_for_motion_count(1, timeout_s=1.0))
            with fake._lock:
                fake._status = {
                    "state": "STATE_WALKING",
                    "start_active": True,
                    "requested_motion": {"forward_m_s": 0.0, "yaw_rate_rad_s": 0.0},
                    "leg": {
                        "FL": {"phase": "SWING"},
                        "FR": {"phase": "STANCE"},
                        "RL": {"phase": "STANCE"},
                        "RR": {"phase": "STANCE"},
                    },
                }
            time.sleep(0.03)
            with fake._lock:
                fake._status = {
                    "state": "STATE_WALKING",
                    "start_active": True,
                    "requested_motion": {"forward_m_s": 0.0, "yaw_rate_rad_s": 0.0},
                    "leg": {
                        k: {"phase": "STANCE"} for k in ("FL", "FR", "RL", "RR")
                    },
                }

        with Esp32Interface(fake, config=cfg, clock=clock) as esp:
            lander = threading.Thread(target=_land_after_zero, daemon=True)
            lander.start()
            ok, code = esp.request_pause_in_place(wait_landing=True, timeout_s=1.0)
            lander.join(timeout=1.0)
            self.assertEqual((ok, code), (True, "PAUSED_IN_PLACE"))

            with fake._lock:
                fake._status = {"state": "STATE_STANDING", "start_active": True}
            self.assertEqual(
                esp.request_pause_in_place(wait_landing=True, timeout_s=0.5),
                (True, "PAUSED_IN_PLACE"),
            )

            self.assertEqual(
                fake.motion_calls[0],
                {"forward_m_s": 0.0, "yaw_rate_rad_s": 0.0},
            )
            self.assertEqual(fake.requests_for("locomotion", "stop"), [])
            self.assertEqual(fake.requests_for("locomotion", "disable_pwm"), [])

    def test_request_pause_in_place_landing_timeout_when_still_walking(self) -> None:
        fake = FakeRobotClient()
        clock = FakeClock(1600.0)
        cfg = Esp32InterfaceConfig(
            poll_hz=200.0, enable_imu=True, enable_odometry=False
        )
        fake._status = {
            "state": "STATE_WALKING",
            "start_active": True,
            "requested_motion": {"forward_m_s": 0.0, "yaw_rate_rad_s": 0.0},
            "leg": {
                "FL": {"phase": "SWING"},
                "FR": {"phase": "STANCE"},
                "RL": {"phase": "STANCE"},
                "RR": {"phase": "STANCE"},
            },
        }
        with Esp32Interface(fake, config=cfg, clock=clock) as esp:
            ok, code = esp.request_pause_in_place(wait_landing=True, timeout_s=0.05)
            self.assertEqual((ok, code), (True, "PAUSE_SENT_LANDING_TIMEOUT"))
            self.assertEqual(
                fake.motion_calls[-1],
                {"forward_m_s": 0.0, "yaw_rate_rad_s": 0.0},
            )
            self.assertEqual(fake.requests_for("locomotion", "stop"), [])
            self.assertEqual(fake.requests_for("locomotion", "disable_pwm"), [])

    def test_request_pause_in_place_propagates_set_motion_rejection(self) -> None:
        fake = FakeRobotClient()
        clock = FakeClock(1700.0)
        cfg = Esp32InterfaceConfig(
            poll_hz=200.0, enable_imu=True, enable_odometry=False
        )
        fake.set_motion_reply = (False, "LOCO_NOT_ALLOWED")
        with Esp32Interface(fake, config=cfg, clock=clock) as esp:
            self.assertEqual(
                esp.request_pause_in_place(wait_landing=True, timeout_s=0.5),
                (False, "LOCO_NOT_ALLOWED"),
            )
            self.assertEqual(fake.requests_for("locomotion", "stop"), [])
            self.assertEqual(fake.requests_for("locomotion", "disable_pwm"), [])


if __name__ == "__main__":
    unittest.main()
