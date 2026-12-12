from __future__ import annotations

import copy
import math
import threading
import time
import unittest
from typing import Any

import numpy as np

from rpi.contracts import PointCloud, PointTag
from rpi.esp32_comm.esp32_interface import (
    Esp32Interface,
    Esp32InterfaceConfig,
)
from rpi.point_memory.obstacle_memory import ObstacleMemory, ObstacleMemoryConfig


class FakeClock:
    def __init__(self, start: float = 100.0) -> None:
        self.now = start

    def __call__(self) -> float:
        return self.now


class FakeRobotClient:
    """In-memory fake matching RobotClientProtocol and the ESP32 JSON wire contract."""

    def __init__(self) -> None:
        self.connected = False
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

    def set_imu(self, reply: dict[str, Any]) -> None:
        with self._lock:
            self._imu_reply = reply

    def set_odom(self, reply: dict[str, Any]) -> None:
        with self._lock:
            self._odom_reply = reply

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

    def connect(self) -> None:
        self.connected = True

    def close(self) -> None:
        self.connected = False

    def get_imu(self) -> dict[str, Any]:
        with self._lock:
            return self._imu_reply

    def latest_status(self) -> tuple[dict[str, Any], float]:
        with self._lock:
            return copy.deepcopy(self._status), 0.01

    def request(
        self, module: str, command: str, params: dict[str, Any] | None = None
    ) -> dict[str, Any]:
        del params
        with self._lock:
            self._next_id += 1
            req_id = self._next_id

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

    def test_obstacle_memory_shifts_with_esp32_odom(self) -> None:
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


if __name__ == "__main__":
    unittest.main()
