from __future__ import annotations

import dataclasses
import math
import unittest

import numpy as np

from pc.pc_wifi_receiver import PCWifiReceiver
from rpi.contracts import (
    GoalObservation,
    MotionCommand,
    NavState,
    PointCloud,
    SystemEvent,
    SystemState,
    SystemStatus,
    TaskAction,
    TaskRequest,
    TeleopMotionCommand,
    TelemetryPacket,
)
from rpi.rpi_pc_comm.rpi_wifi_sender import RPiWifiSender, SenderConfig


class TestMotionCommandUnchangedAndTeleopCommand(unittest.TestCase):
    def test_base_motion_command_contract_is_untouched(self) -> None:
        field_names = tuple(f.name for f in dataclasses.fields(MotionCommand))
        self.assertEqual(
            field_names, ("forward_m_s", "turn_rad_s", "timestamp", "source")
        )
        cmd = MotionCommand(0.05, -0.2)
        self.assertEqual(cmd.forward_m_s, 0.05)
        self.assertEqual(cmd.turn_rad_s, -0.2)
        self.assertEqual(cmd.timestamp, 0.0)
        self.assertEqual(cmd.source, "AUTONOMOUS")

    def test_teleop_motion_command_inherits_and_defaults_to_zero(self) -> None:
        cmd = TeleopMotionCommand(0.08, 0.35)
        self.assertIsInstance(cmd, MotionCommand)
        self.assertEqual(cmd.forward_m_s, 0.08)
        self.assertEqual(cmd.turn_rad_s, 0.35)
        self.assertEqual(cmd.lateral_m_s, 0.0)
        self.assertEqual(cmd.roll_rad, 0.0)
        self.assertEqual(cmd.pitch_rad, 0.0)
        self.assertEqual(cmd.height_offset_m, 0.0)
        self.assertEqual(cmd.timestamp, 0.0)
        self.assertEqual(cmd.source, "AUTONOMOUS")

    def test_teleop_motion_command_full_fields_and_immutability(self) -> None:
        cmd = TeleopMotionCommand(
            forward_m_s=0.08,
            turn_rad_s=-0.35,
            lateral_m_s=0.05,
            roll_rad=0.1,
            pitch_rad=-0.15,
            height_offset_m=0.02,
            timestamp=12.5,
            source="MANUAL",
        )
        self.assertAlmostEqual(cmd.lateral_m_s, 0.05)
        self.assertAlmostEqual(cmd.roll_rad, 0.1)
        self.assertAlmostEqual(cmd.pitch_rad, -0.15)
        self.assertAlmostEqual(cmd.height_offset_m, 0.02)
        self.assertEqual(cmd.source, "MANUAL")

        with self.assertRaises(dataclasses.FrozenInstanceError):
            cmd.pitch_rad = 0.0  # type: ignore[misc]

    def test_teleop_motion_command_rejects_invalid_numeric_fields(self) -> None:
        for field_name in (
            "forward_m_s",
            "turn_rad_s",
            "lateral_m_s",
            "roll_rad",
            "pitch_rad",
            "height_offset_m",
            "timestamp",
        ):
            for bad_val in (math.nan, math.inf, -math.inf):
                with self.subTest(field=field_name, value=bad_val):
                    with self.assertRaises(ValueError):
                        TeleopMotionCommand(**{field_name: bad_val})
            for bad_bool in (True, False, np.bool_(True)):
                with self.subTest(field=field_name, value=bad_bool):
                    with self.assertRaises(TypeError):
                        TeleopMotionCommand(**{field_name: bad_bool})

    def test_teleop_motion_command_serializes_with_existing_wifi_sender(self) -> None:
        receiver = PCWifiReceiver()
        receiver.config.bind_ip = "127.0.0.1"
        receiver.config.port = 0
        receiver.config.timeout_s = 0.2
        receiver.start()
        self.addCleanup(receiver.close)
        assert receiver._sock is not None
        bound_port = int(receiver._sock.getsockname()[1])

        sender = RPiWifiSender(SenderConfig(pc_ip="127.0.0.1", port=bound_port))
        sender.connect()
        self.addCleanup(sender.close)

        teleop_cmd = TeleopMotionCommand(
            forward_m_s=0.08,
            turn_rad_s=-0.35,
            lateral_m_s=0.05,
            roll_rad=0.1,
            pitch_rad=-0.1,
            height_offset_m=0.02,
            timestamp=4.5,
            source="MANUAL",
        )
        pkt = TelemetryPacket(
            point_cloud=PointCloud.empty(4.5),
            motion_command=teleop_cmd,
            nav_state=None,
            goal=GoalObservation.not_detected(4.5),
        )
        self.assertTrue(sender.send(pkt))

        received = receiver.receive()
        self.assertIsNotNone(received)
        assert received is not None
        self.assertIsInstance(received.motion_command, MotionCommand)
        assert received.motion_command is not None
        self.assertAlmostEqual(received.motion_command.forward_m_s, 0.08)
        self.assertAlmostEqual(received.motion_command.turn_rad_s, -0.35)
        self.assertEqual(received.motion_command.source, "MANUAL")


class TestCoordinatorContracts(unittest.TestCase):
    def test_enums_have_expected_members(self) -> None:
        self.assertEqual(
            {s.value for s in SystemState},
            {
                "IDLE",
                "AUTONOMOUS_SEARCH",
                "MANUAL_GOAL",
                "MANUAL_TELEOP",
                "FAULT_STOP",
            },
        )
        self.assertEqual({a.value for a in TaskAction}, {"START", "STOP"})
        self.assertEqual(
            {e.value for e in SystemEvent},
            {"IDLE", "RUNNING", "COMPLETED", "STOPPED", "REJECTED", "FAULT"},
        )

    def test_task_request_start_and_stop_helpers(self) -> None:
        req = TaskRequest.start(
            SystemState.MANUAL_GOAL,
            distance_m=0.25,
            angle_rad=-0.5,
            speed_m_s=0.1,
            turn_rad_s=0.3,
            use_odometry=True,
            timestamp=10.0,
        )
        self.assertEqual(req.action, TaskAction.START)
        self.assertEqual(req.target_state, SystemState.MANUAL_GOAL)
        self.assertAlmostEqual(req.distance_m, 0.25)
        self.assertAlmostEqual(req.angle_rad, -0.5)
        self.assertAlmostEqual(req.speed_m_s or 0.0, 0.1)
        self.assertAlmostEqual(req.turn_rad_s or 0.0, 0.3)
        self.assertTrue(req.use_odometry)
        self.assertAlmostEqual(req.timestamp, 10.0)

        stop_req = TaskRequest.stop(timestamp=11.0)
        self.assertEqual(stop_req.action, TaskAction.STOP)
        self.assertIsNone(stop_req.target_state)
        self.assertAlmostEqual(stop_req.timestamp, 11.0)

        # STOP forces target_state to None even if passed explicitly.
        stop_forced = TaskRequest(
            action=TaskAction.STOP, target_state=SystemState.AUTONOMOUS_SEARCH
        )
        self.assertIsNone(stop_forced.target_state)

    def test_task_request_validation_rejects_bad_inputs(self) -> None:
        with self.assertRaises(TypeError):
            TaskRequest(action="START")  # type: ignore[arg-type]

        for bad_target in (None, SystemState.IDLE, SystemState.FAULT_STOP):
            with self.subTest(bad_target=bad_target):
                with self.assertRaises(ValueError):
                    TaskRequest(action=TaskAction.START, target_state=bad_target)

        for bad_speed in (0.0, -0.1, math.nan, math.inf):
            with self.subTest(bad_speed=bad_speed):
                with self.assertRaises(ValueError):
                    TaskRequest.start(SystemState.MANUAL_GOAL, speed_m_s=bad_speed)

        for bad_turn in (0.0, -0.2, math.nan, math.inf):
            with self.subTest(bad_turn=bad_turn):
                with self.assertRaises(ValueError):
                    TaskRequest.start(SystemState.MANUAL_GOAL, turn_rad_s=bad_turn)

        for bad_odom in (1, 0, "true", None):
            with self.subTest(bad_odom=bad_odom):
                with self.assertRaises(TypeError):
                    TaskRequest.start(
                        SystemState.MANUAL_GOAL,
                        use_odometry=bad_odom,  # type: ignore[arg-type]
                    )

        with self.assertRaises(TypeError):
            TaskRequest.start(
                SystemState.MANUAL_GOAL, distance_m=True  # type: ignore[arg-type]
            )
        with self.assertRaises(ValueError):
            TaskRequest.start(SystemState.MANUAL_GOAL, angle_rad=math.nan)

    def test_system_status_validation_and_immutability(self) -> None:
        status = SystemStatus(
            state=SystemState.AUTONOMOUS_SEARCH,
            event=SystemEvent.RUNNING,
            message="Searching",
            nav_state=NavState.SEARCH,
            timestamp=3.25,
        )
        self.assertEqual(status.state, SystemState.AUTONOMOUS_SEARCH)
        self.assertEqual(status.event, SystemEvent.RUNNING)
        self.assertEqual(status.nav_state, NavState.SEARCH)

        with self.assertRaises(dataclasses.FrozenInstanceError):
            status.message = "changed"  # type: ignore[misc]

        with self.assertRaises(TypeError):
            SystemStatus(
                state="IDLE",  # type: ignore[arg-type]
                event=SystemEvent.IDLE,
            )
        with self.assertRaises(TypeError):
            SystemStatus(
                state=SystemState.IDLE,
                event="IDLE",  # type: ignore[arg-type]
            )
        with self.assertRaises(TypeError):
            SystemStatus(
                state=SystemState.IDLE,
                event=SystemEvent.IDLE,
                message=123,  # type: ignore[arg-type]
            )
        with self.assertRaises(TypeError):
            SystemStatus(
                state=SystemState.IDLE,
                event=SystemEvent.IDLE,
                nav_state="SEARCH",  # type: ignore[arg-type]
            )
        with self.assertRaises(ValueError):
            SystemStatus(
                state=SystemState.IDLE,
                event=SystemEvent.IDLE,
                timestamp=math.nan,
            )


if __name__ == "__main__":
    unittest.main()
