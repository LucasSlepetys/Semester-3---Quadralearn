from __future__ import annotations

import json
import unittest
import urllib.error
import urllib.request
from unittest import mock

import numpy as np

from rpi import main as rpi_main
from rpi.config import DEFAULT_CMD_PORT, DEFAULT_PC_IP, DEFAULT_TELEMETRY_PORT, DEFAULT_TELEOP_PORT
from rpi.contracts import (
    GoalObservation,
    MotionCommand,
    NavState,
    PointCloud,
    PointTag,
    SystemEvent,
    SystemState,
    TaskRequest,
    TelemetryPacket,
)
from rpi.coordinator.system_coordinator import SystemCoordinator
from rpi.coordinator.tasks import (
    BaseTask,
    SensorSnapshot,
    SequenceTask,
    TaskOutcome,
    TaskStepResult,
    build_routine_steps,
)
from rpi.esp32_comm.esp32_interface import Esp32InterfaceConfig
from rpi.pc_comm.command_server import CommandServer


def _sensors(t_now: float) -> SensorSnapshot:
    return SensorSnapshot(
        t_now=t_now,
        camera_cloud=PointCloud.empty(t_now),
        goal_obs=GoalObservation.not_detected(t_now),
    )


class _SpyTask(BaseTask):
    def __init__(
        self,
        cmd_fwd: float = 0.05,
        nav_state: NavState | None = None,
    ) -> None:
        self.cmd_fwd = cmd_fwd
        self.nav_state = nav_state
        self.enter_calls: int = 0
        self.step_calls: int = 0
        self.exit_calls: int = 0
        self.next_outcome: TaskOutcome = TaskOutcome.RUNNING
        self.next_message: str = ""
        self.last_request: TaskRequest | None = None

    def enter(self, request: TaskRequest, sensors: SensorSnapshot) -> None:
        del sensors
        self.enter_calls += 1
        self.last_request = request

    def step(self, sensors: SensorSnapshot) -> TaskStepResult:
        self.step_calls += 1
        cmd = MotionCommand(
            forward_m_s=self.cmd_fwd,
            turn_rad_s=0.0,
            timestamp=sensors.t_now,
            source="SPY",
        )
        return TaskStepResult(
            command=cmd,
            outcome=self.next_outcome,
            message=self.next_message,
            nav_state=self.nav_state,
        )

    def exit(self) -> None:
        self.exit_calls += 1


class _SpyTelemetrySender:
    def __init__(self) -> None:
        self.packets: list[TelemetryPacket] = []

    def send(self, packet: TelemetryPacket) -> bool:
        self.packets.append(packet)
        return True


class TestSystemCoordinator(unittest.TestCase):
    def test_idle_and_stop_noop_and_dispatches_every_tick(self) -> None:
        auto_task = _SpyTask(cmd_fwd=0.06, nav_state=NavState.SEARCH)
        sink_cmds: list[MotionCommand] = []
        telemetry = _SpyTelemetrySender()
        coord = SystemCoordinator(
            tasks={SystemState.AUTONOMOUS_SEARCH: auto_task},
            telemetry_sender=telemetry,  # type: ignore[arg-type]
            locomotion_sink=sink_cmds.append,
        )

        self.assertEqual(coord.state, SystemState.IDLE)
        self.assertEqual(coord.status.event, SystemEvent.IDLE)

        cmd1, st1 = coord.step(_sensors(1.0))
        self.assertEqual(st1.state, SystemState.IDLE)
        self.assertEqual(st1.event, SystemEvent.IDLE)
        self.assertEqual(cmd1.forward_m_s, 0.0)
        self.assertEqual(cmd1.source, "COORDINATOR")

        # STOP in IDLE is a no-op.
        cmd2, st2 = coord.step(_sensors(1.1), pending_request=TaskRequest.stop(1.1))
        self.assertEqual(st2.state, SystemState.IDLE)
        self.assertEqual(st2.event, SystemEvent.IDLE)
        self.assertEqual(cmd2.forward_m_s, 0.0)

        self.assertEqual(len(sink_cmds), 2)
        self.assertEqual(len(telemetry.packets), 2)
        self.assertEqual(auto_task.enter_calls, 0)

    def test_start_busy_rejection_and_explicit_stop(self) -> None:
        auto_task = _SpyTask(cmd_fwd=0.06, nav_state=NavState.SEARCH)
        teleop_task = _SpyTask(cmd_fwd=0.08)
        sink_cmds: list[MotionCommand] = []
        coord = SystemCoordinator(
            tasks={
                SystemState.AUTONOMOUS_SEARCH: auto_task,
                SystemState.MANUAL_TELEOP: teleop_task,
            },
            locomotion_sink=sink_cmds.append,
        )

        # IDLE -> START(AUTONOMOUS_SEARCH)
        cmd, st = coord.step(
            _sensors(1.0),
            pending_request=TaskRequest.start(SystemState.AUTONOMOUS_SEARCH),
        )
        self.assertEqual(st.state, SystemState.AUTONOMOUS_SEARCH)
        self.assertEqual(st.event, SystemEvent.RUNNING)
        self.assertEqual(st.nav_state, NavState.SEARCH)
        self.assertAlmostEqual(cmd.forward_m_s, 0.06)
        self.assertEqual(auto_task.enter_calls, 1)
        self.assertEqual(auto_task.step_calls, 1)

        # Busy rejection: START(MANUAL_TELEOP) while AUTONOMOUS_SEARCH runs.
        cmd_rej, st_rej = coord.step(
            _sensors(1.1),
            pending_request=TaskRequest.start(SystemState.MANUAL_TELEOP),
        )
        self.assertEqual(st_rej.state, SystemState.AUTONOMOUS_SEARCH)
        self.assertEqual(st_rej.event, SystemEvent.REJECTED)
        self.assertIn("AUTONOMOUS_SEARCH", st_rej.message)
        self.assertEqual(auto_task.exit_calls, 0)
        self.assertEqual(teleop_task.enter_calls, 0)
        self.assertAlmostEqual(cmd_rej.forward_m_s, 0.06)  # Uninterrupted.

        # Explicit STOP -> calls exit(), zero cmd, IDLE + STOPPED.
        cmd_stop, st_stop = coord.step(
            _sensors(1.2), pending_request=TaskRequest.stop(1.2)
        )
        self.assertEqual(st_stop.state, SystemState.IDLE)
        self.assertEqual(st_stop.event, SystemEvent.STOPPED)
        self.assertEqual(auto_task.exit_calls, 1)
        self.assertEqual(cmd_stop.forward_m_s, 0.0)
        self.assertEqual(cmd_stop.turn_rad_s, 0.0)
        self.assertEqual(cmd_stop.source, "COORDINATOR")
        self.assertIs(type(cmd_stop), MotionCommand)

    def test_completed_returns_to_idle_and_accepts_immediate_next_start(self) -> None:
        goal_task = _SpyTask(cmd_fwd=0.05)
        teleop_task = _SpyTask(cmd_fwd=0.08)
        coord = SystemCoordinator(
            tasks={
                SystemState.MANUAL_GOAL: goal_task,
                SystemState.MANUAL_TELEOP: teleop_task,
            }
        )

        coord.step(
            _sensors(1.0),
            pending_request=TaskRequest.start(SystemState.MANUAL_GOAL, distance_m=0.1),
        )
        goal_task.next_outcome = TaskOutcome.COMPLETED
        goal_task.next_message = "Done"
        cmd_done, st_done = coord.step(_sensors(1.1))
        self.assertEqual(st_done.state, SystemState.IDLE)
        self.assertEqual(st_done.event, SystemEvent.COMPLETED)
        self.assertEqual(goal_task.exit_calls, 1)
        self.assertEqual(cmd_done.forward_m_s, 0.0)
        self.assertEqual(cmd_done.source, "COORDINATOR")

        # Immediately accept next START without requiring STOP.
        cmd_next, st_next = coord.step(
            _sensors(1.2),
            pending_request=TaskRequest.start(SystemState.MANUAL_TELEOP),
        )
        self.assertEqual(st_next.state, SystemState.MANUAL_TELEOP)
        self.assertEqual(st_next.event, SystemEvent.RUNNING)
        self.assertEqual(teleop_task.enter_calls, 1)
        self.assertAlmostEqual(cmd_next.forward_m_s, 0.08)

    def test_fault_latches_fault_stop_until_explicit_stop(self) -> None:
        goal_task = _SpyTask(cmd_fwd=0.05)
        coord = SystemCoordinator(tasks={SystemState.MANUAL_GOAL: goal_task})

        coord.step(
            _sensors(1.0),
            pending_request=TaskRequest.start(SystemState.MANUAL_GOAL, distance_m=0.1),
        )
        goal_task.next_outcome = TaskOutcome.FAULT
        goal_task.next_message = "Sensor lost"
        cmd_f, st_f = coord.step(_sensors(1.1))
        self.assertEqual(st_f.state, SystemState.FAULT_STOP)
        self.assertEqual(st_f.event, SystemEvent.FAULT)
        self.assertEqual(goal_task.exit_calls, 1)
        self.assertEqual(cmd_f.forward_m_s, 0.0)

        # START is rejected while in FAULT_STOP.
        cmd_rej, st_rej = coord.step(
            _sensors(1.2),
            pending_request=TaskRequest.start(SystemState.MANUAL_GOAL, distance_m=0.1),
        )
        self.assertEqual(st_rej.state, SystemState.FAULT_STOP)
        self.assertEqual(st_rej.event, SystemEvent.REJECTED)
        self.assertEqual(cmd_rej.forward_m_s, 0.0)
        self.assertEqual(goal_task.enter_calls, 1)

        # Explicit STOP clears fault latch back to IDLE.
        cmd_clr, st_clr = coord.step(
            _sensors(1.3), pending_request=TaskRequest.stop(1.3)
        )
        self.assertEqual(st_clr.state, SystemState.IDLE)
        self.assertEqual(st_clr.event, SystemEvent.IDLE)
        self.assertIn("Fault cleared", st_clr.message)
        self.assertEqual(cmd_clr.forward_m_s, 0.0)

    def test_unregistered_task_rejected_and_shutdown_cleans_up(self) -> None:
        auto_task = _SpyTask(cmd_fwd=0.05)
        sink_cmds: list[MotionCommand] = []
        coord = SystemCoordinator(
            tasks={SystemState.AUTONOMOUS_SEARCH: auto_task},
            locomotion_sink=sink_cmds.append,
        )

        # Unregistered task state rejected in IDLE.
        _, st_unreg = coord.step(
            _sensors(1.0),
            pending_request=TaskRequest.start(SystemState.MANUAL_TELEOP),
        )
        self.assertEqual(st_unreg.state, SystemState.IDLE)
        self.assertEqual(st_unreg.event, SystemEvent.REJECTED)

        coord.step(
            _sensors(1.1),
            pending_request=TaskRequest.start(SystemState.AUTONOMOUS_SEARCH),
        )
        coord.shutdown()
        self.assertEqual(coord.state, SystemState.IDLE)
        self.assertEqual(auto_task.exit_calls, 1)
        self.assertEqual(sink_cmds[-1].forward_m_s, 0.0)

    def test_rpi_main_parse_args(self) -> None:
        args = rpi_main.parse_args(
            [
                "--pc-ip", "192.168.1.50",
                "--telemetry-port", "5005",
                "--teleop-port", "5006",
                "--cmd-port", "5010",
                "--initial-mode", "teleop",
                "--esp32-port", "/dev/ttyUSB0",
                "--avoidance-mode", "phase2",
                "--no-enable-yaw-comp",
                "--dry-run",
            ]
        )
        self.assertEqual(args.pc_ip, "192.168.1.50")
        self.assertEqual(args.telemetry_port, 5005)
        self.assertEqual(args.teleop_port, 5006)
        self.assertEqual(args.cmd_port, 5010)
        self.assertEqual(args.initial_mode, "teleop")
        self.assertEqual(args.esp32_port, "/dev/ttyUSB0")
        self.assertEqual(args.avoidance_mode, "phase2")
        self.assertFalse(args.enable_yaw_comp)
        self.assertTrue(args.dry_run)

        defaults = rpi_main.parse_args([])
        self.assertEqual(defaults.pc_ip, DEFAULT_PC_IP)
        self.assertEqual(defaults.telemetry_port, DEFAULT_TELEMETRY_PORT)
        self.assertEqual(defaults.teleop_port, DEFAULT_TELEOP_PORT)
        self.assertEqual(defaults.cmd_port, DEFAULT_CMD_PORT)
        self.assertTrue(defaults.enable_telemetry)
        self.assertTrue(defaults.enable_teleop)
        self.assertTrue(defaults.enable_cmd_server)
        self.assertTrue(defaults.enable_odometry)
        self.assertTrue(defaults.enable_yaw_comp)
        self.assertEqual(defaults.avoidance_mode, "phase1")
        self.assertEqual(defaults.initial_mode, "idle")
        self.assertIsNone(defaults.esp32_port)
        self.assertFalse(defaults.dry_run)

        # Backwards-compatible aliases & --esp32-port without value.
        compat = rpi_main.parse_args(
            ["--esp32-port", "--avoidance-phase", "2", "--no-odometry-shifting", "--initial-mode", "manual_goal", "--goal-distance-m", "0.5"]
        )
        self.assertEqual(compat.esp32_port, "/dev/serial0")
        self.assertEqual(compat.avoidance_mode, "phase2")
        self.assertFalse(compat.enable_odometry)
        self.assertEqual(compat.initial_mode, "manual_goal")
        self.assertAlmostEqual(compat.goal_distance_m, 0.5)

        with self.assertRaises(SystemExit):
            rpi_main.parse_args(["--no-enable-teleop", "--initial-mode", "teleop"])

    def test_rpi_main_parse_args_enable_luna(self) -> None:
        defaults = rpi_main.parse_args([])
        self.assertFalse(defaults.enable_luna)

        enabled = rpi_main.parse_args(["--esp32-port", "/dev/serial0", "--enable-luna"])
        self.assertTrue(enabled.enable_luna)
        self.assertEqual(enabled.esp32_port, "/dev/serial0")

        disabled_explicit = rpi_main.parse_args(
            ["--esp32-port", "/dev/serial0", "--no-enable-luna"]
        )
        self.assertFalse(disabled_explicit.enable_luna)

        no_luna_without_port = rpi_main.parse_args(["--no-enable-luna"])
        self.assertFalse(no_luna_without_port.enable_luna)
        self.assertIsNone(no_luna_without_port.esp32_port)

        with self.assertRaises(SystemExit):
            rpi_main.parse_args(["--enable-luna"])

    def test_sync_luna_sweep_state_transitions_and_warning_logging(self) -> None:
        class _SpyEsp32:
            def __init__(self) -> None:
                self.calls: list[str] = []
                self.start_reply: tuple[bool, str] = (True, "COMM_OK")
                self.stop_reply: tuple[bool, str] = (True, "COMM_OK")

            def request_luna_start_sweep(self) -> tuple[bool, str]:
                self.calls.append("start")
                return self.start_reply

            def request_luna_stop_sweep(self) -> tuple[bool, str]:
                self.calls.append("stop")
                return self.stop_reply

        spy = _SpyEsp32()

        # Disabled or None ESP32 -> no-op.
        rpi_main._sync_luna_sweep_state(
            None, True, SystemState.IDLE, SystemState.AUTONOMOUS_SEARCH
        )
        rpi_main._sync_luna_sweep_state(
            spy, False, SystemState.IDLE, SystemState.AUTONOMOUS_SEARCH  # type: ignore[arg-type]
        )
        self.assertEqual(spy.calls, [])

        # Non-autonomous transitions -> no-op.
        rpi_main._sync_luna_sweep_state(
            spy, True, SystemState.IDLE, SystemState.MANUAL_TELEOP  # type: ignore[arg-type]
        )
        rpi_main._sync_luna_sweep_state(
            spy, True, SystemState.MANUAL_TELEOP, SystemState.IDLE  # type: ignore[arg-type]
        )
        rpi_main._sync_luna_sweep_state(
            spy, True, SystemState.IDLE, SystemState.MANUAL_GOAL  # type: ignore[arg-type]
        )
        self.assertEqual(spy.calls, [])

        # Enter AUTONOMOUS_SEARCH -> start; stay -> no-op; leave -> stop.
        rpi_main._sync_luna_sweep_state(
            spy, True, SystemState.IDLE, SystemState.AUTONOMOUS_SEARCH  # type: ignore[arg-type]
        )
        rpi_main._sync_luna_sweep_state(
            spy, True, SystemState.AUTONOMOUS_SEARCH, SystemState.AUTONOMOUS_SEARCH  # type: ignore[arg-type]
        )
        rpi_main._sync_luna_sweep_state(
            spy, True, SystemState.AUTONOMOUS_SEARCH, SystemState.IDLE  # type: ignore[arg-type]
        )
        rpi_main._sync_luna_sweep_state(
            spy, True, SystemState.AUTONOMOUS_SEARCH, SystemState.FAULT_STOP  # type: ignore[arg-type]
        )
        self.assertEqual(spy.calls, ["start", "stop", "stop"])

        # Rejected start/stop emits WARNING log.
        spy.start_reply = (False, "LUNA_HW_ERROR")
        with self.assertLogs(rpi_main._LOGGER, level="WARNING") as start_cm:
            rpi_main._sync_luna_sweep_state(
                spy, True, SystemState.IDLE, SystemState.AUTONOMOUS_SEARCH  # type: ignore[arg-type]
            )
        self.assertTrue(any("LUNA_HW_ERROR" in msg for msg in start_cm.output))

        spy.stop_reply = (False, "LUNA_NOT_INITIALIZED")
        with self.assertLogs(rpi_main._LOGGER, level="WARNING") as stop_cm:
            rpi_main._sync_luna_sweep_state(
                spy, True, SystemState.AUTONOMOUS_SEARCH, SystemState.IDLE  # type: ignore[arg-type]
            )
        self.assertTrue(any("LUNA_NOT_INITIALIZED" in msg for msg in stop_cm.output))

    def test_rpi_main_run_initial_mode_autonomous_starts_and_stops_luna_sweep(
        self,
    ) -> None:
        events: list[str] = []
        captured_config: list[Esp32InterfaceConfig | None] = []

        class _FakeCam:
            def __init__(
                self,
                target_hz: float = 8.0,
                imu_provider: object = None,
                config: object = None,
            ) -> None:
                del target_hz, imu_provider, config

            def start(self) -> None:
                events.append("cam_start")

            def get_latest(self) -> tuple[GoalObservation, PointCloud]:
                now = rpi_main.time.monotonic()
                return (GoalObservation.not_detected(now), PointCloud.empty(now))

            def stop(self) -> None:
                events.append("cam_stop")

        class _FakeEsp32:
            def __init__(self) -> None:
                self.is_healthy = False

            def start(self) -> None:
                self.is_healthy = True
                events.append("esp_start")

            def stop(self) -> None:
                self.is_healthy = False
                events.append("esp_stop")

            def get_tilt_rad(self) -> tuple[float, float]:
                return (0.0, 0.0)

            def get_odom(self) -> None:
                return None

            def take_lidar_cloud(self) -> PointCloud:
                events.append("take_lidar_cloud")
                return PointCloud.empty(1.0)

            def get_lidar_cloud(self) -> PointCloud:
                events.append("get_lidar_cloud")
                return PointCloud.empty(1.0)

            def send_motion_command(self, cmd: MotionCommand) -> None:
                del cmd

            def request_pause_in_place(self) -> tuple[bool, str]:
                events.append("pause_in_place")
                return (True, "PAUSED_IN_PLACE")

            def request_luna_start_sweep(self) -> tuple[bool, str]:
                events.append("start_sweep")
                return (True, "COMM_OK")

            def request_luna_stop_sweep(self) -> tuple[bool, str]:
                events.append("stop_sweep")
                return (True, "COMM_OK")

        fake_esp = _FakeEsp32()

        def _fake_from_port(
            port: str, baud: int = 115200, config: Esp32InterfaceConfig | None = None
        ) -> _FakeEsp32:
            del port, baud
            captured_config.append(config)
            return fake_esp

        with (
            mock.patch.object(rpi_main, "CameraInterface", _FakeCam),
            mock.patch.object(
                rpi_main.Esp32Interface, "from_port", side_effect=_fake_from_port
            ),
            mock.patch.object(
                rpi_main.time, "sleep", side_effect=KeyboardInterrupt
            ),
        ):
            rpi_main.run(
                hz=10.0,
                initial_mode="autonomous",
                esp32_port="/dev/serial0",
                enable_luna=True,
                enable_telemetry=False,
                enable_cmd_server=False,
            )

        self.assertEqual(len(captured_config), 1)
        assert captured_config[0] is not None
        self.assertTrue(captured_config[0].enable_luna)
        self.assertNotIn("get_lidar_cloud", events)
        self.assertEqual(
            events,
            [
                "esp_start",
                "cam_start",
                "take_lidar_cloud",
                "start_sweep",
                "pause_in_place",
                "stop_sweep",
                "cam_stop",
                "esp_stop",
            ],
        )

        # Shutdown stop_sweep failure logs a warning and still calls esp_stop.
        events.clear()
        fake_esp.request_luna_stop_sweep = lambda: (False, "LUNA_HW_ERROR")  # type: ignore[method-assign]
        with (
            mock.patch.object(rpi_main, "CameraInterface", _FakeCam),
            mock.patch.object(
                rpi_main.Esp32Interface, "from_port", side_effect=_fake_from_port
            ),
            mock.patch.object(
                rpi_main.time, "sleep", side_effect=KeyboardInterrupt
            ),
            self.assertLogs(rpi_main._LOGGER, level="WARNING") as shutdown_cm,
        ):
            rpi_main.run(
                hz=10.0,
                initial_mode="idle",
                esp32_port="/dev/serial0",
                enable_luna=True,
                enable_telemetry=False,
                enable_cmd_server=False,
            )
        self.assertTrue(any("LUNA_HW_ERROR" in msg for msg in shutdown_cm.output))
        self.assertNotIn("start_sweep", events)
        self.assertIn("esp_stop", events)

        # Direct programmatic run(enable_luna=True, esp32_port=None) fails fast.
        with mock.patch.object(rpi_main, "CameraInterface", _FakeCam):
            with self.assertRaises(ValueError):
                rpi_main.run(
                    initial_mode="idle",
                    esp32_port=None,
                    enable_luna=True,
                    enable_telemetry=False,
                    enable_cmd_server=False,
                )

        # Shutdown still stops Luna sweep & closes ESP32 even if cam.stop() raises.
        events.clear()

        class _FailingStopCam(_FakeCam):
            def stop(self) -> None:
                events.append("cam_stop_fail")
                raise RuntimeError("camera teardown failed")

        fake_esp_2 = _FakeEsp32()
        with (
            mock.patch.object(rpi_main, "CameraInterface", _FailingStopCam),
            mock.patch.object(
                rpi_main.Esp32Interface, "from_port", return_value=fake_esp_2
            ),
            mock.patch.object(
                rpi_main.time, "sleep", side_effect=KeyboardInterrupt
            ),
            self.assertLogs(rpi_main._LOGGER, level="WARNING") as cam_cm,
        ):
            rpi_main.run(
                hz=10.0,
                initial_mode="autonomous",
                esp32_port="/dev/serial0",
                enable_luna=True,
                enable_telemetry=False,
                enable_cmd_server=False,
            )
        self.assertTrue(any("stopping camera" in msg for msg in cam_cm.output))
        self.assertEqual(
            events,
            [
                "esp_start",
                "cam_start",
                "take_lidar_cloud",
                "start_sweep",
                "pause_in_place",
                "stop_sweep",
                "cam_stop_fail",
                "esp_stop",
            ],
        )

        # Even if a second KeyboardInterrupt hits request_luna_stop_sweep(), esp32.stop() runs.
        events.clear()
        fake_esp_3 = _FakeEsp32()

        def _interrupt_stop_sweep() -> tuple[bool, str]:
            events.append("stop_sweep_interrupt")
            raise KeyboardInterrupt

        fake_esp_3.request_luna_stop_sweep = _interrupt_stop_sweep  # type: ignore[method-assign]
        with (
            mock.patch.object(rpi_main, "CameraInterface", _FakeCam),
            mock.patch.object(
                rpi_main.Esp32Interface, "from_port", return_value=fake_esp_3
            ),
            mock.patch.object(
                rpi_main.time, "sleep", side_effect=KeyboardInterrupt
            ),
        ):
            with self.assertRaises(KeyboardInterrupt):
                rpi_main.run(
                    hz=10.0,
                    initial_mode="autonomous",
                    esp32_port="/dev/serial0",
                    enable_luna=True,
                    enable_telemetry=False,
                    enable_cmd_server=False,
                )
        self.assertEqual(
            events,
            [
                "esp_start",
                "cam_start",
                "take_lidar_cloud",
                "start_sweep",
                "pause_in_place",
                "stop_sweep_interrupt",
                "cam_stop",
                "esp_stop",
            ],
        )

    def test_dispatch_fallback_merges_lidar_and_camera_clouds(self) -> None:
        telemetry = _SpyTelemetrySender()
        coord = SystemCoordinator(
            tasks={},
            telemetry_sender=telemetry,  # type: ignore[arg-type]
        )

        cam_cloud = PointCloud.from_xy([[0.40, 0.10]], PointTag.BOUNDARY, 10.0)
        lidar_cloud = PointCloud.from_xy(
            [[0.55, -0.15], [0.65, 0.20]], PointTag.OBSTACLE, 10.05
        )

        # 1. lidar_cloud=None -> camera_cloud unchanged.
        coord.step(
            SensorSnapshot(
                t_now=10.0,
                camera_cloud=cam_cloud,
                goal_obs=GoalObservation.not_detected(10.0),
                lidar_cloud=None,
            )
        )
        self.assertIs(telemetry.packets[-1].point_cloud, cam_cloud)

        # 2. Empty lidar_cloud -> camera_cloud unchanged.
        coord.step(
            SensorSnapshot(
                t_now=10.02,
                camera_cloud=cam_cloud,
                goal_obs=GoalObservation.not_detected(10.02),
                lidar_cloud=PointCloud.empty(10.02),
            )
        )
        self.assertIs(telemetry.packets[-1].point_cloud, cam_cloud)

        # 3. Non-empty lidar + empty camera -> lidar_cloud directly.
        coord.step(
            SensorSnapshot(
                t_now=10.05,
                camera_cloud=PointCloud.empty(10.05),
                goal_obs=GoalObservation.not_detected(10.05),
                lidar_cloud=lidar_cloud,
            )
        )
        self.assertIs(telemetry.packets[-1].point_cloud, lidar_cloud)

        # 4. Both non-empty -> concatenated (obstacles then boundaries), preserving per-point timestamps.
        coord.step(
            SensorSnapshot(
                t_now=10.10,
                camera_cloud=cam_cloud,
                goal_obs=GoalObservation.not_detected(10.10),
                lidar_cloud=lidar_cloud,
            )
        )
        merged = telemetry.packets[-1].point_cloud
        self.assertEqual(len(merged), 3)
        np.testing.assert_allclose(
            merged.xy, [[0.55, -0.15], [0.65, 0.20], [0.40, 0.10]]
        )
        np.testing.assert_array_equal(
            merged.tags, [PointTag.OBSTACLE, PointTag.OBSTACLE, PointTag.BOUNDARY]
        )
        np.testing.assert_allclose(merged.timestamps, [10.05, 10.05, 10.0])
        self.assertAlmostEqual(merged.timestamp, 10.05)

    def test_sequence_task_routines_and_stop_interruption(self) -> None:
        coord = SystemCoordinator(tasks={SystemState.SEQUENCE: SequenceTask()})

        # R1: stand(2.0 s) -> +1.0 m -> -1.0 m
        r1_steps = build_routine_steps("r1", stand_s=2.0)
        cmd, st = coord.step(
            _sensors(0.0),
            pending_request=TaskRequest.start(SystemState.SEQUENCE, sequence_steps=r1_steps),
        )
        self.assertEqual((st.state, st.event), (SystemState.SEQUENCE, SystemEvent.RUNNING))
        self.assertEqual((cmd.forward_m_s, cmd.turn_rad_s), (0.0, 0.0))

        cmd, _ = coord.step(_sensors(2.0))
        self.assertGreater(cmd.forward_m_s, 0.0)
        cmd, _ = coord.step(_sensors(70.0))
        self.assertLess(cmd.forward_m_s, 0.0)
        cmd, st = coord.step(_sensors(140.0))
        self.assertEqual((st.state, st.event), (SystemState.IDLE, SystemEvent.COMPLETED))
        self.assertEqual(cmd.forward_m_s, 0.0)

        # R2: combined +0.015 m/s + +0.060 rad/s arc for duration_s
        r2_steps = build_routine_steps("r2", duration_s=10.0)
        cmd, st = coord.step(
            _sensors(200.0),
            pending_request=TaskRequest.start(SystemState.SEQUENCE, sequence_steps=r2_steps),
        )
        self.assertAlmostEqual(cmd.forward_m_s, 0.015)
        self.assertAlmostEqual(cmd.turn_rad_s, 0.060)
        _, st = coord.step(_sensors(210.0))
        self.assertEqual((st.state, st.event), (SystemState.IDLE, SystemEvent.COMPLETED))

        # R7: alternating +0.5/-0.5 m with max duration & immediate STOP interruption
        r7_steps = build_routine_steps("r7")
        cmd, st = coord.step(
            _sensors(300.0),
            pending_request=TaskRequest.start(
                SystemState.SEQUENCE, sequence_steps=r7_steps, sequence_repeat=10, sequence_max_duration_s=1800.0
            ),
        )
        self.assertGreater(cmd.forward_m_s, 0.0)
        cmd_stop, st_stop = coord.step(_sensors(301.0), pending_request=TaskRequest.stop(301.0))
        self.assertEqual((st_stop.state, st_stop.event), (SystemState.IDLE, SystemEvent.STOPPED))
        self.assertEqual((cmd_stop.forward_m_s, cmd_stop.turn_rad_s), (0.0, 0.0))

    def test_command_server_loopback_http(self) -> None:
        seen: list[tuple[str, dict[str, object]]] = []

        def status_fn() -> dict[str, object]:
            return {"state": "IDLE", "ok": True}

        def cmd_fn(cmd: str, params: dict[str, object]) -> tuple[bool, str, str, dict[str, object]]:
            seen.append((cmd, params))
            if cmd == "disable_pwm" and params.get("confirm_supported") is not True:
                return (False, "CONFIRM_REQUIRED", "confirm_supported required", status_fn())
            return (True, "OK", f"ran {cmd}", status_fn())

        srv = CommandServer("127.0.0.1", 0, status_fn, cmd_fn)
        srv.start()
        self.addCleanup(srv.close)
        base = f"http://127.0.0.1:{srv.bound_port}"

        with urllib.request.urlopen(f"{base}/status", timeout=2.0) as resp:
            self.assertEqual(resp.status, 200)
            self.assertEqual(resp.headers.get("Access-Control-Allow-Origin"), "*")
            self.assertEqual(json.loads(resp.read()), {"state": "IDLE", "ok": True})

        def _post(raw: bytes) -> tuple[int, dict[str, object]]:
            req = urllib.request.Request(f"{base}/cmd", data=raw, headers={"Content-Type": "application/json"}, method="POST")
            try:
                with urllib.request.urlopen(req, timeout=2.0) as r:
                    return r.status, json.loads(r.read())
            except urllib.error.HTTPError as e:
                return e.code, json.loads(e.read())

        code, body = _post(json.dumps({"cmd": "pause"}).encode())
        self.assertEqual(code, 200)
        self.assertTrue(body["ok"])
        self.assertEqual(seen[-1], ("pause", {}))

        code, body = _post(json.dumps({"cmd": "disable_pwm", "params": {}}).encode())
        self.assertEqual(code, 200)
        self.assertFalse(body["ok"])
        self.assertEqual(body["code"], "CONFIRM_REQUIRED")

        code, body = _post(b'{"cmd": "pause", "params": {"x": NaN}}')
        self.assertEqual(code, 400)
        self.assertFalse(body["ok"])
        self.assertEqual(body["code"], "BAD_REQUEST")

    def test_rpi_main_locomotion_sink_dry_run_and_safe_teardown(self) -> None:
        class _Cam:
            def __init__(
                self,
                target_hz: float = 8.0,
                imu_provider: object = None,
                config: object = None,
            ) -> None:
                del target_hz, imu_provider, config

            def start(self) -> None:
                pass

            def get_latest(self) -> tuple[GoalObservation, PointCloud]:
                t = rpi_main.time.monotonic()
                return (GoalObservation.not_detected(t), PointCloud.empty(t))

            def stop(self) -> None:
                pass

        class _Esp:
            def __init__(self) -> None:
                self.is_healthy = False
                self.motions: list[MotionCommand] = []
                self.paused = 0
                self.stopped = 0
                self.disabled_pwm = 0

            def start(self) -> None:
                self.is_healthy = True

            def stop(self) -> None:
                self.is_healthy = False

            def get_tilt_rad(self) -> tuple[float, float]:
                return (0.0, 0.0)

            def get_odom(self) -> None:
                return None

            def take_lidar_cloud(self) -> None:
                return None

            def get_locomotion_status(self) -> tuple[dict[str, object], float]:
                return ({"pwm_state": "PWM_ENABLED"}, 0.0)

            def send_motion_command(self, cmd: MotionCommand) -> None:
                self.motions.append(cmd)

            def request_pause_in_place(self) -> tuple[bool, str]:
                self.paused += 1
                return (True, "PAUSED_IN_PLACE")

            def request_stop(self) -> tuple[bool, str]:
                self.stopped += 1
                return (True, "COMM_OK")

            def request_disable_pwm(self) -> tuple[bool, str]:
                self.disabled_pwm += 1
                return (True, "COMM_OK")

        # Normal run: locomotion_sink wired, KeyboardInterrupt pauses in place (never stop/disable_pwm).
        esp_live = _Esp()
        with (
            mock.patch.object(rpi_main, "CameraInterface", _Cam),
            mock.patch.object(rpi_main.Esp32Interface, "from_port", return_value=esp_live),
            mock.patch.object(rpi_main.time, "sleep", side_effect=KeyboardInterrupt),
            mock.patch.object(rpi_main.sys.stdin, "isatty", return_value=False),
        ):
            rpi_main.run(
                hz=10.0, initial_mode="manual_goal", goal_distance_m=0.5,
                esp32_port="/dev/serial0", dry_run=False,
                enable_telemetry=False, enable_cmd_server=False,
            )
        self.assertGreaterEqual(len(esp_live.motions), 1)
        self.assertGreater(esp_live.motions[0].forward_m_s, 0.0)
        self.assertEqual(esp_live.paused, 1)
        self.assertEqual(esp_live.stopped, 0)
        self.assertEqual(esp_live.disabled_pwm, 0)

        # Dry-run: locomotion_sink omitted, no pause_in_place/stop/disable_pwm sent.
        esp_dry = _Esp()
        with (
            mock.patch.object(rpi_main, "CameraInterface", _Cam),
            mock.patch.object(rpi_main.Esp32Interface, "from_port", return_value=esp_dry),
            mock.patch.object(rpi_main.time, "sleep", side_effect=KeyboardInterrupt),
            mock.patch.object(rpi_main.sys.stdin, "isatty", return_value=False),
        ):
            rpi_main.run(
                hz=10.0, initial_mode="manual_goal", goal_distance_m=0.5,
                esp32_port="/dev/serial0", dry_run=True,
                enable_telemetry=False, enable_cmd_server=False,
            )
        self.assertEqual(esp_dry.motions, [])
        self.assertEqual(esp_dry.paused, 0)
        self.assertEqual(esp_dry.stopped, 0)
        self.assertEqual(esp_dry.disabled_pwm, 0)

    def test_rpi_main_wires_camera_config_and_exposes_nav_debug_in_status(self) -> None:
        from rpi.config import CameraConfig, RobotConfig

        captured_cam_cfg: list[object] = []
        created_servers: list[CommandServer] = []
        fetched_status: list[dict[str, object]] = []

        class _SpyCam:
            def __init__(
                self,
                target_hz: float = 8.0,
                imu_provider: object = None,
                config: object = None,
            ) -> None:
                del target_hz, imu_provider
                captured_cam_cfg.append(config)

            def start(self) -> None:
                pass

            def get_latest(self) -> tuple[GoalObservation, PointCloud]:
                t = rpi_main.time.monotonic()
                return (
                    GoalObservation(detected=True, x=0.50, y=0.0, marker_id=3, timestamp=t),
                    PointCloud.from_xy(np.array([[0.45, 0.05]]), PointTag.BOUNDARY, t),
                )

            def stop(self) -> None:
                pass

        orig_cmd_server = rpi_main.CommandServer

        def _capture_server(
            bind_ip: str,
            port: int,
            status_fn: object,
            cmd_fn: object,
        ) -> CommandServer:
            srv = orig_cmd_server(bind_ip, port, status_fn, cmd_fn)  # type: ignore[arg-type]
            created_servers.append(srv)
            return srv

        def _fetch_then_stop(_sleep_s: float) -> None:
            srv = created_servers[0]
            with urllib.request.urlopen(
                f"http://127.0.0.1:{srv.bound_port}/status", timeout=2.0
            ) as resp:
                raw = resp.read().decode("utf-8")
                parsed = json.loads(raw)
                # Confirm strict JSON serialization (no NaN/Infinity).
                json.dumps(parsed, allow_nan=False)
                fetched_status.append(parsed)
            raise KeyboardInterrupt

        cfg = RobotConfig()
        with (
            mock.patch.object(rpi_main, "CameraInterface", _SpyCam),
            mock.patch.object(rpi_main, "CommandServer", side_effect=_capture_server),
            mock.patch.object(rpi_main.time, "sleep", side_effect=_fetch_then_stop),
        ):
            rpi_main.run(
                hz=10.0,
                initial_mode="autonomous",
                enable_telemetry=False,
                enable_teleop=False,
                enable_cmd_server=True,
                cmd_bind_ip="127.0.0.1",
                cmd_port=0,
                config=cfg,
            )

        self.assertEqual(len(captured_cam_cfg), 1)
        self.assertIsInstance(captured_cam_cfg[0], CameraConfig)
        self.assertEqual(captured_cam_cfg[0], cfg.camera)
        assert isinstance(captured_cam_cfg[0], CameraConfig)
        self.assertAlmostEqual(captured_cam_cfg[0].min_range_m, 0.18)

        self.assertEqual(len(fetched_status), 1)
        st = fetched_status[0]
        self.assertIn("nav_debug", st)
        nd = st["nav_debug"]
        assert isinstance(nd, dict)
        self.assertEqual(nd["state"], "SEARCH")
        self.assertIn("motion_phase", nd)
        self.assertIn("min_front_dist_m", nd)
        self.assertAlmostEqual(float(nd["r_hard_m"]), 0.31)
        self.assertFalse(nd["blocked_in_approach"])
        self.assertEqual(nd["obs_count"], 0)
        self.assertEqual(nd["bnd_count"], 1)
        self.assertIsNone(nd["fault_reason"])

    def test_camera_interface_import_runtime_skip_when_picamera2_missing(self) -> None:
        try:
            import picamera2  # noqa: F401
        except ImportError:
            self.skipTest("picamera2 not installed on this platform")
        from rpi.sensors.camera_interface import CameraInterface

        self.assertIsNotNone(CameraInterface)


if __name__ == "__main__":
    unittest.main()
