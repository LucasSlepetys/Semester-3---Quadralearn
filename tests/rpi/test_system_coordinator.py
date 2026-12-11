from __future__ import annotations

import unittest

from rpi import main as rpi_main
from rpi.contracts import (
    GoalObservation,
    MotionCommand,
    NavState,
    PointCloud,
    SystemEvent,
    SystemState,
    TaskRequest,
    TelemetryPacket,
    TeleopMotionCommand,
)
from rpi.coordinator.system_coordinator import SystemCoordinator
from rpi.coordinator.tasks import (
    BaseTask,
    SensorSnapshot,
    TaskOutcome,
    TaskStepResult,
)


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
        self.assertEqual(cmd_stop.source, "COORDINATOR")
        self.assertIsInstance(cmd_stop, TeleopMotionCommand)
        assert isinstance(cmd_stop, TeleopMotionCommand)
        self.assertEqual(cmd_stop.pitch_rad, 0.0)
        self.assertEqual(cmd_stop.roll_rad, 0.0)
        self.assertEqual(cmd_stop.height_offset_m, 0.0)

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
                "--pc-ip",
                "192.168.1.50",
                "--telemetry-port",
                "5005",
                "--teleop-port",
                "5006",
                "--initial-mode",
                "teleop",
                "--esp32-port",
                "/dev/ttyUSB0",
            ]
        )
        self.assertEqual(args.pc_ip, "192.168.1.50")
        self.assertEqual(args.telemetry_port, 5005)
        self.assertEqual(args.teleop_port, 5006)
        self.assertEqual(args.initial_mode, "teleop")
        self.assertEqual(args.esp32_port, "/dev/ttyUSB0")

        defaults = rpi_main.parse_args(["--pc-ip", "127.0.0.1"])
        self.assertEqual(defaults.telemetry_port, 5005)
        self.assertIsNone(defaults.teleop_port)
        self.assertEqual(defaults.initial_mode, "idle")
        self.assertIsNone(defaults.esp32_port)

    def test_camera_interface_import_runtime_skip_when_picamera2_missing(self) -> None:
        try:
            import picamera2  # noqa: F401
        except ImportError:
            self.skipTest("picamera2 not installed on this platform")
        from rpi.sensors.camera_interface import CameraInterface

        self.assertIsNotNone(CameraInterface)


if __name__ == "__main__":
    unittest.main()
