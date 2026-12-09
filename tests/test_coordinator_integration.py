from __future__ import annotations

import time
import unittest

from pc.pc_teleop_sender import PCTeleopSender, TeleopSenderConfig
from pc.pc_wifi_receiver import PCWifiReceiver, ReceiverConfig
from rpi.contracts import (
    GoalObservation,
    MotionCommand,
    NavState,
    PointCloud,
    SystemEvent,
    SystemState,
    TaskRequest,
    TeleopMotionCommand,
)
from rpi.coordinator import (
    AutonomousSearchTask,
    ManualGoalTask,
    ManualTeleopConfig,
    ManualTeleopTask,
    SensorSnapshot,
    SystemCoordinator,
)
from rpi.navigation import AutonomousNavigator, NavigationConfig
from rpi.point_memory.obstacle_memory import ObstacleMemory, ObstacleMemoryConfig
from rpi.rpi_pc_comm.rpi_teleop_receiver import (
    RPiTeleopReceiver,
    TeleopReceiverConfig,
)
from rpi.rpi_pc_comm.rpi_wifi_sender import RPiWifiSender, SenderConfig


def _snapshot(
    t_now: float, goal_obs: GoalObservation | None = None
) -> SensorSnapshot:
    return SensorSnapshot(
        t_now=t_now,
        camera_cloud=PointCloud.empty(t_now),
        goal_obs=(
            goal_obs if goal_obs is not None else GoalObservation.not_detected(t_now)
        ),
    )


class TestCoordinatorEndToEndIntegration(unittest.TestCase):
    def test_full_lifecycle_autonomous_manual_goal_teleop_and_fault_recovery(
        self,
    ) -> None:
        # Real telemetry loopback (ephemeral UDP port on 127.0.0.1).
        pc_rx = PCWifiReceiver(
            ReceiverConfig(bind_ip="127.0.0.1", port=0, timeout_s=0.1)
        )
        pc_rx.start()
        self.addCleanup(pc_rx.close)
        assert pc_rx._sock is not None
        telemetry_port = int(pc_rx._sock.getsockname()[1])

        wifi_sender = RPiWifiSender(
            SenderConfig(pc_ip="127.0.0.1", port=telemetry_port)
        )
        wifi_sender.connect()
        self.addCleanup(wifi_sender.close)

        # Real teleop UDP receiver on ephemeral loopback port (pre-bound so sender knows port).
        teleop_rx = RPiTeleopReceiver(
            TeleopReceiverConfig(bind_ip="127.0.0.1", port=0)
        )
        teleop_rx.start()
        self.addCleanup(teleop_rx.close)
        teleop_port = teleop_rx.bound_port
        assert teleop_port is not None

        teleop_sender = PCTeleopSender(
            TeleopSenderConfig(rpi_ip="127.0.0.1", port=teleop_port)
        )
        teleop_sender.connect()
        self.addCleanup(teleop_sender.close)

        # Real subsystems wired into SystemCoordinator.
        memory = ObstacleMemory(ObstacleMemoryConfig(odometry_shifting=False))
        navigator = AutonomousNavigator(
            NavigationConfig(
                avoidance_phase=1,
                odometry_shifting=False,
                scan_duration_s=2.0,
                entry_debounce_frames=3,
                arrival_threshold_m=0.05,
            )
        )
        teleop_cfg = ManualTeleopConfig(deadman_timeout_s=0.40)

        dispatched_cmds: list[MotionCommand] = []
        coord = SystemCoordinator(
            tasks={
                SystemState.AUTONOMOUS_SEARCH: AutonomousSearchTask(
                    memory=memory, navigator=navigator
                ),
                SystemState.MANUAL_GOAL: ManualGoalTask(),
                SystemState.MANUAL_TELEOP: ManualTeleopTask(
                    receiver=teleop_rx, config=teleop_cfg
                ),
            },
            telemetry_sender=wifi_sender,
            locomotion_sink=dispatched_cmds.append,
        )
        self.addCleanup(coord.shutdown)

        t_now = 0.0

        # 1. Start in IDLE -> verify zero MotionCommand.
        cmd, status = coord.step(_snapshot(t_now))
        self.assertEqual(status.state, SystemState.IDLE)
        self.assertEqual(status.event, SystemEvent.IDLE)
        self.assertEqual(cmd.forward_m_s, 0.0)
        self.assertEqual(cmd.turn_rad_s, 0.0)
        self.assertEqual(dispatched_cmds[-1], cmd)

        # 2. START(AUTONOMOUS_SEARCH) -> advance past initial 2.0 s scan window in 0.1 s steps.
        t_now = 0.1
        cmd, status = coord.step(
            _snapshot(t_now),
            pending_request=TaskRequest.start(SystemState.AUTONOMOUS_SEARCH),
        )
        self.assertEqual(status.state, SystemState.AUTONOMOUS_SEARCH)
        self.assertEqual(status.event, SystemEvent.RUNNING)
        self.assertEqual(status.nav_state, NavState.SEARCH)

        saw_forward_search = False
        for step_idx in range(1, 26):
            t_now = round(0.1 + step_idx * 0.1, 4)
            cmd, status = coord.step(_snapshot(t_now))
            self.assertEqual(status.state, SystemState.AUTONOMOUS_SEARCH)
            self.assertEqual(status.event, SystemEvent.RUNNING)
            if cmd.forward_m_s > 0.0:
                saw_forward_search = True
        self.assertTrue(saw_forward_search)

        # Feed 3 ArUco goal frames within arrival threshold (0.05 m) -> auto-return to IDLE.
        for _ in range(3):
            t_now = round(t_now + 0.1, 4)
            goal = GoalObservation(
                detected=True, x=0.03, y=0.0, marker_id=1, timestamp=t_now
            )
            cmd, status = coord.step(_snapshot(t_now, goal_obs=goal))

        self.assertEqual(status.state, SystemState.IDLE)
        self.assertEqual(status.event, SystemEvent.COMPLETED)
        self.assertEqual(status.nav_state, NavState.GOAL_REACHED)
        self.assertEqual(cmd.forward_m_s, 0.0)
        self.assertEqual(cmd.turn_rad_s, 0.0)
        self.assertEqual(cmd.source, "COORDINATOR")

        # 3. Immediately START(MANUAL_GOAL, distance_m=0.2, use_odometry=False) with NO prior STOP.
        t_now = round(t_now + 0.1, 4)
        cmd, status = coord.step(
            _snapshot(t_now),
            pending_request=TaskRequest.start(
                SystemState.MANUAL_GOAL, distance_m=0.2, use_odometry=False
            ),
        )
        self.assertEqual(status.state, SystemState.MANUAL_GOAL)
        self.assertEqual(status.event, SystemEvent.RUNNING)
        self.assertAlmostEqual(cmd.forward_m_s, 0.05)

        # Step 4.0 s total (default speed 0.05 m/s -> 0.2 m / 0.05 = 4.0 s).
        for step_idx in range(1, 41):
            t_now = round(t_now + 0.1, 4)
            cmd, status = coord.step(_snapshot(t_now))
            if step_idx < 40:
                self.assertEqual(status.state, SystemState.MANUAL_GOAL)
                self.assertEqual(status.event, SystemEvent.RUNNING)
                self.assertAlmostEqual(cmd.forward_m_s, 0.05)

        self.assertEqual(status.state, SystemState.IDLE)
        self.assertEqual(status.event, SystemEvent.COMPLETED)
        self.assertEqual(cmd.forward_m_s, 0.0)
        self.assertEqual(cmd.turn_rad_s, 0.0)

        # 4. START(MANUAL_TELEOP) -> real UDP packets over 127.0.0.1.
        t_now = round(t_now + 0.1, 4)
        cmd, status = coord.step(
            _snapshot(t_now),
            pending_request=TaskRequest.start(SystemState.MANUAL_TELEOP),
        )
        self.assertEqual(status.state, SystemState.MANUAL_TELEOP)
        self.assertEqual(status.event, SystemEvent.RUNNING)

        # Packet ["w", "a"] -> forward + turn left.
        self.assertTrue(teleop_sender.send_keys(["w", "a"]))
        time.sleep(0.01)
        t_now = round(t_now + 0.1, 4)
        cmd, status = coord.step(_snapshot(t_now))
        self.assertIsInstance(cmd, TeleopMotionCommand)
        assert isinstance(cmd, TeleopMotionCommand)
        self.assertAlmostEqual(cmd.forward_m_s, teleop_cfg.max_forward_m_s)
        self.assertAlmostEqual(cmd.turn_rad_s, teleop_cfg.max_turn_rad_s)
        self.assertEqual(dispatched_cmds[-1], cmd)

        # Packet ["a", "d"] -> contradictory turn cancels to 0.0.
        self.assertTrue(teleop_sender.send_keys(["a", "d"]))
        time.sleep(0.01)
        t_now = round(t_now + 0.1, 4)
        cmd, status = coord.step(_snapshot(t_now))
        self.assertAlmostEqual(cmd.forward_m_s, 0.0)
        self.assertAlmostEqual(cmd.turn_rad_s, 0.0)

        # Packet ["i"] -> pitch integrates positively; mid-teleop START(AUTONOMOUS_SEARCH) is REJECTED.
        self.assertTrue(teleop_sender.send_keys(["i"]))
        time.sleep(0.01)
        t_now = round(t_now + 0.2, 4)
        cmd, status = coord.step(
            _snapshot(t_now),
            pending_request=TaskRequest.start(SystemState.AUTONOMOUS_SEARCH),
        )
        self.assertEqual(status.state, SystemState.MANUAL_TELEOP)
        self.assertEqual(status.event, SystemEvent.REJECTED)
        self.assertIsInstance(cmd, TeleopMotionCommand)
        assert isinstance(cmd, TeleopMotionCommand)
        self.assertGreater(cmd.pitch_rad, 0.0)

        # Packet ["c"] -> posture resets to neutral.
        self.assertTrue(teleop_sender.send_keys(["c"]))
        time.sleep(0.01)
        t_now = round(t_now + 0.1, 4)
        cmd, status = coord.step(_snapshot(t_now))
        self.assertEqual(status.event, SystemEvent.RUNNING)
        assert isinstance(cmd, TeleopMotionCommand)
        self.assertEqual(cmd.pitch_rad, 0.0)
        self.assertEqual(cmd.roll_rad, 0.0)
        self.assertEqual(cmd.height_offset_m, 0.0)

        # Drive forward, then advance clock past deadman_timeout_s (> 0.40 s) -> zero velocity.
        self.assertTrue(teleop_sender.send_keys(["w"]))
        time.sleep(0.01)
        t_now = round(t_now + 0.1, 4)
        cmd, _ = coord.step(_snapshot(t_now))
        self.assertAlmostEqual(cmd.forward_m_s, teleop_cfg.max_forward_m_s)

        t_now = round(t_now + 0.5, 4)
        cmd, status = coord.step(_snapshot(t_now))
        self.assertEqual(status.state, SystemState.MANUAL_TELEOP)
        self.assertEqual(cmd.forward_m_s, 0.0)

        # Send STOP -> clean exit to IDLE (STOPPED) with neutral posture.
        t_now = round(t_now + 0.1, 4)
        cmd, status = coord.step(
            _snapshot(t_now), pending_request=TaskRequest.stop(t_now)
        )
        self.assertEqual(status.state, SystemState.IDLE)
        self.assertEqual(status.event, SystemEvent.STOPPED)
        self.assertIsInstance(cmd, TeleopMotionCommand)
        assert isinstance(cmd, TeleopMotionCommand)
        self.assertEqual(cmd.forward_m_s, 0.0)
        self.assertEqual(cmd.turn_rad_s, 0.0)
        self.assertEqual(cmd.lateral_m_s, 0.0)
        self.assertEqual(cmd.roll_rad, 0.0)
        self.assertEqual(cmd.pitch_rad, 0.0)
        self.assertEqual(cmd.height_offset_m, 0.0)

        # Verify PCWifiReceiver successfully decoded telemetry streamed by SystemCoordinator.
        telem_pkt = pc_rx.receive()
        self.assertIsNotNone(telem_pkt)
        assert telem_pkt is not None
        self.assertIsNotNone(telem_pkt.motion_command)

        # 5. FAULT_STOP recovery end-to-end (closed-loop MANUAL_GOAL without odometry).
        t_now = round(t_now + 0.1, 4)
        cmd, status = coord.step(
            _snapshot(t_now),
            pending_request=TaskRequest.start(
                SystemState.MANUAL_GOAL, distance_m=0.2, use_odometry=True
            ),
        )
        self.assertEqual(status.state, SystemState.FAULT_STOP)
        self.assertEqual(status.event, SystemEvent.FAULT)
        self.assertEqual(cmd.forward_m_s, 0.0)

        # START rejected while latched in FAULT_STOP.
        t_now = round(t_now + 0.1, 4)
        _, status = coord.step(
            _snapshot(t_now),
            pending_request=TaskRequest.start(SystemState.AUTONOMOUS_SEARCH),
        )
        self.assertEqual(status.state, SystemState.FAULT_STOP)
        self.assertEqual(status.event, SystemEvent.REJECTED)

        # STOP clears fault latch back to IDLE.
        t_now = round(t_now + 0.1, 4)
        cmd, status = coord.step(
            _snapshot(t_now), pending_request=TaskRequest.stop(t_now)
        )
        self.assertEqual(status.state, SystemState.IDLE)
        self.assertEqual(status.event, SystemEvent.IDLE)
        self.assertEqual(cmd.forward_m_s, 0.0)


if __name__ == "__main__":
    unittest.main()
