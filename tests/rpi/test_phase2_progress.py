"""Navigation difficulties must be recoverable. STOP and real faults stay effective."""
import unittest
from dataclasses import replace
from rpi.config import default_memory_config, default_navigation_config
from rpi.contracts import GoalObservation, NavState, OdomPose, PointCloud, SystemState, TaskRequest
from rpi.coordinator.tasks import AutonomousSearchTask, SensorSnapshot, TaskOutcome
from rpi.navigation import AutonomousNavigator
from rpi.point_memory import ObstacleMemory
if __package__:
    from .test_phase2_final import planner, tick
else:
    from test_phase2_final import planner, tick


class Phase2ProgressTests(unittest.TestCase):
    def test_repeated_stalls_replan_without_latching(self):
        for marker in (None, (.5, .03)):
            nav = planner(75)
            phases = []
            for i in range(200):
                tick(nav, i/10, marker)
                self.assertIn(nav.mode, (NavState.SEARCH,NavState.APPROACH))
                phases.append(nav.phase)
            self.assertIn("RECOVERING",phases)
            self.assertIn("DRIVING",phases[65:])
            self.assertIn("RECOVERING",phases[120:])

    def test_expo_trace_negative_odometry_trend_never_ends_mission(self):
        nav = planner(75)
        for t,x in ((0.,0.),(.1,0.),(.3,.002),(.9,-.005),(1.6,.001),
                    (2.,-.008),(2.6,.008),(3.3,-.0072),(3.5,.003)):
            tick(nav,t,(.59,.025),x=x)
        self.assertEqual(nav.mode,NavState.APPROACH)
        self.assertEqual(nav.phase,"RECOVERING")

    def test_visible_camera_progress_prevents_spurious_stall_recovery(self):
        nav = planner()
        for i in range(45):
            v, _ = tick(nav,i/10,(.70-.005*i, .02))
            self.assertGreater(v,0.)
            self.assertNotEqual(nav.phase,"RECOVERING")

    def test_marker_arrival_wins_on_stall_tick(self):
        nav = planner()
        for t in (0.,.1,.2,.3,2.9):
            tick(nav,t,(.5,0))
        self.assertEqual(tick(nav,3.3,(.27,0)),(0.,0.))
        self.assertEqual(nav.mode,NavState.GOAL_REACHED)

    def test_blocked_search_and_approach_reassess_even_after_long_delay(self):
        for marker in (None,(.6,0.)):
            nav = planner(75)
            ring = [(.24,0.),(.19,.16),(.19,-.16),(-.15,.16),(-.15,-.16)]
            for t in (0.,.1,2.,5.,12.,76.,152.):
                self.assertEqual(tick(nav,t,marker,hits=ring)[0],0.)
                self.assertIn(nav.mode,(NavState.SEARCH,NavState.APPROACH))
            self.assertGreater(tick(nav,153.,marker)[0],0.)

    def test_stale_pose_and_camera_hold_without_restarting_arena(self):
        for issue in ("floor odometry","fresh IMU data","Stale camera frames"):
            cfg = replace(default_navigation_config(),avoidance_phase=2,scan_duration_s=0)
            nav = AutonomousNavigator(cfg)
            nav.set_speed_limits(.09,.45,trot_full_forward_m_s=.12)
            task = AutonomousSearchTask(ObstacleMemory(default_memory_config()),nav)
            def frame(t,issue=""):
                return SensorSnapshot(t,PointCloud.empty(t),GoalObservation.not_detected(t),
                                      odom_pose=OdomPose(0,0,.15,0,0,0,t), sensor_issue=issue)
            task.enter(TaskRequest.start(SystemState.AUTONOMOUS_SEARCH),frame(0))
            self.assertGreater(task.step(frame(0)).command.forward_m_s,0.)
            for t in (1.,7.):
                result = task.step(frame(t,issue))
                self.assertEqual(result.command.forward_m_s,0.)
                self.assertEqual(result.outcome,TaskOutcome.RUNNING)
            self.assertGreater(task.step(frame(7.2)).command.forward_m_s,0.)
            task.exit()
            self.assertEqual(nav.state,NavState.INACTIVE)
