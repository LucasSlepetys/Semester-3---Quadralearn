"""Arrival is a horizontal lens-centred circle. Keep the camera/odometry timing tests."""
import math
import unittest
from dataclasses import replace

from rpi.config import CAMERA_X_OFFSET_M as CAM, default_navigation_config
from rpi.contracts import GoalObservation, NavState, OdomPose, PointCloud, PointTag
from rpi.navigation.phase2 import Phase2Planner
from rpi.navigation.phase2_settings import Phase2Settings


def planner(percent=100, **kw):
    cfg = replace(default_navigation_config(), avoidance_phase=2, scan_duration_s=0,
                  max_forward_m_s=.120*percent/100, max_turn_rad_s=.60*percent/100)
    return Phase2Planner(cfg, Phase2Settings(**kw), trot_full_forward_m_s=.12)


def tick(nav, t, marker=None, x=0., y=0., yaw=0., hits=(), tag=PointTag.OBSTACLE,
         stamp=None, camera=None, marker_id=7):
    stamp = t if stamp is None else stamp
    camera = t if camera is None else camera
    pose = OdomPose(x, y, .15, 0., 0., yaw, stamp)
    obs = (GoalObservation(True, *marker, marker_id, camera)
           if marker else GoalObservation.not_detected(camera))
    return nav.step(PointCloud.from_xy(hits, tag, t), pose, obs, t)


class FloorGoalTests(unittest.TestCase):
    def begin(self, marker, **kw):
        nav = planner(**kw)
        tick(nav, 0, marker)
        tick(nav, .1, marker)
        return nav

    def test_radius_in_any_direction_and_overshoot(self):
        for a in range(-180, 181, 15):
            angle = math.radians(a)
            for radius in (.0, .08, .15, .151, .20):
                with self.subTest(a=a, radius=radius):
                    nav = self.begin((CAM+radius*math.cos(angle),radius*math.sin(angle)))
                    self.assertEqual(nav.mode, NavState.GOAL_REACHED if radius <= .15 else NavState.APPROACH)
                    if radius <= .15:
                        self.assertEqual(nav.last, (0.,0.))

    def test_distance_is_radial_not_a_rectangle(self):
        self.assertEqual(self.begin((CAM+.12,.12)).mode, NavState.APPROACH)
        self.assertEqual(self.begin((CAM+.12,.12),goal_radius_m=.18).mode, NavState.GOAL_REACHED)

    def test_confirm_on_two_independent_frames(self):
        nav = planner()
        for t in (0.,.1,.2):
            tick(nav,t,(.26,0),camera=0.)
            self.assertEqual(nav.mode,NavState.SEARCH)
        tick(nav,.3,(.26,0))
        self.assertEqual(nav.mode,NavState.GOAL_REACHED)

    def test_camera_reanchors_after_repeated_loss_without_stopping(self):
        nav = self.begin((.66, .035))
        for i in range(1,9):
            x = i*.02
            # Deliberately disagree with the old odometry estimate on each frame.
            new = .64-i*.026
            self.assertGreater(tick(nav,i*.3,(new,.035),x=x)[0],0.)
            self.assertAlmostEqual(nav.goal[0],new)
            self.assertGreater(tick(nav,i*.3+.1,x=x+.014)[0],0.)
            self.assertAlmostEqual(nav.goal[0],new-.014)
        tick(nav,2.7,x=.29)
        self.assertEqual(nav.mode,NavState.GOAL_REACHED)

    def test_duplicate_and_delayed_pose_cannot_subtract_pre_image_travel(self):
        nav = self.begin((.6,0))
        tick(nav,.5,(.49,0),x=.06,stamp=.3)
        self.assertAlmostEqual(nav.goal[0],.49)
        tick(nav,.6,(.49,0),x=.06,stamp=.3,camera=.5)
        self.assertAlmostEqual(nav.goal[0],.49)
        tick(nav,.7,x=.10)
        self.assertAlmostEqual(nav.goal[0],.47)
        tick(nav,.8,x=.11)
        self.assertAlmostEqual(nav.goal[0],.46)

    def test_distance_scale_only_affects_travel_after_sighting(self):
        nav = self.begin((.55,0),odom_scale=1.5)
        tick(nav,.4,x=.1)
        self.assertAlmostEqual(nav.goal[0],.4)
        tick(nav,.5,(.45,0),x=.11)
        self.assertAlmostEqual(nav.goal[0],.45)
        tick(nav,.6,x=.21)
        self.assertEqual(nav.mode,NavState.GOAL_REACHED)

    def test_odometry_rotates_remembered_paper(self):
        nav = self.begin((.5,.1))
        tick(nav,.3,yaw=math.pi/2)
        self.assertAlmostEqual(nav.goal[0],.1)
        self.assertAlmostEqual(nav.goal[1],-.5)
        self.assertEqual(nav.mode,NavState.APPROACH)

    def test_old_sighting_expires_back_to_search(self):
        nav = self.begin((.51,0),goal_memory_s=1.)
        tick(nav,.5,(.26,0),marker_id=3)
        self.assertEqual(nav.marker.marker_id,7)
        tick(nav,2.)
        self.assertIsNone(nav.goal)
        self.assertEqual(nav.mode,NavState.SEARCH)
        self.assertGreater(nav.last[0],0.)

    def test_tape_and_mdf_remain_effective_during_reacquisition(self):
        for tag in (PointTag.OBSTACLE,PointTag.BOUNDARY):
            nav = self.begin((.45,0))
            tick(nav,.2)
            result = tick(nav,.3,(.46,0),hits=[(.28,0)],tag=tag)
            self.assertEqual(result[0],0.)
            self.assertEqual(nav.mode,NavState.APPROACH)
            tick(nav,.9,(.44,0))
            self.assertGreater(nav.last[0],0.)

    def test_body_camera_gap_includes_lateral_miss(self):
        nav = self.begin((.44,-.16))
        self.assertAlmostEqual(nav.report()["camera_gap_m"],math.hypot(.44-CAM,.16),places=4)
        self.assertEqual(nav.mode,NavState.APPROACH)
