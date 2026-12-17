"""Phase 2 coverage, selectable gait, physical clearance and arena anchoring."""
import json
import math
import unittest
from dataclasses import replace
import numpy as np
from pc.operator import parse_command
from rpi.config import default_navigation_config, default_memory_config
from rpi.contracts import GoalObservation, NavState, OdomPose, PointCloud, PointTag
from rpi.navigation import AutonomousNavigator
from rpi.navigation.phase2_map import ArenaFrame, Footprint, RouteMap, body, world, wrap
from rpi.navigation.phase2_settings import Phase2Settings
from rpi.point_memory import ObstacleMemory
if __package__:
    from .test_phase2_final import planner, tick
else:
    from test_phase2_final import planner, tick


def pose(t, x=0., y=0., yaw=0.):
    return OdomPose(x, y, .15, 0., 0., yaw, t)


def footprint(points, **kw):
    cloud = PointCloud.from_xy(points, PointTag.OBSTACLE, 0.)
    return Footprint(cloud, default_navigation_config(),Phase2Settings(**kw),pose(0),0)


class Phase2Tests(unittest.TestCase):
    def setUp(self):
        self.cfg = replace(default_navigation_config(), avoidance_phase=2,
                           max_forward_m_s=.12, max_turn_rad_s=.60)
        self.nav = AutonomousNavigator(self.cfg)
        self.nav.set_speed_limits(.12, .60, trot_full_forward_m_s=.12)
        self.nav.start()

    def tick(self, t, goal=None, hits=(), yaw=0., x=0., stamp=None, tag=PointTag.OBSTACLE):
        ts = t if stamp is None else stamp
        mark = GoalObservation(True, *goal, 7, ts) if goal else GoalObservation.not_detected(ts)
        cloud = PointCloud.from_xy(hits, tag, t)
        cmd = self.nav.step(cloud,pose(t,x=x,yaw=yaw),mark,{"cam":ts},t)
        json.dumps(self.nav.get_debug_state(),allow_nan=False)
        return cmd.forward_m_s,cmd.turn_rad_s

    def test_operator_and_fallback(self):
        self.assertEqual(parse_command("START Phase2"), ("start_phase2", {}))
        self.assertEqual(parse_command("auto phase2")[1]["avoidance_mode"], "phase2")
        self.assertEqual(parse_command("start phase1"), ("start_phase1", {}))
        self.tick(0)
        self.assertEqual(self.tick(4.), (0,0))
        self.assertGreater(self.tick(4.3)[0], .11)
        self.assertEqual(self.nav.arena["shape"],[10,10])
        self.nav.stop()
        self.nav.reconfigure(avoidance_phase=1)
        self.nav.start()
        self.assertEqual(self.tick(5), (0,0))
        self.assertNotIn("phase2", self.nav.get_debug_state())
        self.assertIsNone(self.nav.arena)
        self.assertGreater(self.tick(8.3)[0], .11)

    def test_two_minute_memory_and_yaw_wrap(self):
        memory = ObstacleMemory(default_memory_config())
        memory.update(1,pose(1,yaw=math.pi-.04),
                      PointCloud.from_xy([[.85,0]],PointTag.OBSTACLE,1))
        cloud = memory.update(120,pose(120,yaw=-math.pi+.04))
        self.assertEqual(len(cloud),1)
        np.testing.assert_allclose(cloud.xy[0],[.85*math.cos(.08),-.85*math.sin(.08)])
        self.assertEqual(len(memory.update(121.01,pose(121.01))),0)

    def test_frame_uses_first_pose_even_with_yaw_wrap_and_nonzero_odometry(self):
        a = ArenaFrame(Phase2Settings(odom_scale=1.5))
        start = pose(0.,2.,3.,math.pi-.02)
        self.assertEqual(a.update(start,PointCloud.empty(),0)[1].x,0.)
        x,y = world(start,.20,.02)
        local, fixed = a.update(pose(1,x,y,-math.pi+.02),PointCloud.empty(),1)
        np.testing.assert_allclose([fixed.x,local.y,fixed.yaw],[.30,.03,.04],atol=1.e-8)
        np.testing.assert_allclose(body(fixed,world(fixed,.2,.3)),[.2,.3])

    def test_straight_tape_corrects_only_the_measured_axis_once(self):
        a = ArenaFrame(Phase2Settings())
        a.update(pose(0),PointCloud.empty(),0)
        cloud = PointCloud.from_xy([(.58,y) for y in np.linspace(-.14,.14,8)],PointTag.BOUNDARY,1)
        local, fixed = a.update(pose(1,x=.10),cloud,1)
        self.assertAlmostEqual(local.x,.1)
        self.assertAlmostEqual(fixed.x,.12)
        self.assertAlmostEqual(fixed.y,0)
        for t in (1.1,1.3,1.5,124.):
            self.assertAlmostEqual(a.update(pose(t,x=.10),cloud,t)[1].x,.12)

    def test_isolated_or_sloping_tape_cannot_move_arena(self):
        a = ArenaFrame(Phase2Settings())
        for t,pts in enumerate(([ (.6,0.) ],[(.63+y*.5,y) for y in np.linspace(-.10,.10,6)])):
            cloud = PointCloud.from_xy(pts,PointTag.BOUNDARY,t)
            _,actual = a.update(pose(t),cloud,t)
            self.assertEqual((actual.x,actual.y),(0.,0.))

    def test_known_tape_still_constrains_motion_after_dots_expire(self):
        nav = planner()
        tick(nav,0.)
        tick(nav,141.,x=.49)
        self.assertFalse(nav.fp.clear(.09,0))
        self.assertEqual(nav.arena["size"],(1.5,1.5))
        self.assertNotEqual(nav.mode,NavState.FAULT_STOP)

    def test_rectangular_and_adjustable_cell_size(self):
        nav = planner(arena_length_m=1.2,arena_width_m=.95,cell_m=.10)
        tick(nav,0.)
        self.assertEqual(nav.arena["shape"],[12,10])
        self.assertEqual(len(nav.arena["cells"]),120)
        self.assertIsNotNone(nav.arena["target"])

    def test_occluded_cells_and_occupied_layer_retract(self):
        nav = planner()
        tick(nav,0.,hits=[(.42,y) for y in np.linspace(-.13,.13,9)])
        behind = nav.routes.index(np.array([.675,.075]))
        self.assertIn("2",nav.arena["cells"])
        self.assertEqual(nav.arena["cells"][behind],"0")
        tick(nav,1.)
        self.assertNotIn("2",nav.arena["cells"])
        self.assertEqual(nav.arena["cells"][behind],"1")

    def test_fifty_cm_passage_accepts_straight_and_grid_route(self):
        sides = [(x,y) for x in np.arange(-.4,.51,.025) for y in (-.25,.25)]
        fp = footprint(sides)
        self.assertTrue(fp.clear(.12,0.))
        aim, kind = RouteMap(fp.p).route(fp)
        self.assertEqual(kind,"SEARCH")
        self.assertAlmostEqual(aim[1],0.)
        self.assertGreater(aim[0],.30)
        self.assertFalse(footprint([(.27,.12)]).clear(.09,0.))

    def test_zero_extra_clearance_and_independent_margins(self):
        fp=footprint([(.30,.138)],padding_m=0.,front_clearance_m=0.,boundary_clearance_m=0.)
        self.assertTrue(fp.clear(.09,0.))
        self.assertFalse(footprint([(.30,.138)]).clear(.09,0.))
        with self.assertRaises(ValueError):
            Phase2Settings(odom_scale=0)

    def test_priority_range_from_optical_face(self):
        pts=[(.2035,-.0054+.0455+d) for d in (.295,.305,.505)]
        self.assertEqual(footprint(pts).near.tolist(),[True,True,False])
        self.assertEqual(footprint(pts,lidar_priority_m=.30).near.tolist(),[True,False,False])
        self.assertEqual(len(footprint(pts,lidar_priority_m=.30).mapped),3)

    def test_search_uses_both_axes_without_exceeding_stride(self):
        for pct in (50,75,100):
            nav = planner(pct)
            self.assertAlmostEqual(tick(nav,0)[0],.12*pct/100)
            v,w=tick(nav,.1,yaw=.25)
            self.assertLess(w,0)
            self.assertGreaterEqual(v,.06)
            self.assertLessEqual(v/.12 + abs(w)/.6,1.00001)
            self.assertLessEqual(v,.12*pct/100)
            self.assertAlmostEqual(abs(tick(planner(pct),0,hits=[(.26,0)])[1]),.6*pct/100)

    def test_sensor_fault_and_operator_stop(self):
        self.tick(0.)
        self.assertEqual(self.tick(7.,stamp=4.),(0.,0.))
        self.assertEqual(self.nav.state,NavState.FAULT_STOP)
        self.nav.stop()
        self.assertEqual(self.nav.state,NavState.INACTIVE)
        self.assertIsNone(self.nav.arena)

    def test_rotate_close_to_a_plate(self):
        fp = footprint([(.18,.17)])
        self.assertFalse(fp.clear(0.,.60))
        self.assertTrue(fp.clear(0.,-.60))

    def test_no_turn_count_fault(self):
        nav = planner(75)
        for i in range(160):
            tick(nav,i*.25,hits=[(.28,0)],yaw=wrap(i*.12))
            self.assertEqual(nav.mode,NavState.SEARCH)
