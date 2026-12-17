"""Deterministic kinematic replays. No serial port or hardware is opened.

The route cases assume a correctly mapped room. Sweep cases feed time-stamped
rays into the actual filter. Neither model includes real foot contact or slip.
"""
import math
import unittest
from dataclasses import replace

import numpy as np

from rpi.config import CAMERA_X_OFFSET_M, default_memory_config, default_navigation_config
from rpi.contracts import GoalObservation, NavState, OdomPose, PointCloud, PointTag
from rpi.navigation.phase2 import Phase2Planner
from rpi.navigation.phase2_settings import Phase2Settings
from rpi.navigation.phase2_map import body, world, wrap
from rpi.point_memory import ObstacleMemory

PLATES = [(.34, .025*j) for j in range(-3,4)] + [(-.27+.025*j,-.26) for j in range(-3,4)]
SWEEP_PLATES = [(.44, .025*j) for j in range(-3,4)] + [(-.28+.025*j,-.35) for j in range(-3,4)]
TAPE = np.array([xy for edge in (-.75,.75) for z in np.linspace(-.75,.75,50)
                 for xy in ((z,edge),(edge,z))])
GOALS = ((.52,.20),(.61,0.),(.42,.43),(.05,-.56),(-.49,-.35),(-.38,.26),
         (.31,-.34),(-.21,-.57),(-.37,.04),(.43,-.60),(-.60,.55))


def frame(t, pose, odom, x, y, memory):
    """Approximate packets from a 2 s pan and front camera on a level floor."""
    tx, ty = body(pose,TAPE.T)
    visible = (tx>.26) & (tx<1.20) & (abs(ty)<(tx-.17)*.45)
    tape = PointCloud.from_xy(np.column_stack((tx[visible],ty[visible])),PointTag.BOUNDARY,t)
    pan = math.asin(math.sin(t*math.pi/2))
    hits = []
    for j in (2,1,0):
        w = math.asin(math.sin((t-j*.04)*math.pi/2))
        px, py = x-.2035, y+.0054
        distance = px*math.cos(w)+py*math.sin(w)
        lateral = abs(-px*math.sin(w)+py*math.cos(w))
        along = np.where((distance>.2255)&(lateral<.014),distance,np.inf)
        if len(along) and np.isfinite(along.min()):
            hits.append((.2035+along.min()*math.cos(w),-.0054+along.min()*math.sin(w)))
    lidar = PointCloud.from_xy(hits,PointTag.OBSTACLE,t)
    return memory.update(t,odom,lidar,tape,phase2=True,luna_pan=(t,pan,True))


class ArenaReplay(unittest.TestCase):
    def replay(self, rate, points, goal=None, lag=2, scale=1., sweep=False, tape=False,
               odom_scale=1.):
        cfg = replace(default_navigation_config(), avoidance_phase=2,
                      max_forward_m_s=.12*rate, max_turn_rad_s=.60*rate,scan_duration_s=0)
        settings = Phase2Settings(odom_scale=odom_scale)
        nav = Phase2Planner(cfg, settings, trot_full_forward_m_s=.12)
        memory = ObstacleMemory(default_memory_config())
        if odom_scale != 1.:
            # Production reads the same setting from the Pi file for both modules.
            from rpi.point_memory.phase2_lidar import Phase2Lidar
            memory._phase2_lidar = Phase2Lidar(memory.config, settings)
        dt = .1
        x=y=yaw=ox=oy=v=w=travel=0.
        history = []
        pts = np.asarray(points).reshape((-1,2))
        clearance = math.inf
        extent = 0.
        for i in range(1200):
            t = i*dt
            actual = OdomPose(x,y,.15,0,0,yaw,t)
            history.append(OdomPose(ox,oy,.15,0,0,yaw,t))
            odom = history[max(0,i-lag)]
            p,q = body(actual,pts.T)
            if len(pts):
                gap = np.maximum(np.maximum(p-.21,-p-.1515),np.abs(q)-.135)
                clearance = min(clearance,float(gap.min()))
            for nose in (.21,-.1515):
                for side in (-.135,.135):
                    extent = max(extent,*map(abs,world(actual,nose,side)))
            if sweep:
                cloud = frame(t,actual,odom,p,q,memory)
            else:
                cloud = PointCloud.from_xy(np.column_stack((p,q)),PointTag.OBSTACLE,t)
                if tape:
                    edges = frame(t,actual,odom,np.array([]),np.array([]),memory)
                    latest = edges.points[edges.timestamps==t]
                    cloud = PointCloud(np.vstack((cloud.points,latest)),t)
            obs = GoalObservation.not_detected(t)
            if goal:
                mx,my = body(actual,goal)
                if (.32<mx<.98 and abs(my)<.40*(mx-.17) and not
                        np.any((p<mx)&(p>.17)&(abs(q-my*(p-.17)/(mx-.17))<.035))):
                    obs = GoalObservation(True,mx,my,7,t)
            cmd_v,cmd_w = nav.step(cloud,odom,obs,t)
            if nav.mode==NavState.GOAL_REACHED:
                break
            self.assertIn(nav.mode,(NavState.SEARCH,NavState.APPROACH))
            self.assertLessEqual(cmd_v/.12+abs(cmd_w)/.60,1.00001)
            if cmd_v:
                self.assertGreaterEqual(cmd_v,.06-1.e-8)
            # Same joint forward/yaw ramp as trot_controller.
            steps = max(1.,abs(cmd_v-v)/(.10*dt),abs(cmd_w-w)/(.55*dt))
            v += (cmd_v-v)/steps
            w += (cmd_w-w)/steps
            yaw += w*dt
            x += v*dt*math.cos(yaw)
            y += v*dt*math.sin(yaw)
            ox += scale*v*dt*math.cos(yaw)
            oy += scale*v*dt*math.sin(yaw)
            travel += v*dt
        self.assertGreaterEqual(clearance,0.)
        self.assertLessEqual(extent,.75)
        if goal:
            self.assertEqual(nav.mode,NavState.GOAL_REACHED)
            for _ in range(18):
                steps = max(1.,abs(v)/(.10*dt),abs(w)/(.55*dt))
                v -= v/steps
                w -= w/steps
                yaw += w*dt
                x += v*dt*math.cos(yaw)
                y += v*dt*math.sin(yaw)
            lens = x+CAMERA_X_OFFSET_M*math.cos(yaw), y+CAMERA_X_OFFSET_M*math.sin(yaw)
            self.assertLessEqual(math.dist(lens,goal),.15)
        else:
            self.assertEqual(nav.mode,NavState.SEARCH)
            self.assertGreaterEqual(nav.routes.seen.sum(),85)
            self.assertGreater(travel,4.)

    def test_initially_visible_hidden_and_occluded_paper(self):
        for rate in (.75,1.):
            for obstacles in ([],PLATES):
                for goal in GOALS:
                    with self.subTest(rate=rate,obstacles=len(obstacles),goal=goal):
                        self.replay(rate,obstacles,goal)

    def test_partial_scans_with_delayed_poses(self):
        self.replay(.75,SWEEP_PLATES[:7],lag=3,sweep=True)
        self.replay(1.,SWEEP_PLATES,lag=3,sweep=True)
        self.replay(.75,SWEEP_PLATES[:7],(-.55,.55),lag=3,sweep=True)
        self.replay(1.,SWEEP_PLATES[:7],(.62,.35),lag=3,sweep=True)

    def test_short_oblique_mdf_face_and_calibrated_travel(self):
        # A grazing view in a turn can yield only three hits spanning 39 mm
        # before the near end passes under the minimum measurable distance.
        plate = [(-.18+.025*j,-.39) for j in range(-3,4)]
        for rate in (.75,1.):
            for measured in (1.,.60):
                for goal in ((.56,0.),(-.42,.34),(.40,-.42)):
                    with self.subTest(rate=rate,measured=measured,goal=goal):
                        self.replay(rate,plate,goal,lag=3,sweep=True,
                                    scale=measured,odom_scale=1./measured)

    def test_tape_correction_with_reported_travel_at_sixty_percent(self):
        self.replay(1.,[],lag=4,scale=.60,tape=True)
        self.replay(1.,SWEEP_PLATES,lag=4,scale=.60,tape=True)
