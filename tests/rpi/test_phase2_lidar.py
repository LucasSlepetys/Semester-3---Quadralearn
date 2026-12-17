"""Replay ordered, batched TF-Luna measurements without motors or a camera."""
import math
import unittest
from dataclasses import replace
from unittest.mock import patch

import numpy as np

from rpi.config import default_memory_config
from rpi.contracts import GoalObservation, OdomPose, PointCloud, PointTag
from rpi.navigation.phase2_settings import Phase2Settings
from rpi.point_memory import ObstacleMemory
from rpi.point_memory.phase2_lidar import Phase2Lidar


def pose(t, x=0., yaw=0.):
    return OdomPose(x, 0., .15, 0., 0., yaw, t)


def hits(t, xy):
    return PointCloud.from_xy(xy, PointTag.OBSTACLE, t)


PLATE = [(.703, -.075), (.697, -.025), (.701, .025), (.699, .075)]


class Phase2LidarReplay(unittest.TestCase):
    def setUp(self):
        self.mem = ObstacleMemory(default_memory_config())

    def tick(self, t, angle, xy=(), *, stamp=None, odom=None, tape=(), goal=None):
        s = t if stamp is None else stamp
        return self.mem.update(t, odom if odom is not None else pose(t), hits(s, xy),
                               PointCloud.from_xy(tape, PointTag.BOUNDARY, t), goal,
                               phase2=True, luna_pan=(s, angle, True))

    def test_dense_slow_sweep_builds_span_across_packets(self):
        self.tick(.1,-.4)
        f = self.mem._phase2_lidar
        f.p = replace(f.p,lidar_line_span_m=.08,lidar_line_gap_m=.04,obstacle_memory_s=3.)
        self.assertEqual(len(self.tick(.4,.1,[(.57,y) for y in (-.06,-.03,0.)])),0)
        cloud = self.tick(.6,.4,[(.57,y) for y in (.03,.06)])
        self.assertEqual(len(cloud),5)
        self.assertEqual(cloud.lidar_lines,((0,4),))
        self.assertEqual(len(self.tick(4.,.5)),0)

    def test_isolated_points_and_cached_repeats_are_not_published(self):
        for i in range(6):
            cloud = self.tick(i*.1, -.4+i*.12, [(.58, .01)]*4)
            self.assertEqual(len(cloud), 0)
        self.assertEqual(len(self.tick(.6, -.2, [(.58, .01)], stamp=.5)), 0)
        self.assertEqual(len(self.tick(.9, -.6, [(.98, .51)])), 0)
        self.assertEqual(len(self.tick(9., .3, [(.58, .01)])), 0)

    def test_parked_returns_do_not_form_a_face_before_start_or_after_stop(self):
        self.assertFalse(len(self.mem.update(1., pose(1.), hits(1., PLATE), phase2=True,
                                             luna_pan=(1., 0., False))))
        self.tick(1.3, -.3)
        first = self.tick(1.5, .3, PLATE)
        parked = self.mem.update(1.8, pose(1.8), hits(1.8, [(1., y) for x, y in PLATE]),
                                 phase2=True, luna_pan=(1.8, 0., False))
        np.testing.assert_array_equal(first.points, parked.points)
        self.assertEqual(first.lidar_lines, parked.lidar_lines)

    def test_memory_limit_is_120_seconds_for_unobserved_confirmed_hits(self):
        self.assertEqual(self.mem.config.t_decay_s, 120.)
        self.tick(.1, -.4)
        self.tick(.4, .4, PLATE)
        self.assertEqual(len(self.mem.update(120.39, pose(120.39), phase2=True)), 4)
        self.assertEqual(len(self.mem.update(120.41, pose(120.41), phase2=True)), 0)

    def test_turnaround_confirms_a_six_mm_edge_after_pose_change(self):
        self.tick(1., -.4)
        self.assertEqual(len(self.tick(1.3, .25, [(.80, -.003)])), 0)
        self.tick(1.6, .9)
        self.tick(1.8, .65)
        yaw = .17
        x, y = .68*math.cos(yaw), -.68*math.sin(yaw) + .003
        confirmed = self.tick(2.2, -.3, [(x, y)], odom=pose(2.2, .12, yaw))
        self.assertEqual(len(confirmed), 1)
        self.assertEqual(confirmed.lidar_lines, ())
        np.testing.assert_allclose(confirmed.xy[0], (x, y), atol=.007)

    def test_fit_noisy_150mm_face_across_packets_at_any_angle(self):
        for angle in (0., .25, math.pi/4, math.pi/2, 2.4, math.pi):
            self.mem.reset()
            c, s = math.cos(angle), math.sin(angle)
            points = (.7, .1) + (np.array(PLATE)-(.7, 0.)) @ np.array([[c, s], [-s, c]])
            self.assertFalse(len(self.tick(1., -.3, points[:2])))
            cloud = self.tick(1.2, .1, points[2:])
            self.assertEqual(cloud.lidar_lines, ((0, 3),))
            self.assertEqual(len(cloud), 4)
            # Projected points are collinear and stay close to the observed endpoints.
            self.assertLess(np.linalg.svd(cloud.xy-cloud.xy.mean(0))[1][1], 1.e-9)
            np.testing.assert_allclose(cloud.xy, points, atol=.008)
            np.testing.assert_allclose(cloud.timestamps, [1., 1., 1.2, 1.2])

    def test_wall_and_adjacent_plates_do_not_bridge_an_opening(self):
        joined = [(.75, y) for y in np.linspace(-.48, -.18, 7)]
        other = [(.75, y) for y in np.linspace(.18, .33, 4)]
        cloud = self.tick(1., .4, joined+other+[(1.42, .07)])
        self.assertEqual(len(cloud), 11)
        self.assertEqual(cloud.lidar_lines, ((0, 6), (7, 10)))

    def test_corner_is_split_instead_of_joining_it_diagonally(self):
        left = [(.7, y) for y in (-.15, -.1, -.05, 0.)]
        right = [(x, 0.) for x in (.75, .80, .85)]
        cloud = self.tick(1., .1, left+right)
        self.assertEqual(len(cloud.lidar_lines), 2)
        self.assertEqual(cloud.lidar_lines[0][1], cloud.lidar_lines[1][0])
        for a, b in cloud.lidar_lines:
            self.assertLess(min(abs(cloud.xy[b]-cloud.xy[a])), .001)

    def test_close_wall_has_a_real_gap_and_points_are_not_reused_as_evidence(self):
        pieces = [(.5, y) for y in (-.12, -.08, -.04, .04, .08, .12)]
        self.tick(.1, -.55)
        first = self.tick(.5, .55, pieces)
        self.assertEqual(first.lidar_lines, ((0, 2), (3, 5)))
        for i in range(1, 4):
            newer = self.tick(.5+i*.4, .55*(-1)**i, pieces[:3])
        self.assertEqual(len(newer), 3)
        self.assertEqual(newer.lidar_lines, ((0, 2),))
        self.assertTrue((newer.xy[:,1] < 0.).all())

    def test_communication_gap_is_not_a_clear_sweep(self):
        self.tick(.1, -.4)
        self.tick(.4, .4, PLATE)
        for i in range(1, 5):
            self.mem.update(.4+i*.3-.1, pose(.4+i*.3-.1), phase2=True)
            newer = self.tick(.4+i*.3, .4*(-1)**i)
        self.assertEqual(len(newer), 4)

    def test_covered_misses_remove_points_and_line_without_waiting_for_ttl(self):
        self.tick(1., -.5)
        first = self.tick(1.4, .45, PLATE, tape=[(.4, .2)],
                          goal=GoalObservation(True, 1., 0., 7, 1.4))
        self.assertEqual(len(first), 5)
        for t, angle in ((1.8, -.45), (2.2, .45)):
            self.assertEqual(len(self.tick(t, angle)), 5)
        last = self.tick(2.6, -.45)
        self.assertEqual(last.lidar_lines, ())
        np.testing.assert_array_equal(last.tags, [PointTag.BOUNDARY])
        self.assertEqual(self.mem.remembered_goal.marker_id, 7)
        self.assertEqual(len(first), 5)  # Previous snapshots stay immutable.
        self.assertEqual(len(self.tick(3., .45)), 1)

    def test_occlusion_no_data_and_unobserved_bearings_do_not_count_as_misses(self):
        self.tick(.1, -.4)
        self.tick(.5, .4, PLATE)
        for t, angle in ((.8, .7), (1., .35), (1.3, .7), (1.6, .3)):
            self.assertEqual(len(self.tick(t, angle)), 4)
        for t, angle in ((2., -.3), (2.4, .3), (2.8, -.3), (3.2, .3)):
            # An object in front shields the old returns.
            cloud = self.tick(t, angle, [(.48, y) for y in (-.04, -.01, .01, .04)])
            self.assertEqual(sum(cloud.xy[:, 0] > .65), 4)
        for t in (4., 25., 108.):
            cloud = self.mem.update(t, pose(t), phase2=True)
            self.assertEqual(sum(cloud.xy[:, 0] > .65), 4)
        self.assertFalse(len(self.mem.update(125., pose(125.), phase2=True)))

    def test_reobservation_restores_confidence_and_pose_transforms_the_fit(self):
        self.tick(.1, -.5)
        self.tick(.5, .5, PLATE)
        self.tick(.9, -.5)
        self.tick(1.3, .5)
        cloud = self.tick(1.7, -.5, list(reversed(PLATE)))
        self.assertEqual(len(cloud), 4)
        self.tick(2.1, .5)
        self.tick(2.5, -.5)
        changed = self.mem.update(3., pose(3., .1, math.pi/2), phase2=True)
        self.assertEqual(len(changed.lidar_lines), 1)
        np.testing.assert_allclose(changed.xy[:, 1], -.60, atol=.006)
        np.testing.assert_allclose(changed.timestamps, 1.7)

    def test_phase1_unchanged_reset_and_switch_do_not_mix_layers(self):
        cloud = self.mem.update(1., pose(1.), hits(1., [(.6, 0.)]))
        self.assertEqual(len(cloud), 1)
        self.assertIsNone(cloud.lidar_lines)
        self.assertEqual(len(self.tick(1.2, .15, [(.6, 0.)])), 0)
        self.tick(1.4, .5, PLATE)
        self.mem.reset()
        self.assertEqual(len(self.tick(1.6, -.5, [(.6, 0.)])), 0)
        self.tick(1.8, .5, PLATE)
        raw = self.mem.update(2., pose(2.), hits(2., [(.55, 0.)]))
        self.assertIsNone(raw.lidar_lines)
        np.testing.assert_array_equal(raw.xy, [[.55, 0.]])

    def test_settings_control_thresholds_and_bound_storage(self):
        for bad in (dict(lidar_line_points=2), dict(lidar_miss_passes=0),
                    dict(lidar_edge_passes=1), dict(lidar_match_m=float("nan"))):
            with self.assertRaises(ValueError):
                Phase2Settings(**bad)
        p = Phase2Settings(lidar_edge_passes=3, lidar_line_points=5, lidar_miss_passes=1)
        f = Phase2Lidar(replace(default_memory_config(), max_obstacle_points=4), p)
        for i, a in enumerate((-.4, .4, -.4, .4)):
            t = i*.35
            xy = [] if not i else PLATE
            points, _, lines = f.update(t, hits(t, xy), (t, a, True))
            self.assertEqual(lines, ())
            self.assertEqual(len(points), 4 if i == 3 else 0)
        self.assertEqual(len(f.update(1.4, hits(1.4, []), (1.4, -.4, True))[0]), 0)
        f.update(1.7, hits(1.7, [(.7, .05*i) for i in range(18)]), (1.7, .5, True))
        self.assertLessEqual(len(f.hits), 4)


class LidarTelemetry(unittest.TestCase):
    # Use the real coordinator, ESP interface, controls, HTTP and UDP on loopback.
    if __package__:
        from .test_phase1_runtime import Phase1Integration as _Rig
    else:
        from test_phase1_runtime import Phase1Integration as _Rig
    setUp = _Rig.setUp
    wait = _Rig.wait
    command = _Rig.command

    def test_map_replacements_udp_http_stop_and_phase1(self):
        from pc.telemetry_receiver import PCWifiReceiver
        board = self.board
        request = board.request
        samples = PLATE + [(1.44, -.62)]
        angle = [-.4]

        def sample(module, command, params):
            reply = request(module, command, params)
            if module == "luna" and command == "get_snapshot":
                reply["data"].update(points_xy_m=list(samples), servo_angle_rad=angle[0])
            return reply

        def mapped():
            return self.last_packet.point_cloud

        def snapshot():
            import json
            status = self.pc.send("get_status", {"include_map": True})["status"]
            return PCWifiReceiver._decode_packet(json.dumps(status["map"]).encode()).point_cloud

        with patch.object(board, "request", side_effect=sample):
            self.command("start phase2")
            self.wait(lambda: board.sweeping and self.last_packet and mapped().lidar_lines)
            self.assertEqual(len(mapped()), 4)
            self.assertEqual(snapshot().lidar_lines, ((0, 3),))
            # Keep sweeping as the servo does. The virtual serial link injects
            # delays, so four requested angles need not give three valid passes.
            # The timestamped unit test above verifies the exact three-pass rule.
            samples.clear()
            for a in (.4, -.4) * 4:
                previous = mapped().timestamp
                angle[0] = a
                self.wait(lambda: self.esp.luna_pan[1] == a and
                          mapped().timestamp > previous+.2)
                if not len(mapped()):
                    break
            self.wait(lambda: mapped().lidar_lines == () and not len(mapped()))
            self.assertEqual(snapshot().lidar_lines, ())
            self.command("stop")
            self.assertFalse(board.armed)
            samples.append((.7, .2))
            self.command("start phase1")
            self.wait(lambda: board.sweeping and mapped().lidar_lines is None and len(mapped()) == 1)
            self.command("stop")
            self.assertFalse(board.armed)

    def test_filter_fault_is_visible_and_stop_is_available(self):
        self.command("start phase2")
        with patch.object(Phase2Lidar, "update", side_effect=ValueError("test filter error")):
            self.wait(lambda: self.pc.get_status()["state"] == "FAULT_STOP")
            self.assertTrue(any("test filter error" in e["message"] and e["error"]
                                for e in self.pc.get_status()["events"]))
            self.command("stop")
            self.assertFalse(self.board.armed)
            self.assertFalse(self.board.v or self.board.w)


if __name__ == "__main__":
    unittest.main()
