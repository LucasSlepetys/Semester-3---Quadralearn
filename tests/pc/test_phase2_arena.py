"""End-to-end arena packets, rotated overlay and return to the original map."""
import json
import math
import unittest

import matplotlib
matplotlib.use("Agg")
import numpy as np
from matplotlib.colors import to_rgba

from pc.point_cloud_visualizer import PointCloudVisualizer, VisualizerConfig
from pc.telemetry_receiver import PCWifiReceiver


class ArenaOverlay(unittest.TestCase):
    def setUp(self):
        self.data = dict(shape=[2,2], size=[1.5,1.2], pose=[0.,0.,0.],
                         cells="0120", target=3, box=[.17,.1515,.255])

    def packet(self, data):
        payload = {"point_cloud":{"xy": [], "tags":[], "timestamp":2.}}
        if data is not None:
            payload["arena"] = data
        result = PCWifiReceiver._decode_packet(json.dumps(payload).encode())
        self.assertIsNotNone(result)
        return result

    def test_colour_rotation_and_switch_back_to_phase1(self):
        view = PointCloudVisualizer(VisualizerConfig(max_range_m=2.))
        view.start_visualization()
        self.addCleanup(view.close_visualizer)
        view.update_graph(self.packet(self.data))
        np.testing.assert_allclose(view._arena.get_facecolors(),[to_rgba(c) for c in view._palette])
        np.testing.assert_allclose(view._outline.get_xydata()[0],[.6,-.75])
        view.update_graph(self.packet(dict(self.data,pose=[.1,.2,math.pi/2],target=None,cells="1111")))
        np.testing.assert_allclose(view._outline.get_xydata()[0],[-.85,-.8])
        self.assertAlmostEqual(view._hard_stop_patch.get_width(),.34)
        self.assertAlmostEqual(view._hard_stop_patch.get_height(),.255-.1515)
        self.assertEqual(len(view._arena.get_paths()),4)
        self.assertTrue(any("Current target" in t.get_text() for t in view._ax.legend_.texts))
        view.update_graph(self.packet(None))
        self.assertFalse(view._arena.get_paths())
        self.assertFalse(len(view._outline.get_xydata()))
        self.assertAlmostEqual(view._hard_stop_patch.get_width(),.29)
        self.assertFalse(any("Current target" in t.get_text() for t in view._ax.legend_.texts))

    def test_malformed_overlay_never_breaks_the_point_map(self):
        for bad in (dict(shape=[999,999]),dict(cells="02a1"),dict(target=4),
                    dict(box=[1.]),dict(pose=[True,0,0]),dict(size=[0.,.75])):
            self.assertIsNone(self.packet(dict(self.data,**bad)).arena)
