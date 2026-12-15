"""Decode and draw both live and remembered layers without opening a GUI."""
import json
import unittest

import matplotlib
matplotlib.use("Agg")
import numpy as np

from pc.point_cloud_visualizer import PointCloudVisualizer, VisualizerConfig
from pc.telemetry_receiver import PCWifiReceiver


class MapTest(unittest.TestCase):
    def test_all_layers_fade_and_stale(self):
        view = PointCloudVisualizer(VisualizerConfig(max_range_m=2.0))
        view.start_visualization()
        self.addCleanup(view.close_visualizer)
        payload = {
            "point_cloud": {"timestamp": 50, "xy": [[.45, -.22], [.62, .14]],
                            "tags": [0, 1], "age_ms": [0, 1500]},
            "nav_state": "SEARCH", "phase": "SCANNING",
            "goal": {"detected": True, "x": .76, "y": .31, "marker_id": 7, "timestamp": 50}
        }
        def draw():
            packet = PCWifiReceiver._decode_packet(json.dumps(payload).encode())
            self.assertIsNotNone(packet)
            view.update_graph(packet)
            view._fig.canvas.draw()
            self.assertTrue(view.is_open())
        draw()
        np.testing.assert_allclose(view._obstacle_artist.get_offsets(), [[.22, .45]])
        np.testing.assert_allclose(view._boundary_artist.get_offsets(), [[-.14, .62]])
        self.assertAlmostEqual(view._obstacle_artist.get_facecolors()[0, 3], 1)
        self.assertLess(view._boundary_artist.get_facecolors()[0, 3], .5)
        self.assertEqual(view._goal_artist.get_alpha(), 1)
        payload["remembered_goal"] = payload.pop("goal")
        draw()
        np.testing.assert_allclose(view._goal_artist.get_offsets(), [[-.31, .76]])
        self.assertLess(view._goal_artist.get_alpha(), .5)
        self.assertIn("Last seen", view._goal_text.get_text())
        view._frame_time -= 2
        view.update_graph(None)
        self.assertIn("frozen", view._ax.get_title())
        payload.pop("remembered_goal")
        draw()
        self.assertIn("SCANNING", view._ax.get_title())
        self.assertEqual(len(view._goal_artist.get_offsets()), 0)
