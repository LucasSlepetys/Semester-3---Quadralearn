"""Only the Pi chooses which obstacle endpoints to connect."""
import json
import unittest

import matplotlib
matplotlib.use("Agg")
import numpy as np

from pc.point_cloud_visualizer import PointCloudVisualizer, VisualizerConfig
from pc.telemetry_receiver import PCWifiReceiver


def packet(xy, lines=None, tags=None):
    cloud = {"timestamp": 10., "xy": xy, "tags": tags or [0]*len(xy)}
    if lines is not None:
        cloud["lidar_lines"] = lines
    return PCWifiReceiver._decode_packet(json.dumps({"point_cloud": cloud}).encode())


class FittedMap(unittest.TestCase):
    def test_draw_replace_and_clear_including_empty_and_legacy_frames(self):
        view = PointCloudVisualizer(VisualizerConfig(max_range_m=2.0))
        view.start_visualization()
        self.addCleanup(view.close_visualizer)
        pts = [[.6, -.2], [.6, -.1], [.6, 0], [.9, .1], [.8, .2], [.7, .3]]
        def draw(frame):
            self.assertIsNotNone(frame)
            view.update_graph(frame)
            view._fig.canvas.draw()
            return view._line_artist.get_segments()
        both = draw(packet(pts, [[0, 2], [3, 5]]))
        np.testing.assert_allclose(both, [[[.2, .6], [0, .6]], [[-.1, .9], [-.3, .7]]])
        self.assertIn("LiDAR fit", [t.get_text() for t in view._ax.legend_.texts])
        remaining = draw(packet(pts[3:], [[0, 2]]))
        np.testing.assert_allclose(remaining, [both[1]])
        self.assertFalse(draw(packet([], [])))
        self.assertEqual(len(view._obstacle_artist.get_offsets()), 0)
        self.assertFalse(draw(packet(pts)))  # Legacy packets never infer a line.
        self.assertNotIn("LiDAR fit", [t.get_text() for t in view._ax.legend_.texts])

    def test_bad_line_indices_cannot_refer_to_tape_or_old_points(self):
        pts = [[.5, 0.], [.5, .15], [.2, -.4]]
        for lines in ([[0, 2]], [[-1, 0]], [[0, 4]], [[1, 1]], [[False, 1]], [[0]], "bad"):
            self.assertIsNone(packet(pts, lines, [0, 0, 1]))
        self.assertIsNone(packet([], [[0, 1]]))
