import json
import socket
import unittest

import numpy as np

from eb_drive import send_dashboard_detections
from eb_core import Track


class DashboardDetectionTest(unittest.TestCase):
    def test_sends_tracks_and_clears_on_stale_lidar(self):
        classified = Track(7, [0, 0], np.zeros((2, 2)), 0)
        classified.pts_k = np.array([[4.0, 2.0], [6.0, 2.0]])
        classified.vel_k = np.array([-0.5, 0.25])
        classified.hits = 2
        classified.votes = {"person": 1.2}
        unknown = Track(8, [0, 0], np.zeros((1, 2)), 0)
        unknown.pts_k = np.array([[3.0, -1.0]])
        unknown.hits = 2
        immature = Track(9, [0, 0], np.zeros((1, 2)), 0)
        immature.pts_k = np.array([[1.0, 0.0]])
        tracks = [classified, unknown, immature]

        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as receiver, \
                socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
            receiver.bind(("127.0.0.1", 0))
            receiver.settimeout(1)
            port = receiver.getsockname()[1]
            send_dashboard_detections(sender, port, tracks, True)
            packet = json.loads(receiver.recv(65535))
            self.assertEqual(packet["objects"], [
                {"id": 7, "class": "person", "x": 5.0, "y": 2.0, "d": np.hypot(5, 2),
                 "vx": -0.5, "vy": 0.25, "src": "fused", "conf": 1.0},
                {"id": 8, "class": "unknown", "x": 3.0, "y": -1.0, "d": np.hypot(3, 1),
                 "vx": 0.0, "vy": 0.0, "src": "lidar", "conf": 0.0},
            ])
            send_dashboard_detections(sender, port, tracks, False)
            self.assertEqual(json.loads(receiver.recv(65535)), {"objects": []})
            send_dashboard_detections(sender, port, [], True)
            self.assertEqual(json.loads(receiver.recv(65535)), {"objects": []})


if __name__ == "__main__":
    unittest.main()
