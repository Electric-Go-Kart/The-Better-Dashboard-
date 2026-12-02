import contextlib
import io
import sys
import unittest
from unittest import mock

import numpy as np

import camera_bridge


class CameraBridgeTest(unittest.TestCase):
    def test_camera_feeds_and_read_failure(self):
        capture = mock.Mock()
        capture.isOpened.return_value = True
        capture.read.side_effect = [(True, np.zeros((2, 3, 3), dtype=np.uint8)), (False, None)]
        sock = mock.MagicMock()
        sender = sock.__enter__.return_value
        argv = ["camera_bridge.py", "--dashboard-host", "dashboard", "--planner-host", "planner"]
        with (mock.patch.object(sys, "argv", argv),
              mock.patch.object(camera_bridge.signal, "signal"),
              mock.patch.object(camera_bridge.cv2, "VideoCapture", return_value=capture),
              mock.patch.object(camera_bridge.socket, "socket", return_value=sock),
              mock.patch.object(camera_bridge.time, "sleep"),
              contextlib.redirect_stderr(io.StringIO())):
            with self.assertRaisesRegex(SystemExit, "camera read failed"):
                camera_bridge.main()
        self.assertEqual([call.args[1] for call in sender.sendto.call_args_list],
                         [("planner", 5600), ("planner", 5606), ("dashboard", 5600)])
        self.assertTrue(all(call.args[0].startswith(b"\xff\xd8") for call in sender.sendto.call_args_list))
        capture.release.assert_called_once()

    def test_configured_output_dimensions_are_applied(self):
        capture = mock.Mock()
        capture.isOpened.return_value = True
        capture.read.side_effect = [(True, np.zeros((2, 3, 3), dtype=np.uint8)), (False, None)]
        sock = mock.MagicMock()
        with (mock.patch.object(sys, "argv", ["camera_bridge.py"]),
              mock.patch.object(camera_bridge.signal, "signal"),
              mock.patch.object(camera_bridge.camera_config, "OUTPUT_WIDTH", 80),
              mock.patch.object(camera_bridge.camera_config, "OUTPUT_HEIGHT", 40),
              mock.patch.object(camera_bridge.cv2, "VideoCapture", return_value=capture),
              mock.patch.object(camera_bridge.socket, "socket", return_value=sock),
              mock.patch.object(camera_bridge.time, "sleep")):
            with self.assertRaisesRegex(SystemExit, "camera read failed"):
                camera_bridge.main()
        packet = sock.__enter__.return_value.sendto.call_args_list[0].args[0]
        image = camera_bridge.cv2.imdecode(np.frombuffer(packet, np.uint8), camera_bridge.cv2.IMREAD_COLOR)
        self.assertEqual(image.shape, (40, 80, 3))


if __name__ == "__main__":
    unittest.main()
