import sys
import socket
import time
import unittest
from pathlib import Path
from unittest.mock import patch

import cv2
import numpy as np

TOOLS_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(TOOLS_ROOT / "process" / "lane_assist"))

from debug_stream import DebugPublisher, LEASE_SECONDS, REQUEST, STOP
from seg_lane_node import encode_debug_image


class DebugStreamTest(unittest.TestCase):
    def setUp(self):
        self.publisher = DebugPublisher(0)
        self.client = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.client.bind(("127.0.0.1", 0))
        self.client.settimeout(0.1)
        self.address = ("127.0.0.1", self.publisher.socket.getsockname()[1])

    def tearDown(self):
        self.publisher.close()
        self.client.close()

    def request(self, data):
        self.client.sendto(data, self.address)

    def wait_for(self, condition):
        deadline = time.perf_counter() + 1
        while not condition():
            if time.perf_counter() >= deadline:
                self.fail("debug subscription did not update")
            time.sleep(0.005)

    def test_only_streams_during_lease_and_stops(self):
        with patch("debug_stream.time.monotonic", return_value=100.0) as clock:
            self.assertFalse(self.publisher.ready())
            self.publisher.send(b"no subscriber")
            with self.assertRaises(socket.timeout):
                self.client.recvfrom(1024)
            self.request(REQUEST)
            self.wait_for(lambda: self.publisher.subscriber is not None)
            self.assertTrue(self.publisher.ready())
            self.publisher.send(b"Itest")
            self.assertEqual(self.client.recvfrom(1024)[0], b"Itest")
            self.assertFalse(self.publisher.ready())
            clock.return_value += 0.21
            self.assertTrue(self.publisher.ready())
            self.request(STOP)
            self.wait_for(lambda: self.publisher.subscriber is None)
            self.assertFalse(self.publisher.ready())
            self.publisher.send(b"stopped")
            with self.assertRaises(socket.timeout):
                self.client.recvfrom(1024)
            self.request(REQUEST)
            self.wait_for(lambda: self.publisher.subscriber is not None)
            self.assertTrue(self.publisher.ready())
            clock.return_value += LEASE_SECONDS + 0.1
            self.assertFalse(self.publisher.ready())
            self.publisher.send(b"expired")
            with self.assertRaises(socket.timeout):
                self.client.recvfrom(1024)

    def test_stop_from_another_client_does_not_cancel(self):
        self.request(REQUEST)
        self.wait_for(lambda: self.publisher.subscriber is not None)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as other:
            other.sendto(STOP, self.address)
        time.sleep(0.05)
        self.assertTrue(self.publisher.ready())

    def test_segmentation_overlay_is_encoded_with_original_aspect_ratio(self):
        image = np.zeros((60, 120, 3), dtype=np.uint8)
        road = np.zeros((60, 120), dtype=np.uint8)
        lane = np.zeros_like(road)
        road[:, :60] = 1
        lane[:, 60:] = 1
        packet = encode_debug_image(image, road, lane)
        self.assertEqual(packet[:1], b"I")
        result = cv2.imdecode(np.frombuffer(packet[1:], np.uint8), cv2.IMREAD_COLOR)
        self.assertEqual(result.shape, (240, 480, 3))
        self.assertGreater(int(result[120, 100, 1]), 60)
        self.assertGreater(int(result[120, 380, 2]), 80)


if __name__ == "__main__":
    unittest.main()
