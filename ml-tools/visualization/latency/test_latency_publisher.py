import json
import socket
import unittest
from unittest import mock

from latency_demo import send_sample
from latency_publisher import LatencyPublisher


class LatencyPublisherTests(unittest.TestCase):
    def test_send_failure_is_reported_once_and_disables_telemetry(self):
        with mock.patch("latency_publisher.socket.getaddrinfo",
                        return_value=[(socket.AF_INET, socket.SOCK_DGRAM, 0, "", ("127.0.0.1", 5630))]), \
                mock.patch("latency_publisher.socket.socket") as make_socket, \
                mock.patch("sys.stderr") as stderr:
            sock = make_socket.return_value
            sock.sendto.side_effect = OSError("network unavailable")
            publisher = LatencyPublisher("localhost", 5630)
            publisher.send({"version": 1})
            publisher.send({"version": 1})
            self.assertTrue(publisher.failed)
            self.assertEqual(sock.sendto.call_count, 1)
            self.assertIn("network unavailable", "".join(call.args[0] for call in stderr.write.call_args_list))
            publisher.close()
            sock.close.assert_called_once()


class LatencyDemoTests(unittest.TestCase):
    def test_sends_matching_detection_and_valid_stages(self):
        sock = mock.Mock()
        with mock.patch("latency_demo.time.time_ns", return_value=123_000_000):
            send_sample(sock, "demo", 9)

        detection_call, telemetry_call = sock.sendto.call_args_list
        detection = json.loads(detection_call.args[0])
        telemetry = json.loads(telemetry_call.args[0])
        self.assertEqual(detection_call.args[1], ("127.0.0.1", 5602))
        self.assertEqual(telemetry_call.args[1], ("127.0.0.1", 5630))
        self.assertEqual(detection["objects"], [])
        self.assertEqual(detection["latency_id"], {"session": telemetry["session"], "seq": telemetry["seq"]})
        self.assertEqual(telemetry["sent_unix_ms"], 123)
        self.assertTrue(telemetry["lidar_used"])
        self.assertTrue(telemetry["stages"])
        for stage in telemetry["stages"]:
            self.assertLessEqual(0, stage["start_ms"])
            self.assertLessEqual(stage["start_ms"], stage["end_ms"])
            self.assertLessEqual(stage["end_ms"], telemetry["producer_ms"])


if __name__ == "__main__":
    unittest.main()
