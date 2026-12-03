import socket
import unittest
from unittest import mock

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


if __name__ == "__main__":
    unittest.main()
