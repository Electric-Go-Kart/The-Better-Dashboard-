import importlib.util
import struct
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np

TOOLS_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(Path(__file__).resolve().parent))

from stl27l_decoder import STL27LPacketDecoder, crc8


BRIDGE_PATH = TOOLS_ROOT / "ingest" / "camera" / "real" / "pi_sensor_bridge.py"
spec = importlib.util.spec_from_file_location("pi_sensor_bridge", BRIDGE_PATH)
bridge = importlib.util.module_from_spec(spec)
spec.loader.exec_module(bridge)


def packet(start, end, distances_mm):
    data = bytearray(b"\x54\x2c")
    data.extend(struct.pack("<HH", 3600, start))
    for distance in distances_mm:
        data.extend(struct.pack("<HB", distance, 100))
    data.extend(struct.pack("<HH", end, 0))
    data.append(crc8(data))
    return bytes(data)


class STL27LPacketDecoderTests(unittest.TestCase):
    def test_fragmented_stream_crc_recovery_and_packet_boundaries(self):
        decoder = STL27LPacketDecoder()
        valid = packet(35900, 100, range(12))
        invalid = bytearray(packet(100, 200, [1000] * 12))
        invalid[-1] ^= 0x01
        data = b"\x00\x54" + bytes(invalid) + valid
        decoded = []
        for offset in range(0, len(data), 7):
            decoded.extend(decoder.feed(data[offset:offset + 7]))

        self.assertEqual(decoder.bad_crc, 1)
        self.assertEqual(len(decoder.buffer), 0)
        self.assertEqual(len(decoded), 1)
        self.assertEqual(decoded[0].start_angle, 35900)
        self.assertEqual(decoded[0].end_angle, 100)
        self.assertEqual(decoded[0].distances_mm, tuple(range(12)))

    def test_fusion_forward_range_distance_boundaries_and_point_limit(self):
        fusion_path = TOOLS_ROOT / "process" / "sensor_fusion" / "fusion-ml.py"
        fusion_spec = importlib.util.spec_from_file_location("fusion_ml", fusion_path)
        fusion = importlib.util.module_from_spec(fusion_spec)
        fusion_spec.loader.exec_module(fusion)

        decoder = fusion.LidarDecoder()
        ranges = [49, 50, 25000, 25001] + [1000] * 8
        scans = decoder.feed(packet(0, 0, ranges))
        self.assertEqual(scans, [])
        self.assertEqual(len(decoder.points), 10)
        self.assertTrue(all(x >= 0 for x, _ in decoder.points))
        self.assertEqual(decoder.points[0], (0.05, 0.0))
        self.assertEqual(decoder.points[1], (25.0, 0.0))
        invalid_angles = fusion.LidarDecoder()
        invalid_angles.feed(packet(36000, 36000, [1000] * 12))
        self.assertEqual(invalid_angles.points, [])

        limited = fusion.LidarDecoder()
        limited.points = [(0.0, 0.0)] * 10000
        with self.assertRaisesRegex(RuntimeError, "too many points"):
            limited.feed(packet(0, 0, [1000] * 12))

    def test_bridge_configuration_wire_format_and_udp_destinations(self):
        args = SimpleNamespace(min_m=0.5, max_m=1.0, mask=[(2.0, 4.0)], mirrored=True,
                               lidar_yaw=90.0, planner_host="planner", lidar_port=5611,
                               dashboard_host="dashboard", dashboard_lidar_port=5601)
        decoder = bridge.BridgeLidarDecoder(args)
        decoder.feed(packet(35000, 35000, [0] * 12))
        decoder.feed(packet(0, 1100, [500, 1000, 1000, 1000, 1000, 25001] + [1000] * 6))
        decoder.feed(packet(35000, 35000, [0] * 12))
        completed = decoder.feed(packet(0, 0, [0] * 12))
        self.assertEqual(len(completed), 1)
        points = np.frombuffer(completed[0], dtype="<i2").reshape(-1, 2)
        expected = [(0, 50), (1, 99), (10, 99), (12, 99), (13, 99), (15, 98), (17, 98), (19, 98)]
        np.testing.assert_array_equal(points, expected)

        class Socket:
            def __init__(self):
                self.sent = []

            def sendto(self, payload, address):
                self.sent.append((payload, address))

        sock = Socket()
        bridge.send_lidar_scan(sock, args, completed[0])
        self.assertEqual(sock.sent, [(completed[0], ("planner", 5611)),
                                     (completed[0], ("dashboard", 5601))])
        self.assertEqual(len(completed[0]) % 4, 0)


if __name__ == "__main__":
    unittest.main()
