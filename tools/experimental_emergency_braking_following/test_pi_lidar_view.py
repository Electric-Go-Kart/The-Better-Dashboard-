import math
import unittest

from pi_lidar_view import decode_packet, render_scan
from test_lidar_sensor import HEADER, PACKET_SIZE, crc8


def make_packet(start_deg, end_deg, ranges_mm):
    packet = bytearray(HEADER)
    packet.extend((0).to_bytes(2, "little"))
    packet.extend(round(start_deg * 100).to_bytes(2, "little"))
    for distance in ranges_mm:
        packet.extend(distance.to_bytes(2, "little"))
        packet.append(0)
    packet.extend(round(end_deg * 100).to_bytes(2, "little"))
    packet.extend((0).to_bytes(2, "little"))
    packet.append(crc8(packet))
    assert len(packet) == PACKET_SIZE
    return bytes(packet)


class DecodePacketTest(unittest.TestCase):
    def test_decodes_raw_returns_in_forward_right_coordinates(self):
        packet = make_packet(0, 11, [1000] + [0] * 11)
        self.assertEqual(decode_packet(packet), [(1.0, 0.0, 1.0)])

    def test_applies_yaw_and_mirroring_without_filtering_returns(self):
        packet = make_packet(0, 0, [1000] * 12)
        normal = decode_packet(packet, yaw_deg=90)
        mirrored = decode_packet(packet, yaw_deg=90, mirrored=True)
        self.assertEqual(len(normal), 12)
        self.assertEqual(len(mirrored), 12)
        self.assertAlmostEqual(normal[0][0], 0, places=6)
        self.assertAlmostEqual(normal[0][1], 1, places=6)
        self.assertAlmostEqual(mirrored[0][0], 0, places=6)
        self.assertAlmostEqual(mirrored[0][1], 1, places=6)

    def test_rejects_bad_crc(self):
        packet = bytearray(make_packet(0, 11, [1000] * 12))
        packet[-1] ^= 0xFF
        with self.assertRaisesRegex(ValueError, "invalid STL-27L"):
            decode_packet(bytes(packet))


class RenderScanTest(unittest.TestCase):
    def test_maps_forward_returns_above_the_sensor_origin(self):
        rendered = render_scan([(2.0, 0.0, 2.0)], 5.0).splitlines()
        self.assertEqual(rendered[15][30], "+")
        self.assertEqual(rendered[10][30], "*")

    def test_limits_display_radius_without_changing_raw_count(self):
        points = [(1.0, 0.0, 1.0), (8.0, 0.0, 8.0)]
        rendered = render_scan(points, 5.0)
        self.assertEqual(rendered.count("*"), 1)
        self.assertEqual(len(points), 2)


if __name__ == "__main__":
    unittest.main()
