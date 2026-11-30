import json
import unittest
from http.server import ThreadingHTTPServer
from threading import Thread
from urllib.request import urlopen

from pi_lidar_web_view import Handler, ScanState, decode_packet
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
    def test_decodes_raw_returns_and_angular_sectors(self):
        packet = make_packet(0, 11, [1000] + [0] * 11)
        start, points, sectors = decode_packet(packet)
        self.assertEqual(start, 0)
        self.assertEqual(points, [(1.0, 0.0, 1.0)])
        self.assertEqual(sectors[0], 1)
        self.assertEqual(sum(sectors), 1)

    def test_keeps_all_returns_independent_of_display_zoom(self):
        packet = make_packet(0, 11, [1000, 8000] + [0] * 10)
        _, points, sectors = decode_packet(packet)
        self.assertEqual(len(points), 2)
        self.assertEqual(sum(sectors), 2)
        self.assertEqual(points[1][2], 8.0)


class HandlerTest(unittest.TestCase):
    def test_serves_scan_snapshot(self):
        state = ScanState()
        state.publish({"packets": 180, "points": [(1.0, 0.0, 1.0)], "sectors": [1] + [0] * 35}, 0)
        Handler.state = state
        server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        thread = Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            with urlopen(f"http://127.0.0.1:{server.server_port}/scan") as response:
                body = json.load(response)
            self.assertEqual(body["packets"], 180)
            self.assertEqual(body["returns"], 1)
            self.assertEqual(body["points"], [[1.0, 0.0, 1.0]])
        finally:
            server.shutdown()
            server.server_close()
            thread.join()


if __name__ == "__main__":
    unittest.main()
