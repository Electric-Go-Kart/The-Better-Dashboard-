"""Incremental packet decoding for the STL-27L lidar stream."""

import struct
from typing import NamedTuple


PACKET_SIZE = 47
HEADER = b"\x54\x2c"


def crc8(data):
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ (0x4D if crc & 0x80 else 0)) & 0xFF
    return crc


class STL27LPacket(NamedTuple):
    start_angle: int
    end_angle: int
    distances_mm: tuple


class STL27LPacketDecoder:
    """Buffer arbitrary serial chunks, resynchronize, and decode valid packets."""

    def __init__(self):
        self.buffer = bytearray()
        self.bad_crc = 0

    def feed(self, data):
        self.buffer.extend(data)
        packets = []
        while len(self.buffer) >= PACKET_SIZE:
            if self.buffer[:2] != HEADER:
                del self.buffer[0]
                continue
            packet = self.buffer[:PACKET_SIZE]
            if crc8(packet[:46]) != packet[46]:
                self.bad_crc += 1
                del self.buffer[0]
                continue
            del self.buffer[:PACKET_SIZE]
            packets.append(STL27LPacket(
                struct.unpack_from("<H", packet, 4)[0],
                struct.unpack_from("<H", packet, 42)[0],
                tuple(struct.unpack_from("<H", packet, 6 + 3 * i)[0] for i in range(12)),
            ))
        return packets
