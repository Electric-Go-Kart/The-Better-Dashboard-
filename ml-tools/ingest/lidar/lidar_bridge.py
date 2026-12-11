#!/usr/bin/env python3
"""Read STL-27L scans and send them to the planner and optional dashboard."""

import argparse
import os
import select
import signal
import socket
import termios
import tty

import numpy as np

from stl27l_decoder import STL27LPacketDecoder


class BridgeLidarDecoder:
    """Convert STL-27L packets into little-endian centimeter scans."""

    def __init__(self, args):
        self.args = args
        self.packets = STL27LPacketDecoder()
        self.scan = []
        self.last_deg = -1.0

    def feed(self, data):
        scans = []
        for packet in self.packets.feed(data):
            start_deg = packet.start_angle / 100.0
            if self.last_deg > 300.0 and start_deg < 60.0:
                if self.scan:
                    scans.append(np.array(self.scan, dtype="<i2").tobytes())
                self.scan = []
            self.last_deg = start_deg

            step = ((packet.end_angle + 36000 - packet.start_angle) % 36000) / 11 / 100.0
            for i, distance_mm in enumerate(packet.distances_mm):
                distance = distance_mm / 1000.0
                if not self.args.min_m <= distance <= self.args.max_m:
                    continue
                degree = (start_deg + i * step) % 360.0
                if any((low <= degree <= high) if low <= high else (degree >= low or degree <= high)
                       for low, high in self.args.mask):
                    continue
                if self.args.mirrored:
                    degree = -degree
                radians = np.radians(degree + self.args.lidar_yaw)
                self.scan.append((int(distance * np.cos(radians) * 100),
                                  int(distance * np.sin(radians) * 100)))
        return scans


def send_lidar_scan(sock, args, packet):
    sock.sendto(packet, (args.planner_host, args.lidar_port))
    if args.dashboard_host:
        sock.sendto(packet, (args.dashboard_host, args.dashboard_lidar_port))


def mask_arg(text):
    lo, hi = (float(v) for v in text.split(","))
    return lo, hi


def interrupt(signum, frame):
    raise KeyboardInterrupt


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--lidar", default="/dev/ttyUSB0")
    ap.add_argument("--planner-host", default="127.0.0.1")
    ap.add_argument("--dashboard-host")
    ap.add_argument("--dashboard-lidar-port", type=int, default=5601)
    ap.add_argument("--lidar-port", type=int, default=5611)
    ap.add_argument("--lidar-yaw", type=float, default=0.0)
    # Change this if the lidar is mirrored on the kart vertically and horizontally
    ap.add_argument("--mirrored", action="store_true")
    # Lidar configuration options, useful if lidar position changes on the kart
    ap.add_argument("--mask", type=mask_arg, action="append", default=[], metavar="FROM,TO")
    ap.add_argument("--min-m", type=float, default=0.05)
    ap.add_argument("--max-m", type=float, default=25.0)
    args = ap.parse_args()

    signal.signal(signal.SIGTERM, interrupt)
    fd = os.open(args.lidar, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        original = termios.tcgetattr(fd)
        try:
            tty.setraw(fd)
            settings = termios.tcgetattr(fd)
            settings[2] |= termios.CLOCAL | termios.CREAD
            settings[4] = settings[5] = termios.B921600
            termios.tcsetattr(fd, termios.TCSANOW, settings)
            decoder = BridgeLidarDecoder(args)
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
                while True:
                    if not select.select([fd], [], [], 0.2)[0]:
                        continue
                    data = os.read(fd, 4096)
                    if not data:
                        raise OSError("lidar serial device disconnected")
                    for packet in decoder.feed(data):
                        send_lidar_scan(sock, args, packet)
        finally:
            termios.tcsetattr(fd, termios.TCSANOW, original)
    except KeyboardInterrupt:
        pass
    finally:
        os.close(fd)


if __name__ == "__main__":
    main()
