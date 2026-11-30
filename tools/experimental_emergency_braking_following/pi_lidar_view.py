#!/usr/bin/env python3
"""Display raw STL-27L returns as a live top-down scan in the terminal."""
import argparse
import math
import os
import select
import sys
import termios
import tty
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from test_lidar_sensor import PACKET_SIZE, packets  # noqa: E402


def decode_packet(packet, yaw_deg=0.0, mirrored=False):
    """Return all nonzero raw returns as (x-forward m, y-right m, range m)."""
    pending = bytearray(packet)
    valid, bad = packets(pending)
    if bad or pending or len(valid) != 1:
        raise ValueError("invalid STL-27L packet")

    start = int.from_bytes(packet[4:6], "little") / 100.0
    end = int.from_bytes(packet[42:44], "little") / 100.0
    step = ((end + 360.0 - start) % 360.0) / 11.0
    points = []
    for i in range(12):
        offset = 6 + 3 * i
        distance = int.from_bytes(packet[offset:offset + 2], "little") / 1000.0
        if distance == 0:
            continue
        angle = (start + i * step) % 360.0
        if mirrored:
            angle = -angle
        angle = math.radians(angle + yaw_deg)
        points.append((distance * math.cos(angle), distance * math.sin(angle), distance))
    return points


def render_scan(points, max_range, width=61, height=31):
    """Render a terminal map; forward is up and positive y is to the right."""
    grid = [[" " for _ in range(width)] for _ in range(height)]
    cx, cy = width // 2, height // 2
    grid[cy][cx] = "+"
    scale = min((width // 2 - 2) / max_range, (height // 2 - 2) / max_range)
    for x, y, distance in points:
        if distance > max_range:
            continue
        col = round(cx + y * scale)
        row = round(cy - x * scale)
        if 0 <= row < height and 0 <= col < width:
            grid[row][col] = "*" if grid[row][col] == " " else "o"
    return "\n".join("".join(row) for row in grid)


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", default="/dev/ttyUSB0", help="STL-27L serial device")
    parser.add_argument("--max-range", type=float, default=10.0, help="display radius in metres")
    parser.add_argument("--yaw", type=float, default=0.0, help="rotate displayed scan clockwise, degrees")
    parser.add_argument("--mirrored", action="store_true", help="sensor is mounted upside down")
    args = parser.parse_args()
    if not math.isfinite(args.max_range) or args.max_range <= 0:
        parser.error("--max-range must be positive and finite")
    if not math.isfinite(args.yaw):
        parser.error("--yaw must be finite")
    return args


def run(args):
    fd = None
    original = None
    try:
        fd = os.open(args.device, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
        original = termios.tcgetattr(fd)
        tty.setraw(fd)
        settings = termios.tcgetattr(fd)
        settings[2] |= termios.CLOCAL | termios.CREAD
        settings[4] = settings[5] = termios.B921600
        termios.tcsetattr(fd, termios.TCSANOW, settings)

        print(f"Raw scan from {args.device} at 921600 baud; Ctrl-C to stop.", flush=True)
        print("Stop pi_setup.py first so it releases the lidar serial port.", flush=True)
        buffer = bytearray()
        scan = []
        packets_in_scan = returns_in_scan = bad_crc = total_returns = 0
        nearest = None
        last_start = None
        while True:
            ready, _, _ = select.select([fd], [], [], 0.2)
            if not ready:
                continue
            data = os.read(fd, 4096)
            if not data:
                raise OSError("serial device disconnected")
            buffer.extend(data)
            valid, bad = packets(buffer)
            bad_crc += bad
            for packet in valid:
                start = int.from_bytes(packet[4:6], "little") / 100.0
                if last_start is not None and last_start > 300.0 and start < 60.0:
                    print("\033[H\033[2J", end="")
                    print(f"Raw STL-27L scan  {args.device}  radius {args.max_range:g} m")
                    print(f"valid packets {packets_in_scan}  raw returns {returns_in_scan}  "
                          f"closest {nearest:.2f} m" if nearest is not None else
                          f"valid packets {packets_in_scan}  raw returns {returns_in_scan}  closest none")
                    print(f"bad CRC total {bad_crc}  yaw {args.yaw:g} deg  "
                          f"{'mirrored' if args.mirrored else 'normal'}")
                    print(" " * 29 + "FORWARD")
                    print(render_scan(scan, args.max_range))
                    print(" " * 28 + "REARWARD", flush=True)
                    scan = []
                    packets_in_scan = returns_in_scan = 0
                    nearest = None
                last_start = start
                packets_in_scan += 1
                points = decode_packet(packet, args.yaw, args.mirrored)
                scan.extend(points)
                returns_in_scan += len(points)
                total_returns += len(points)
                for _, _, distance in points:
                    nearest = distance if nearest is None else min(nearest, distance)
        return 0
    except (OSError, termios.error, ValueError) as exc:
        print(f"Lidar viewer failed: {exc}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print(f"\nStopped. Raw nonzero returns read: {total_returns}")
        return 0
    finally:
        if fd is not None:
            try:
                if original is not None:
                    termios.tcsetattr(fd, termios.TCSANOW, original)
            except (OSError, termios.error) as exc:
                print(f"Could not restore serial settings: {exc}", file=sys.stderr)
            finally:
                os.close(fd)


if __name__ == "__main__":
    sys.exit(run(parse_args()))
