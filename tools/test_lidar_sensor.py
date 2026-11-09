#!/usr/bin/env python3
"""Read and check the project's STL-27L lidar stream on Linux."""

import argparse
import os
import select
import sys
import termios
import time
import tty

PACKET_SIZE = 47
HEADER = b"\x54\x2c"


def crc8(data):
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ (0x4D if crc & 0x80 else 0)) & 0xFF
    return crc


def packets(buffer):
    """Consume complete valid packets, resynchronizing after corrupt data."""
    bad = 0
    found = []
    while len(buffer) >= PACKET_SIZE:
        if buffer[:2] != HEADER:
            del buffer[0]
        elif crc8(buffer[:46]) != buffer[46]:
            bad += 1
            del buffer[0]
        else:
            found.append(bytes(buffer[:PACKET_SIZE]))
            del buffer[:PACKET_SIZE]
    return found, bad


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("device", help="serial device, e.g. /dev/ttyUSB0")
    parser.add_argument("--seconds", type=float, default=10, help="test duration (default: 10)")
    args = parser.parse_args()
    if not 0 < args.seconds < float("inf"):
        parser.error("--seconds must be a positive, finite number")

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

        print(f"Reading {args.device} at 921600 baud for {args.seconds:g}s (Ctrl-C to stop)...", flush=True)
        buffer = bytearray()
        total_bytes = good = bad = returns = 0
        nearest = None
        start = time.monotonic()
        next_report = start + 1
        end = start + args.seconds
        while time.monotonic() < end:
            now = time.monotonic()
            ready, _, _ = select.select([fd], [], [], max(0, min(next_report, end) - now))
            if ready:
                data = os.read(fd, 4096)
                if not data:
                    raise OSError("serial device disconnected")
                total_bytes += len(data)
                buffer.extend(data)
                valid, invalid = packets(buffer)
                good += len(valid)
                bad += invalid
                for packet in valid:
                    for offset in range(6, 42, 3):
                        mm = int.from_bytes(packet[offset:offset + 2], "little")
                        if mm:
                            returns += 1
                            nearest = mm if nearest is None else min(nearest, mm)
            now = time.monotonic()
            if now >= next_report or now >= end:
                distance = f"{nearest / 1000:.2f} m" if nearest is not None else "none"
                print(f"bytes={total_bytes} valid_packets={good} bad_crc={bad} "
                      f"nonzero_returns={returns} nearest={distance}", flush=True)
                next_report = now + 1
        if not good:
            print("No valid STL-27L packets received. Check power, wiring, device and baud rate.", file=sys.stderr)
            return 1
        if not returns:
            print("Valid packets received, but all distance returns were zero.", file=sys.stderr)
            return 1
        print("PASS: valid packets and nonzero distance returns received.")
        return 0
    except (OSError, termios.error) as exc:
        print(f"Serial test failed: {exc}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("\nStopped.")
        return 130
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
    sys.exit(main())
