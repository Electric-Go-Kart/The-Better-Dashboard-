#!/usr/bin/env python3
"""Pi bench bridge: real STL-27L + camera + fixed ego state -> the UDP streams the Pi nodes read.

    lidar  /dev/ttyUSB0 (921600 8N1)  -> UDP 5611, int16 LE (x forward, y right) pairs in cm, one revolution each
    camera OpenCV index               -> UDP 5600 (TwinLiteNet) and 5606 (YOLO), one JPEG per datagram
    optional dashboard host           -> UDP 5600 (JPEG) and 5601 (lidar points)
    ego    constant --speed, no yaw   -> UDP 5612 JSON (replace with wheel speed once CAN is integrated)

Bench use only: it has no actuator output and the speed is whatever --speed says, not measured.
"""
import argparse
import json
import os
import select
import socket
import sys
import termios
import threading
import time
import tty
import uuid
from pathlib import Path

import cv2
import numpy as np

TOOLS_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(TOOLS_ROOT / "ingest" / "lidar" / "real"))
from stl27l_decoder import STL27LPacketDecoder  # noqa: E402


class BridgeLidarDecoder:
    """Convert STL-27L packets into the bridge's little-endian centimeter scans."""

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


def lidar_thread(args, sock, stop):
    fd = os.open(args.lidar, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
    original = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        settings = termios.tcgetattr(fd)
        settings[2] |= termios.CLOCAL | termios.CREAD
        settings[4] = settings[5] = termios.B921600
        termios.tcsetattr(fd, termios.TCSANOW, settings)
        decoder = BridgeLidarDecoder(args)
        while not stop.is_set():
            if not select.select([fd], [], [], 0.2)[0]:
                continue
            for packet in decoder.feed(os.read(fd, 4096)):
                send_lidar_scan(sock, args, packet)
    finally:
        termios.tcsetattr(fd, termios.TCSANOW, original)
        os.close(fd)


def mask_arg(text):
    lo, hi = (float(v) for v in text.split(","))
    return lo, hi


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--lidar", default="/dev/ttyUSB0")
    ap.add_argument("--camera", type=int, default=0, help="OpenCV camera index")
    ap.add_argument("--planner-host", default="127.0.0.1", help="host running the planner and ML nodes")
    ap.add_argument("--dashboard-host", help="optional dashboard host for raw camera and lidar feeds")
    ap.add_argument("--dashboard-camera-port", type=int, default=5600)
    ap.add_argument("--dashboard-lidar-port", type=int, default=5601)
    ap.add_argument("--lidar-port", type=int, default=5611)
    ap.add_argument("--lane-cam-port", type=int, default=5600)
    ap.add_argument("--yolo-cam-port", type=int, default=5606)
    ap.add_argument("--ego-port", type=int, default=5612)
    ap.add_argument("--cam-width", type=int, default=640)
    ap.add_argument("--cam-height", type=int, default=360)
    ap.add_argument("--cam-fov", type=float, default=70.4)
    ap.add_argument("--fps", type=float, default=15)
    ap.add_argument("--jpeg-quality", type=int, default=80)
    ap.add_argument("--lidar-yaw", type=float, default=0.0, help="sensor 0 deg, clockwise from kart forward")
    ap.add_argument("--mirrored", action="store_true", help="lidar mounted upside down")
    ap.add_argument("--mask", type=mask_arg, action="append", default=[], metavar="FROM,TO",
                    help="drop lidar returns in this sensor angle range (kart body, driver); repeatable")
    ap.add_argument("--min-m", type=float, default=0.05)
    ap.add_argument("--max-m", type=float, default=25.0)
    ap.add_argument("--speed", type=float, default=0.0, help="ego speed in m/s sent to the planner (not measured)")
    ap.add_argument("--target-speed", type=float, default=2.24, help="planner cruise target, m/s")
    ap.add_argument("--wheelbase", type=float, default=1.0, help="m, measure on the kart")
    ap.add_argument("--max-steer-deg", type=float, default=25.0, help="measure on the kart")
    ap.add_argument("--kart-width", type=float, default=1.1)
    ap.add_argument("--front-m", type=float, default=0.8, help="lidar to front bumper, m")
    ap.add_argument("--rear-m", type=float, default=0.8, help="lidar to rear bumper, m")
    args = ap.parse_args()

    cap = cv2.VideoCapture(args.camera)
    if not cap.isOpened():
        sys.exit(f"cannot open camera {args.camera}")
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    stop = threading.Event()
    errors = []

    def run_lidar():
        try:
            lidar_thread(args, sock, stop)
        except OSError as exc:
            errors.append(exc)
            stop.set()

    threading.Thread(target=run_lidar, daemon=True).start()
    session, seq = uuid.uuid4().hex, 0
    period = 1.0 / args.fps
    print(f"Bridging lidar {args.lidar} and camera {args.camera} to {args.planner_host} (Ctrl-C to stop)", flush=True)
    try:
        while not stop.is_set():
            tick = time.monotonic()
            ok, frame = cap.read()
            if not ok:
                sys.exit("camera read failed")
            frame = cv2.resize(frame, (args.cam_width, args.cam_height))
            jpeg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, args.jpeg_quality])[1].tobytes()
            for port in (args.lane_cam_port, args.yolo_cam_port):
                sock.sendto(jpeg, (args.planner_host, port))
            if args.dashboard_host:
                sock.sendto(jpeg, (args.dashboard_host, args.dashboard_camera_port))
            seq += 1
            ego = {"session": session, "seq": seq, "mode": "bench", "control": "none", "speed": args.speed,
                   "yaw_rate": 0.0, "wheelbase": args.wheelbase, "max_steer": np.radians(args.max_steer_deg),
                   "kart_width": args.kart_width, "front_m": args.front_m, "rear_m": args.rear_m,
                   "max_range": args.max_m, "target_speed": args.target_speed, "cam_fov": args.cam_fov}
            sock.sendto(json.dumps(ego).encode(), (args.planner_host, args.ego_port))
            time.sleep(max(0.0, period - (time.monotonic() - tick)))
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        cap.release()
    if errors:
        sys.exit(f"lidar failed: {errors[0]}")


if __name__ == "__main__":
    main()
