#!/usr/bin/env python3
"""Launch real camera and LiDAR feeds and publish fixed stationary-bench state."""

import argparse
import json
import math
import signal
import socket
import subprocess
import sys
import time
import uuid
from pathlib import Path


HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / "camera" / "real"))
import camera_config


def parser():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--camera", type=int, default=camera_config.CAMERA_INDEX)
    ap.add_argument("--lidar", default="/dev/ttyUSB0")
    ap.add_argument("--planner-host", default="127.0.0.1")
    ap.add_argument("--dashboard-host")
    ap.add_argument("--dashboard-camera-port", type=int, default=5600)
    ap.add_argument("--dashboard-lidar-port", type=int, default=5601)
    ap.add_argument("--lidar-port", type=int, default=5611)
    ap.add_argument("--lane-cam-port", type=int, default=5600)
    ap.add_argument("--yolo-cam-port", type=int, default=5606)
    ap.add_argument("--ego-port", type=int, default=5612)
    ap.add_argument("--cam-width", type=int, default=camera_config.OUTPUT_WIDTH)
    ap.add_argument("--cam-height", type=int, default=camera_config.OUTPUT_HEIGHT)
    ap.add_argument("--cam-fov", type=float, default=camera_config.HORIZONTAL_FOV_DEG)
    ap.add_argument("--fps", type=float, default=camera_config.OUTPUT_FPS)
    ap.add_argument("--jpeg-quality", type=int, default=camera_config.JPEG_QUALITY)
    ap.add_argument("--lidar-yaw", type=float, default=0.0)
    ap.add_argument("--mirrored", action="store_true")
    ap.add_argument("--mask", action="append", default=[], metavar="FROM,TO")
    ap.add_argument("--min-m", type=float, default=0.05)
    ap.add_argument("--max-m", type=float, default=25.0)
    ap.add_argument("--speed", type=float, default=0.0, help="fixed bench speed, not measured")
    ap.add_argument("--target-speed", type=float, default=2.24)
    ap.add_argument("--wheelbase", type=float, default=1.0)
    ap.add_argument("--max-steer-deg", type=float, default=25.0)
    ap.add_argument("--kart-width", type=float, default=1.1)
    ap.add_argument("--front-m", type=float, default=0.8)
    ap.add_argument("--rear-m", type=float, default=0.8)
    return ap


def commands(args):
    camera = [sys.executable, "-u", str(HERE / "camera" / "real" / "camera_bridge.py")]
    lidar = [sys.executable, "-u", str(HERE / "lidar" / "real" / "lidar_bridge.py")]
    for command, names in (
        (camera, ("camera", "planner_host", "dashboard_camera_port", "lane_cam_port",
                  "yolo_cam_port", "cam_width", "cam_height", "fps", "jpeg_quality")),
        (lidar, ("lidar", "planner_host", "dashboard_lidar_port", "lidar_port",
                 "lidar_yaw", "min_m", "max_m")),
    ):
        for name in names:
            command.extend(("--" + name.replace("_", "-"), str(getattr(args, name))))
        if args.dashboard_host:
            command.extend(("--dashboard-host", args.dashboard_host))
    if args.mirrored:
        lidar.append("--mirrored")
    for mask in args.mask:
        lidar.extend(("--mask", mask))
    return [("camera", camera), ("lidar", lidar)]


def ego_packet(args, session, seq):
    return json.dumps({
        "session": session, "seq": seq, "mode": "bench", "control": "none",
        "speed": args.speed, "yaw_rate": 0.0, "wheelbase": args.wheelbase,
        "max_steer": math.radians(args.max_steer_deg), "kart_width": args.kart_width,
        "front_m": args.front_m, "rear_m": args.rear_m, "max_range": args.max_m,
        "target_speed": args.target_speed, "cam_fov": args.cam_fov,
    }).encode()


def stop_processes(processes):
    for _, process in processes:
        if process.poll() is None:
            process.terminate()
    deadline = time.monotonic() + 5.0
    for _, process in processes:
        try:
            process.wait(timeout=max(0.0, deadline - time.monotonic()))
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


def interrupt(signum, frame):
    raise KeyboardInterrupt


def main():
    ap = parser()
    args = ap.parse_args()
    if not math.isfinite(args.fps) or args.fps <= 0:
        ap.error("--fps must be positive and finite")
    signal.signal(signal.SIGTERM, interrupt)
    processes = []
    try:
        for name, command in commands(args):
            processes.append((name, subprocess.Popen(command)))
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            session, seq = uuid.uuid4().hex, 0
            period = 1.0 / args.fps
            print("Stationary bench only: speed and yaw are fixed; no actuator control.", flush=True)
            while True:
                tick = time.monotonic()
                for name, process in processes:
                    code = process.poll()
                    if code is not None:
                        print(f"{name} ingest exited with status {code}", file=sys.stderr, flush=True)
                        return 1
                seq += 1
                sock.sendto(ego_packet(args, session, seq), (args.planner_host, args.ego_port))
                time.sleep(max(0.0, period - (time.monotonic() - tick)))
    except KeyboardInterrupt:
        return 0
    finally:
        stop_processes(processes)


if __name__ == "__main__":
    sys.exit(main())
