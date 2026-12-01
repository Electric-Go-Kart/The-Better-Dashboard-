#!/usr/bin/env python3
"""Run and monitor the Pi sensor and ML processes in one terminal."""

import argparse
import json
import math
import select
import socket
import subprocess
import sys
import time
from pathlib import Path


HERE = Path(__file__).resolve().parent
TOOLS = HERE.parents[1]
sys.path.insert(0, str(TOOLS / "ingest" / "camera" / "real"))
import camera_config

SENSOR_OPTIONS = {
    "--fps", "--jpeg-quality", "--lidar-yaw", "--mirrored", "--mask", "--min-m", "--max-m",
    "--target-speed", "--wheelbase", "--max-steer-deg", "--kart-width", "--front-m", "--rear-m",
}


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def valid_packet(kind, packet):
    if kind.startswith("camera"):
        return packet.startswith(b"\xff\xd8") and packet.endswith(b"\xff\xd9")
    if kind == "lidar":
        return len(packet) >= 4 and len(packet) % 4 == 0
    try:
        message = json.loads(packet)
    except (ValueError, UnicodeDecodeError):
        return False
    if not isinstance(message, dict):
        return False
    if kind == "ego":
        return (isinstance(message.get("session"), str) and bool(message["session"])
                and type(message.get("seq")) is int
                and finite(message.get("speed")) and finite(message.get("yaw_rate")))
    if kind == "odometry":
        return all(finite(message.get(k)) for k in ("t", "vl", "vr"))
    if kind == "lane":
        return type(message.get("valid")) is bool
    if kind == "yolo":
        return finite(message.get("w")) and message["w"] > 0 and isinstance(message.get("boxes"), list)
    raise ValueError(f"unknown stream: {kind}")


class StreamMonitor:
    """Forward existing UDP streams locally and report valid traffic and dropouts."""

    def __init__(self, simulation, stale_after, streams=None):
        self.stale_after = stale_after
        self.sockets = {}
        self.destinations = {}
        self.last_seen = {}
        self.states = {}
        self.invalid = set()
        if streams is None:
            streams = [("camera-lane", 5600), ("camera-yolo", 5606),
                       ("lane", 5604), ("yolo", 5607), ("lidar", 5611), ("ego", 5612)]
            if simulation:
                streams.append(("odometry", 5603))
        targets = []
        try:
            for name, port in streams:
                source = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                try:
                    source.bind(("0.0.0.0", port))
                    target = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                    try:
                        target.bind(("127.0.0.1", 0))
                    except OSError:
                        target.close()
                        raise
                    targets.append(target)
                    target_port = target.getsockname()[1]
                except OSError:
                    source.close()
                    raise
                self.sockets[source] = name
                self.destinations[name] = target_port
                self.states[name] = "waiting"
        except OSError:
            self.close()
            raise
        finally:
            for target in targets:
                target.close()

    def receive(self, timeout):
        ready, _, _ = select.select(list(self.sockets), [], [], timeout)
        now = time.monotonic()
        for source in ready:
            packet, _ = source.recvfrom(65535)
            name = self.sockets[source]
            source.sendto(packet, ("127.0.0.1", self.destinations[name]))
            if valid_packet(name, packet):
                self.invalid.discard(name)
                self.last_seen[name] = now
                if self.states[name] != "receiving":
                    print(f"[check] {name}: receiving", flush=True)
                    self.states[name] = "receiving"
            elif name not in self.invalid:
                print(f"[check] {name}: invalid packet", file=sys.stderr, flush=True)
                self.invalid.add(name)
        for name, last in self.last_seen.items():
            if now - last > self.stale_after and self.states[name] != "stale":
                print(f"[check] {name}: stale (no valid packets for {self.stale_after:g}s)", flush=True)
                self.states[name] = "stale"

    def close(self):
        for source in self.sockets:
            source.close()
        self.sockets.clear()


def parser():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("mode", choices=("bench", "simulation"))
    ap.add_argument("--dashboard-host", required=True, help="dashboard/desktop IP address or hostname")
    ap.add_argument("--seg-param", required=True, help="TwinLiteNet ncnn .param file")
    ap.add_argument("--seg-bin", required=True, help="TwinLiteNet ncnn .bin file")
    ap.add_argument("--yolo-repo", required=True, help="YOLO repository containing data/coco.data")
    ap.add_argument("--yolo-param", required=True, help="YOLO ncnn .param file")
    ap.add_argument("--yolo-bin", required=True, help="YOLO ncnn .bin file")
    ap.add_argument("--yolo-out", default="794,796")
    ap.add_argument("--camera", type=int, default=camera_config.CAMERA_INDEX, help="bench OpenCV camera index")
    ap.add_argument("--lidar", default="/dev/ttyUSB0", help="bench lidar serial device")
    ap.add_argument("--speed", type=float, default=0.0, help="bench FIXED speed, m/s; not measured")
    ap.add_argument("--stale-after", type=float, default=5.0, help="seconds without valid packets before warning")
    ap.add_argument("--sensor-arg", action="append", default=[], metavar="ARG",
                    help="additional bench_setup.py argument; repeat, using --sensor-arg=VALUE")
    return ap


def commands(args, ports):
    python = sys.executable
    if args.mode == "bench":
        cam_width = camera_config.OUTPUT_WIDTH
        cam_height = camera_config.OUTPUT_HEIGHT
        cam_fov = camera_config.HORIZONTAL_FOV_DEG
    else:
        cam_width, cam_height, cam_fov = 640, 360, 70.4
    lane = [python, "-u", str(TOOLS / "process" / "lane_assist" / "seg_lane_node.py"),
            "--backend", "ncnn", "--no-display", "--latest-frame",
            "--seg-param", args.seg_param, "--seg-bin", args.seg_bin,
            "--seg-width", "640", "--seg-height", "384", "--seg-letterbox",
            "--cam-width", str(cam_width), "--cam-height", str(cam_height), "--cam-fov", str(cam_fov),
            "--cam-x", "0.8", "--cam-height-m", "1.5",
            "--port", str(ports["camera-lane"]), "--state-udp", "127.0.0.1:5604",
            "--odom-port", str(ports["odometry"] if args.mode == "simulation" else 0)]
    yolo = [python, "-u", str(HERE / "eb_vision_node.py"), "--backend", "ncnn", "--latest-frame",
            "--port", str(ports["camera-yolo"]), "--yolo-repo", args.yolo_repo,
            "--yolo-param", args.yolo_param, "--yolo-bin", args.yolo_bin, "--yolo-out", args.yolo_out]
    planner = [python, "-u", str(HERE / "pi_planner.py"), "--desktop-host", args.dashboard_host,
               "--ego-port", str(ports["ego"]), "--lidar-port", str(ports["lidar"]),
               "--lane-port", str(ports["lane"]), "--boxes-port", str(ports["yolo"]),
               "--dashboard-detection-port", "5602" if args.mode == "bench" else "0"]
    result = [("lane", lane), ("yolo", yolo), ("planner", planner)]
    if args.mode == "bench":
        sensor = [python, "-u", str(TOOLS / "ingest" / "bench_setup.py"),
                  "--camera", str(args.camera),
                  "--lidar", args.lidar, "--speed", str(args.speed),
                  "--dashboard-host", args.dashboard_host]
        result.append(("sensor bridge", sensor + args.sensor_arg))
    return result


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


def run(args):
    if not finite(args.stale_after) or args.stale_after <= 0 or not finite(args.speed):
        raise ValueError("speed must be finite and stale-after must be positive and finite")
    if args.mode != "bench" and args.sensor_arg:
        raise ValueError("--sensor-arg is only available in bench mode")
    for arg in args.sensor_arg:
        if arg.startswith("--") and arg.partition("=")[0] not in SENSOR_OPTIONS:
            raise ValueError(f"unsupported sensor argument: {arg}")
    for label, path in (("seg-param", args.seg_param), ("seg-bin", args.seg_bin),
                        ("yolo-param", args.yolo_param), ("yolo-bin", args.yolo_bin),
                        ("YOLO config", str(Path(args.yolo_repo) / "data" / "coco.data"))):
        if not Path(path).is_file():
            raise ValueError(f"{label} file not found: {path}")
    processes = []
    monitor = StreamMonitor(args.mode == "simulation", args.stale_after)
    try:
        print("[check] waiting for: " + ", ".join(monitor.states), flush=True)
        if args.mode == "bench":
            print(f"[check] BENCH ONLY: speed is fixed at {args.speed:g} m/s; yaw is fixed at zero. "
                  "No CAN, IMU, measured odometry or actuator control.", flush=True)
        else:
            print("[check] SIMULATION: waiting for CARLA sensor and simulated odometry streams.", flush=True)
        for name, command in commands(args, monitor.destinations):
            print(f"[start] {name}", flush=True)
            processes.append((name, subprocess.Popen(command)))
        next_report = time.monotonic() + 10.0
        while True:
            monitor.receive(0.2)
            for name, process in processes:
                code = process.poll()
                if code is not None:
                    print(f"[error] {name} exited with status {code}", file=sys.stderr, flush=True)
                    return 1
            if time.monotonic() >= next_report:
                waiting = [name for name, state in monitor.states.items() if state == "waiting"]
                if waiting:
                    print("[check] still waiting for: " + ", ".join(waiting), flush=True)
                next_report = time.monotonic() + 10.0
    finally:
        stop_processes(processes)
        monitor.close()


def main():
    args = parser().parse_args()
    try:
        return run(args)
    except KeyboardInterrupt:
        print("\nStopping Pi processes.", flush=True)
        return 0
    except (OSError, ValueError) as exc:
        print(f"Pi setup failed: {exc}", file=sys.stderr, flush=True)
        return 1


if __name__ == "__main__":
    sys.exit(main())
