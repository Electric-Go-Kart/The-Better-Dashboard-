#!/usr/bin/env python3
"""Launch the desktop CARLA planner, models, telemetry bridge and dashboard."""

import argparse
from datetime import datetime
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time
import uuid


TOOLS = Path(__file__).resolve().parents[2]
REPO = TOOLS.parent
ML_PYTHON = TOOLS / ".venv-ml/bin/python"
CARLA_PYTHON = TOOLS / ".venv-carla/bin/python"
DASHBOARD = REPO / "build/dashboard/appQMLCDash"
PORTS = (5600, 5601, 5602, 5603, 5604, 5606, 5607, 5608, 5609, 5610, 5620, 5622, 5630)


def commands(args):
    lane = [str(ML_PYTHON), "-u", str(TOOLS / "process/lane_assist/seg_lane_node.py"),
            "--backend", "ncnn", "--no-display", "--latest-frame",
            "--seg-param", "models/twinlite_opt/out/nano_192x320.ncnn.param",
            "--seg-bin", "models/twinlite_opt/out/nano_192x320.ncnn.bin",
            "--seg-width", "320", "--seg-height", "192", "--seg-letterbox"]
    yolo = [str(ML_PYTHON), "-u", str(TOOLS / "process/emergency_braking_following/eb_vision_node.py"),
            "--backend", "ncnn", "--latest-frame",
            "--yolo-param", "models/yolo_opt/yolo-fastestv2-opt.param",
            "--yolo-bin", "models/yolo_opt/yolo-fastestv2-opt.bin",
            "--yolo-data", "models/yolo_opt/coco.data", "--yolo-out", "794,796"]
    planner = [str(CARLA_PYTHON), "-u", str(TOOLS / "process/simulated/eb_drive.py"),
               "--scenario", args.scenario, "--spawn", str(args.spawn),
               "--speed", str(args.speed), "--duration", str(args.duration),
               "--dashboard-detection-port", "5602",
               "--out", str(args.out)]
    bridge = [str(CARLA_PYTHON), "-u", str(TOOLS / "ingest/simulated/carla/carla_vesc_bridge.py"),
              "--iface", "vcan0", "--odom-port", "0", "--cam-port", "5610",
              "--lidar-x", "1.0", "--lidar-z", "0.5", "--no-detections"]
    return [("lane", lane), ("yolo", yolo), ("planner", planner),
            ("bridge", bridge), ("dashboard", [str(DASHBOARD)])]


def check_ports():
    for port in PORTS:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            try:
                probe.bind(("0.0.0.0", port))
            except OSError as exc:
                raise OSError(f"UDP port {port} is unavailable; stop competing dashboard or pipeline processes: {exc}") from exc


def check_prerequisites():
    for path in (ML_PYTHON, CARLA_PYTHON, DASHBOARD,
                 TOOLS / "models/twinlite_opt/out/nano_192x320.ncnn.param",
                 TOOLS / "models/twinlite_opt/out/nano_192x320.ncnn.bin",
                 TOOLS / "models/yolo_opt/yolo-fastestv2-opt.param",
                 TOOLS / "models/yolo_opt/yolo-fastestv2-opt.bin",
                 TOOLS / "models/yolo_opt/coco.data"):
        if not path.is_file():
            raise FileNotFoundError(f"Required file not found: {path}")

    try:
        with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as can:
            can.bind(("vcan0",))
    except OSError as exc:
        raise OSError(f"Cannot access vcan0; set up the virtual CAN interface first: {exc}") from exc

    check_ports()

    import carla
    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(5.0)
    world = client.get_world()
    if any(vehicle.attributes.get("role_name") == "hero"
           for vehicle in world.get_actors().filter("vehicle.*")):
        raise RuntimeError("A hero vehicle already exists. Stop the manual client or other driver and remove its hero first.")


def stop_processes(processes):
    for name, process in reversed(processes):
        if process.poll() is not None:
            continue
        print(f"[stop] {name}", flush=True)
        try:
            process.send_signal(signal.SIGINT)
            process.wait(timeout=5)
        except ProcessLookupError:
            process.wait()
        except subprocess.TimeoutExpired:
            print(f"[warning] {name} did not stop; terminating", file=sys.stderr, flush=True)
            process.terminate()
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                print(f"[warning] {name} did not terminate; killing", file=sys.stderr, flush=True)
                process.kill()
                process.wait()


def run(process_commands, dashboard_env):
    processes = []
    try:
        for name, command in process_commands:
            print(f"[start] {name}", flush=True)
            env = dashboard_env if name == "dashboard" else None
            processes.append((name, subprocess.Popen(command, cwd=TOOLS, env=env, start_new_session=True)))
        while True:
            completed = []
            for name, process in processes:
                code = process.poll()
                if code is not None:
                    completed.append((name, code))
            for name, code in completed:
                if code != 0 or name not in ("planner", "dashboard"):
                    print(f"[error] {name} exited with status {code}", file=sys.stderr, flush=True)
                    return 1
            if completed:
                print(f"[done] {completed[0][0]} exited normally", flush=True)
                return 0
            time.sleep(0.2)
    finally:
        stop_processes(processes)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", choices=("none", "lead-stop", "lead-slow", "ped-cross", "ped-sidewalk"),
                        default="ped-cross")
    parser.add_argument("--spawn", type=int, default=6)
    parser.add_argument("--speed", type=float, default=4.0, help="simulated target speed in m/s")
    parser.add_argument("--duration", type=float, default=600.0, help="simulated run duration in seconds")
    args = parser.parse_args()
    if not (0 <= args.speed < float("inf") and 0 < args.duration < float("inf")):
        parser.error("speed must be finite and nonnegative; duration must be finite and positive")

    env = os.environ.copy()
    env.update({"DASH_CAN_INTERFACE": "vcan0", "DASH_CAMERA_PORT": "5610",
                "DASH_SIMULATION_SETTINGS_UNLOCKED": "1",
                "DASH_SENSOR_BIND_ADDRESS": "127.0.0.1",
                "DASH_CAMERA_BIND": "127.0.0.1", "DASH_LIDAR_BIND": "127.0.0.1",
                "DASH_DETECTION_BIND": "127.0.0.1", "DASH_LATENCY_BIND": "127.0.0.1",
                "DASH_LIDAR_PORT": "5601", "DASH_DETECTION_PORT": "5602",
                "DASH_PLANNER_PORT": "5609", "DASH_LATENCY_PORT": "5630",
                "DASH_LEFT_CONTROLLER_ID": "1", "DASH_RIGHT_CONTROLLER_ID": "2",
                "DASH_LIDAR_SOURCE": "udp", "DASH_CAN_TEST_MODE": "0",
                "DASH_UI_SWEEP_TEST": "0", "DASH_BEV_DEMO": "0"})
    try:
        check_prerequisites()
        run_id = datetime.now().strftime("%Y%m%d-%H%M%S") + "-" + uuid.uuid4().hex[:8]
        args.out = TOOLS / "process/emergency_braking_following/runs" / f"desktop-{run_id}"
        print("Simulation only. Starting dashboard on vcan0 and local UDP ports; "
              "detections come from the simulated LiDAR and YOLO planner.", flush=True)
        print(f"Planner output: {args.out}", flush=True)
        return run(commands(args), env)
    except KeyboardInterrupt:
        print("\nDesktop pipeline stopped.", flush=True)
        return 0
    except (OSError, RuntimeError, ImportError) as exc:
        print(f"Desktop pipeline failed: {exc}", file=sys.stderr, flush=True)
        return 1


if __name__ == "__main__":
    sys.exit(main())
