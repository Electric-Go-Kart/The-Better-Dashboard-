#!/usr/bin/env python3
"""Observation-only camera, STL-27L and VESC fusion for dashboard testing."""

import argparse
import json
import math
import socket
import struct
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np

TOOLS_ROOT = Path(__file__).resolve().parents[2]
for tool_path in (
    TOOLS_ROOT / "process",
    TOOLS_ROOT / "ingest" / "lidar",
    TOOLS_ROOT / "process" / "lane_assist",
    TOOLS_ROOT / "process" / "emergency_braking_following",
):
    sys.path.insert(0, str(tool_path))

import camera_models as ml
from optional_debug import start_debug_publisher, start_latency_publisher
from stl27l_decoder import STL27LPacketDecoder, crc8
import seg_lane_node as lane_node
from lane_controllers import PurePursuit
from eb_core import (
    Odometry, Params, Planner, PointWindow, SpeedController, Tracker, apply_boxes, cluster, dashboard_objects,
)


class LidarDecoder:
    """Decode complete STL-27L revolutions, keeping the forward 180 degrees."""

    def __init__(self):
        self.decoder = STL27LPacketDecoder()
        self.points = []
        self.last_angle = None

    @property
    def buffer(self):
        return self.decoder.buffer

    @buffer.setter
    def buffer(self, value):
        self.decoder.buffer = value

    @property
    def bad_crc(self):
        return self.decoder.bad_crc

    @bad_crc.setter
    def bad_crc(self, value):
        self.decoder.bad_crc = value

    def feed(self, data):
        scans = []
        for packet in self.decoder.feed(data):
            start, end = packet.start_angle, packet.end_angle
            if start >= 36000 or end >= 36000:
                continue
            if self.last_angle is not None and self.last_angle > 30000 and start < 6000:
                scans.append(np.asarray(self.points, dtype=np.float32).reshape(-1, 2))
                self.points = []
            self.last_angle = start
            span = (end - start) % 36000
            for i in range(12):
                distance = packet.distances_mm[i] / 1000
                angle = ((start + i * span / 11) % 36000) / 100
                if 0.05 <= distance <= 25 and (angle <= 90 or angle >= 270):
                    theta = math.radians(angle)
                    self.points.append((distance * math.cos(theta), distance * math.sin(theta)))
            if len(self.points) > 10000:
                raise RuntimeError("LiDAR produced too many points without completing a revolution")
        return scans


class Latest:
    def __init__(self):
        self.lock = threading.Lock()
        self.value = None
        self.error = None

    def set(self, value):
        with self.lock:
            self.value = value

    def fail(self, error):
        with self.lock:
            self.error = error

    def get(self):
        with self.lock:
            if self.error is not None:
                raise RuntimeError(f"Sensor reader failed: {self.error}") from self.error
            return self.value


def read_camera(cam, latest, stop):
    try:
        while not stop.is_set():
            ok, frame = cam.read()
            if not ok or frame is None:
                raise RuntimeError("Camera read failed")
            latest.set((time.monotonic(), frame))
    except Exception as exc:
        latest.fail(exc)


def read_lidar(port, latest, stop):
    decoder = LidarDecoder()
    try:
        while not stop.is_set():
            data = port.read(4096)
            for scan in decoder.feed(data):
                latest.set((time.monotonic(), scan, decoder.bad_crc))
    except Exception as exc:
        latest.fail(exc)


def read_can(bus, latest, stop, left_id, right_id):
    wheels = {}
    try:
        while not stop.is_set():
            msg = bus.recv(timeout=0.1)
            if msg is None or not msg.is_extended_id or msg.is_error_frame or msg.is_remote_frame:
                continue
            if msg.arbitration_id not in ((9 << 8) | left_id, (9 << 8) | right_id) or len(msg.data) < 8:
                continue
            wheels[msg.arbitration_id & 0xff] = (time.monotonic(), struct.unpack_from(">i", msg.data)[0])
            latest.set(wheels.copy())
    except Exception as exc:
        latest.fail(exc)


def wheel_motion(wheels, now, args):
    if wheels is None or any(i not in wheels or now - wheels[i][0] > args.can_timeout
                             for i in (args.left_id, args.right_id)):
        return None
    factor = 2 * math.pi * args.wheel_radius / (60 * args.pole_pairs * args.gear_ratio)
    left = wheels[args.left_id][1] * factor * args.left_sign
    right = wheels[args.right_id][1] * factor * args.right_sign
    return (left + right) / 2, (left - right) / args.track_width


def make_boxes(detections, width, height):
    return {"w": width, "h": height, "boxes": [
        {"cls": ml.COCO_TO_BEV[cls], "conf": float(score), "u0": float(x), "u1": float(x + w),
         "v0": float(y), "v1": float(y + h)}
        for score, cls, x, y, w, h in detections if cls in ml.COCO_TO_BEV
    ]}


def parser():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--camera", type=int, default=0)
    p.add_argument("--width", type=int, default=640)
    p.add_argument("--height", type=int, default=360)
    p.add_argument("--lidar-device", default="/dev/ttyUSB0")
    p.add_argument("--lidar-baud", type=int, default=921600)
    p.add_argument("--can", metavar="INTERFACE", help="receive VESC status from this SocketCAN interface")
    p.add_argument("--can-timeout", type=float, default=0.5)
    p.add_argument("--left-id", type=int, default=1)
    p.add_argument("--right-id", type=int, default=2)
    p.add_argument("--left-sign", type=int, choices=(-1, 1), default=1)
    p.add_argument("--right-sign", type=int, choices=(-1, 1), default=1)
    p.add_argument("--track-width", type=float, default=0.8)
    p.add_argument("--wheel-radius", type=float, default=0.12065)
    p.add_argument("--gear-ratio", type=float, default=30 / 9)
    p.add_argument("--pole-pairs", type=float, default=7)
    p.add_argument("--cam-fov", type=float, default=70.4)
    p.add_argument("--cam-height-m", type=float, default=1.0668)
    p.add_argument("--cam-pitch", type=float, default=0)
    p.add_argument("--cam-x", type=float, default=0, help="forward offset from lidar in metres")
    p.add_argument("--max-skew", type=float, default=0.25,
                   help="maximum frame/scan receipt-time difference for class matching, seconds")
    p.add_argument("--yolo-param", default=str(TOOLS_ROOT / "models" / "yolo_opt" / "yolo-fastestv2-opt.param"))
    p.add_argument("--yolo-bin", default=str(TOOLS_ROOT / "models" / "yolo_opt" / "yolo-fastestv2-opt.bin"))
    p.add_argument("--yolo-data", default=str(TOOLS_ROOT / "models" / "yolo_opt" / "coco.data"))
    p.add_argument("--yolo-in", default="input.1")
    p.add_argument("--yolo-out", default="794,796")
    p.add_argument("--yolo-conf", type=float, default=0.3)
    p.add_argument("--yolo-threads", type=int, default=1)
    p.add_argument("--seg-param", default=str(TOOLS_ROOT / "models" / "twinlite_opt" / "out" / "nano_384x640.ncnn.param"))
    p.add_argument("--seg-bin", default=str(TOOLS_ROOT / "models" / "twinlite_opt" / "out" / "nano_384x640.ncnn.bin"))
    p.add_argument("--seg-width", type=int, default=640)
    p.add_argument("--seg-height", type=int, default=384)
    p.add_argument("--seg-in", default="in0")
    p.add_argument("--seg-out-da", default="out0")
    p.add_argument("--seg-out-ll", default="out1")
    p.add_argument("--seg-threads", type=int, default=2)
    p.add_argument("--dashboard-host", help="send lidar and objects to this dashboard IP or hostname")
    p.add_argument("--dashboard-demo", action="store_true",
                   help="stationary bench planner and on-demand ML debug feeds")
    p.add_argument("--planner-port", type=int, default=5609)
    p.add_argument("--lidar-port", type=int, default=5601)
    p.add_argument("--detection-port", type=int, default=5602)
    p.add_argument("--latency-port", type=int, default=5630,
                   help="dashboard UDP latency telemetry port (default: 5630)")
    p.add_argument("--no-latency", action="store_true", help="disable optional latency telemetry")
    p.add_argument("--run-dir", default="fusion-runs")
    p.add_argument("--snapshot-every", type=int, default=0, help="save an annotated JPEG every N frames (0 disables)")
    p.add_argument("--max-frames", type=int, default=0)
    return p


def main():
    p = parser()
    a = p.parse_args()
    if (a.width <= 0 or a.height <= 0 or a.track_width <= 0 or a.wheel_radius <= 0
            or a.gear_ratio <= 0 or a.pole_pairs <= 0 or a.can_timeout <= 0
            or not 0 < a.cam_fov < 180 or a.cam_height_m <= 0 or a.max_skew <= 0
            or a.snapshot_every < 0 or a.max_frames < 0 or a.left_id == a.right_id
            or not 0 <= a.left_id <= 255 or not 0 <= a.right_id <= 255
            or not 1 <= a.latency_port <= 65535 or not 1 <= a.planner_port <= 65535):
        p.error("invalid geometry, timeout, frame count, controller IDs, or latency port")
    if a.dashboard_demo and (not a.dashboard_host or a.can):
        p.error("--dashboard-demo requires --dashboard-host and stationary mode without --can")
    import serial
    a.seg_letterbox = True
    seg, yolo = ml.SegNcnn(a), ml.YoloNcnn(a)
    lane_args = lane_node.build_parser().parse_args([])
    ground = lane_node.Ground(a.width, a.height, a.cam_fov, a.cam_x, a.cam_height_m, a.cam_pitch)
    estimator = lane_node.LaneEstimator(ground, lane_args)
    params = Params()
    if a.dashboard_demo:
        params.v_set, params.front_m, params.rear_m = 2.24, 0.8, 0.8
    odo, tracker, window, planner = Odometry(), Tracker(), PointWindow(params), Planner(params)
    controller = PurePursuit(0.775)
    speed_controller = SpeedController(params.a_max, 0.6)
    steer = nudge = 0.0
    last_control = None

    run = Path(a.run_dir) / time.strftime("%Y%m%d-%H%M%S")
    run.mkdir(parents=True, exist_ok=False)
    log = (run / "fusion.jsonl").open("x", encoding="utf-8")
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM) if a.dashboard_host else None
    latency = start_latency_publisher(a.dashboard_host, a.latency_port) if a.dashboard_host and not a.no_latency else None
    debug_image = start_debug_publisher(5620) if a.dashboard_demo else None
    debug_boxes = start_debug_publisher(5622) if a.dashboard_demo else None
    stop = threading.Event()
    camera = cv2.VideoCapture(a.camera)
    port = bus = None
    workers = []
    try:
        if not camera.isOpened():
            raise RuntimeError(f"Cannot open camera {a.camera}")
        camera.set(cv2.CAP_PROP_FRAME_WIDTH, a.width)
        camera.set(cv2.CAP_PROP_FRAME_HEIGHT, a.height)
        port = serial.Serial(a.lidar_device, a.lidar_baud, timeout=0.1)
        if a.can:
            import can
            bus = can.Bus(interface="socketcan", channel=a.can, receive_own_messages=False)
        cameras, scans, wheels = Latest(), Latest(), Latest()
        workers = [threading.Thread(target=read_camera, args=(camera, cameras, stop), daemon=True),
                   threading.Thread(target=read_lidar, args=(port, scans, stop), daemon=True)]
        if bus:
            workers.append(threading.Thread(target=read_can, args=(bus, wheels, stop, a.left_id, a.right_id), daemon=True))
        for worker in workers:
            worker.start()
        print(f"OBSERVATION ONLY; no actuator commands. Log: {run}", flush=True)
        print("CAN yaw is a wheel-speed estimate; dimensions and camera calibration require verification.", flush=True)
        if not a.can:
            print("STATIONARY BENCH MODE: speed and yaw are assumed zero; do not use while moving.", flush=True)
        last_frame = last_scan = None
        last_tick = None
        motion_was_valid = False
        frame_count = 0
        started = time.monotonic()
        while not a.max_frames or frame_count < a.max_frames:
            camera_sample = cameras.get()
            scans.get()
            if bus:
                wheels.get()
            if camera_sample is None or camera_sample[0] == last_frame:
                if time.monotonic() - (camera_sample[0] if camera_sample else started) > 5:
                    raise RuntimeError("No camera frames for 5 seconds")
                time.sleep(0.01)
                continue
            frame_at, image = camera_sample
            last_frame = frame_at
            if image.shape[:2] != (a.height, a.width):
                raise RuntimeError(f"Camera delivered {image.shape[1]}x{image.shape[0]}, requested {a.width}x{a.height}")
            timings = {} if latency is not None and not latency.failed else None
            seg_start = time.monotonic()
            da, ll = seg.infer(image, timings) if timings is not None else seg.infer(image)
            seg_end = time.monotonic()
            detections = yolo.infer(image, timings) if timings is not None else yolo.infer(image)
            boxes = make_boxes(detections, a.width, a.height)
            now = time.monotonic()
            motion = wheel_motion(wheels.get(), now, a) if bus else (0.0, 0.0)
            scan_sample = scans.get()
            scan_fresh = scan_sample is not None and now - scan_sample[0] <= params.lidar_timeout_s
            matched = (scan_fresh and now - frame_at <= 0.6
                       and abs(scan_sample[0] - frame_at) <= a.max_skew)
            clusters = []
            window_points = np.empty((0, 2), dtype=np.float32)
            # Missing motion invalidates motion-compensated history instead of assuming zero speed.
            if motion is None:
                if motion_was_valid:
                    odo, tracker = Odometry(), Tracker()
                    window = PointWindow(params)
                    estimator = lane_node.LaneEstimator(ground, lane_args)
                motion_was_valid = False
                last_tick = None
                lane = estimator.update(da, ll, now)
            else:
                speed, yaw = motion
                if bus and not motion_was_valid:
                    odo, tracker = Odometry(), Tracker()
                    window = PointWindow(params)
                    estimator = lane_node.LaneEstimator(ground, lane_args)
                dt = now - last_tick if last_tick is not None else 0.0
                if dt > a.can_timeout and bus:
                    odo, tracker = Odometry(), Tracker()
                    window = PointWindow(params)
                    estimator = lane_node.LaneEstimator(ground, lane_args)
                    dt = 0.0
                odo.step(speed, yaw, dt)
                pose = (speed * dt, 0.0, yaw * dt) if dt else None
                lane = estimator.update(da, ll, now, pose)
                last_tick, motion_was_valid = now, True
                if scan_fresh and scan_sample[0] != last_scan:
                    window.add(scan_sample[0], scan_sample[1], odo)
                    last_scan = scan_sample[0]
                window_points = window.current(now, odo)
                clusters = cluster(window_points, params.cell_m, params.min_points)
                tracker.update(clusters, now, odo)
                if matched:
                    apply_boxes(tracker.tracks, boxes, a.cam_fov)
            active_lane = {k: lane[k] for k in ("valid", "offset", "heading", "curv", "conf")}
            active_lane["width"] = estimator.width
            objects = dashboard_objects(tracker.tracks) if motion is not None and scan_fresh else []
            fusion_end = time.monotonic()
            decision = None
            d = None
            valid_lane = lane["valid"] and now - frame_at <= 0.6
            if a.dashboard_demo:
                params.v_set = 2.24 if valid_lane else 0.0
            if motion is not None and (a.dashboard_demo or (scan_fresh and valid_lane)):
                d = planner.plan(now, motion[0], motion[1], tracker.tracks,
                                 active_lane if valid_lane else None, now - window.last_t)
                decision = {"state": d.state, "target_speed": d.v_target, "nudge": d.nudge}
            planner_end = time.monotonic()
            scan = scan_sample[1] if scan_fresh else np.empty((0, 2), dtype=np.float32)
            result = {"time": time.time(), "frame_monotonic": frame_at, "frame_age_s": now - frame_at,
                      "lidar_age_s": now - scan_sample[0] if scan_sample else None,
                      "boxes_matched": bool(matched and motion is not None),
                      "motion": {"speed_m_s": motion[0], "yaw_rad_s": motion[1],
                                 "source": "vesc-estimated" if bus else "stationary-assumed"} if motion else None,
                      "lane": active_lane, "boxes": boxes, "lidar_xy_m": scan.tolist(),
                      "objects": objects, "decision": decision}
            log.write(json.dumps(result, allow_nan=False) + "\n")
            log.flush()
            if sock:
                if scan_fresh:
                    sock.sendto(np.clip(np.rint(scan * 100), -32768, 32767).astype("<i2").tobytes(),
                                (a.dashboard_host, a.lidar_port))
                detection = {"objects": objects}
                if latency is not None and not latency.failed:
                    detection["latency_id"] = {"session": latency.session, "seq": frame_count + 1}
                packet = json.dumps(detection, allow_nan=False).encode()
                sent_at = time.monotonic()
                sent_unix_ms = time.time_ns() // 1_000_000
                sock.sendto(packet,
                            (a.dashboard_host, a.detection_port))
                if latency is not None and not latency.failed:
                    lidar_used = bool(scan_fresh and motion is not None)
                    origin = min(frame_at, scan_sample[0]) if lidar_used else frame_at

                    def stage(name, start, end):
                        return {"name": name, "start_ms": (start - origin) * 1000,
                                "end_ms": (end - origin) * 1000}

                    stages = [stage("Camera wait", frame_at, seg_start),
                              stage("Segmentation", seg_start, seg_end),
                              stage("YOLO", seg_end, now),
                              stage("Fusion", now, fusion_end)]
                    for entry, prefix in ((stages[1], "seg"), (stages[2], "yolo")):
                        entry["details_ms"] = {
                            name: timings[f"{prefix}_{name}"] * 1000
                            for name in ("preprocess", "ncnn_extract", "postprocess")
                            if f"{prefix}_{name}" in timings
                        }
                    if lidar_used:
                        stages.append(stage("LiDAR sample age", scan_sample[0], fusion_end))
                    if decision is not None:
                        stages.append(stage("Planner", fusion_end, planner_end))
                    latency.send({"version": 1, **detection["latency_id"], "producer_ms": (sent_at - origin) * 1000,
                                  "sent_unix_ms": sent_unix_ms, "stages": stages, "lidar_used": lidar_used})
                if a.dashboard_demo:
                    points = window_points if scan_fresh else np.empty((0, 2), dtype=np.float32)
                    if len(points) > 700:
                        points = points[:: -(-len(points) // 700)]
                    debug = {"state": d.state if d else "UNAVAILABLE", "v": motion[0],
                             "v_target": d.v_target if d else 0.0, "nudge": d.nudge if d else 0.0,
                             "a_req": d.a_req if d else None, "gap": d.gap if d else None,
                             "lane": active_lane if d and valid_lane else None, "pts": points.tolist(),
                             "kart": [params.kart_width, params.front_m, params.rear_m, params.margin],
                             "mode": "stationary-bench", "control": "observation-only"}
                    if d:
                        dt = min(max(now - last_control, 0.001), 0.5) if last_control is not None else 0.001
                        nudge += max(-0.5 * dt, min(0.5 * dt, d.nudge - nudge))
                        if valid_lane:
                            desired = controller.update(active_lane["offset"] + nudge, active_lane["heading"],
                                                        max(6.0, 1.1 * motion[0]), active_lane.get("curv", 0),
                                                        motion[0], 1.0, math.radians(25), dt)
                            steer += max(-2.5 * dt, min(2.5 * dt, desired - steer))
                            debug["steer"] = steer
                        else:
                            steer = 0.0
                        throttle, brake = speed_controller.update(motion[0], d.v_target, d.a_brake, dt)
                        debug.update(throttle=throttle, brake=brake)
                        last_control = now
                    else:
                        steer = nudge = 0.0
                        last_control = None
                        controller = PurePursuit(0.775)
                        speed_controller = SpeedController(params.a_max, 0.6)
                    sock.sendto(json.dumps(debug, allow_nan=False).encode(), (a.dashboard_host, a.planner_port))
                    if debug_image is not None and debug_image.ready():
                        try:
                            debug_image.send(lane_node.encode_debug_image(image, da, ll))
                        except (ValueError, cv2.error) as exc:
                            print(f"ML debug image failed: {exc}", file=sys.stderr, flush=True)
                    if debug_boxes is not None and debug_boxes.ready():
                        debug_boxes.send(b"J" + json.dumps(boxes, allow_nan=False).encode())
            frame_count += 1
            if a.snapshot_every and frame_count % a.snapshot_every == 0:
                display = lane_node.render(image, da, ll, estimator, lane, 0, (now - frame_at) * 1000)
                for box in boxes["boxes"]:
                    cv2.rectangle(display, (int(box["u0"]), int(box["v0"])),
                                  (int(box["u1"]), int(box["v1"])), (0, 255, 0), 2)
                if not cv2.imwrite(str(run / f"{frame_count:06d}.jpg"), display):
                    raise RuntimeError("Could not write snapshot")
            print(f"frame={frame_count} age={now-frame_at:.2f}s lidar={'fresh' if scan_fresh else 'STALE'} "
                  f"motion={'ok' if motion else 'UNAVAILABLE'} lane={lane['valid']} boxes={len(boxes['boxes'])} "
                  f"box_match={'eligible' if matched else 'skipped'} "
                  f"scan_points={len(scan)} planner_points={len(window_points)} clusters={len(clusters)} "
                  f"tracks={len(objects)} fused={sum(obj['src'] == 'fused' for obj in objects)} "
                  f"decision={decision['state'] if decision else 'unavailable'}", flush=True)
    finally:
        stop.set()
        for worker in workers:
            worker.join(timeout=2)
        camera.release()
        if port:
            port.close()
        if bus:
            bus.shutdown()
        if sock:
            try:
                sock.sendto(b'{"objects":[]}', (a.dashboard_host, a.detection_port))
            finally:
                sock.close()
        if latency is not None:
            latency.close()
        if debug_image is not None:
            debug_image.close()
        if debug_boxes is not None:
            debug_boxes.close()
        log.close()


if __name__ == "__main__":
    main()
