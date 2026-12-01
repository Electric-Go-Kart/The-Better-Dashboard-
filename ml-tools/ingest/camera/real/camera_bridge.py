#!/usr/bin/env python3
"""Send camera JPEGs to the lane, YOLO and optional dashboard feeds."""

import argparse
import math
import signal
import socket
import time

import cv2

import camera_config


def interrupt(signum, frame):
    raise KeyboardInterrupt


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--camera", type=int, default=camera_config.CAMERA_INDEX, help="OpenCV camera index")
    ap.add_argument("--planner-host", default="127.0.0.1")
    ap.add_argument("--dashboard-host")
    ap.add_argument("--dashboard-camera-port", type=int, default=5600)
    ap.add_argument("--lane-cam-port", type=int, default=5600)
    ap.add_argument("--yolo-cam-port", type=int, default=5606)
    ap.add_argument("--cam-width", type=int, default=camera_config.OUTPUT_WIDTH)
    ap.add_argument("--cam-height", type=int, default=camera_config.OUTPUT_HEIGHT)
    ap.add_argument("--fps", type=float, default=camera_config.OUTPUT_FPS)
    ap.add_argument("--jpeg-quality", type=int, default=camera_config.JPEG_QUALITY)
    args = ap.parse_args()
    if not math.isfinite(args.fps) or args.fps <= 0:
        ap.error("--fps must be positive and finite")

    signal.signal(signal.SIGTERM, interrupt)
    cap = cv2.VideoCapture(args.camera)
    if not cap.isOpened():
        cap.release()
        raise SystemExit(f"cannot open camera {args.camera}")
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            period = 1.0 / args.fps
            while True:
                tick = time.monotonic()
                ok, frame = cap.read()
                if not ok:
                    raise SystemExit("camera read failed")
                frame = cv2.resize(frame, (args.cam_width, args.cam_height))
                encoded, jpeg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, args.jpeg_quality])
                if not encoded:
                    raise SystemExit("camera JPEG encoding failed")
                packet = jpeg.tobytes()
                for port in (args.lane_cam_port, args.yolo_cam_port):
                    sock.sendto(packet, (args.planner_host, port))
                if args.dashboard_host:
                    sock.sendto(packet, (args.dashboard_host, args.dashboard_camera_port))
                time.sleep(max(0.0, period - (time.monotonic() - tick)))
    except KeyboardInterrupt:
        pass
    finally:
        cap.release()


if __name__ == "__main__":
    main()
