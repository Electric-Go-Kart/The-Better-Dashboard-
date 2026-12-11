"""Camera frame readers for UDP JPEG, local cameras and image folders."""

import glob
import os
import socket
import sys

import cv2
import numpy as np


def frames_udp(port, latest=False):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("0.0.0.0", port))
    sock.settimeout(2.0)
    print(f"Waiting for JPEG frames on UDP {port} ...")
    try:
        while True:
            try:
                data = sock.recv(65535)
            except socket.timeout:
                print("no frames (is the bridge running with camera enabled?)")
                continue
            if latest:
                sock.setblocking(False)
                try:
                    while True:
                        data = sock.recv(65535)
                except BlockingIOError:
                    pass
                finally:
                    sock.settimeout(2.0)
            img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
            if img is not None:
                yield "udp", img
    finally:
        sock.close()


def frames_camera(index):
    capture = cv2.VideoCapture(index)
    try:
        if not capture.isOpened():
            raise RuntimeError(f"Could not open camera {index}")
        print(f"Reading camera {index} ...")
        while True:
            ok, img = capture.read()
            if not ok or img is None:
                raise RuntimeError(f"Failed to read frame from camera {index}")
            yield f"camera:{index}", img
    finally:
        capture.release()


def frames_folder(path, loop):
    files = sorted(f for ext in ("jpg", "jpeg", "png") for f in glob.glob(os.path.join(path, f"*.{ext}")))
    if not files:
        sys.exit(f"no images in {path}")
    while True:
        for f in files:
            img = cv2.imread(f)
            if img is not None:
                yield os.path.basename(f), img
        if not loop:
            return


