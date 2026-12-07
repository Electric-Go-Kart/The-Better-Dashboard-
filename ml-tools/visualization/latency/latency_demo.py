"""Send synthetic matched detections and timing data to the local dashboard."""

import json
import socket
import time
import uuid


def send_sample(sock, session, seq):
    producer_ms = (75, 140, 230)[((seq - 1) // 8) % 3]
    scale = producer_ms / 100
    stages = [
        {"name": name, "start_ms": start * scale, "end_ms": end * scale}
        for name, start, end in (
            ("Camera wait", 0, 5),
            ("Segmentation", 5, 35),
            ("YOLO", 35, 75),
            ("Fusion", 75, 90),
            ("LiDAR sample age", 0, 90),
            ("Planner", 90, 100),
        )
    ]
    identity = {"session": session, "seq": seq}
    detection = {"objects": [], "latency_id": identity}
    telemetry = {
        "version": 1,
        **identity,
        "producer_ms": producer_ms,
        "sent_unix_ms": time.time_ns() // 1_000_000,
        "lidar_used": True,
        "stages": stages,
    }
    sock.sendto(json.dumps(detection).encode(), ("127.0.0.1", 5602))
    sock.sendto(json.dumps(telemetry).encode(), ("127.0.0.1", 5630))


def main():
    print("Sending synthetic latency data to localhost; press Ctrl+C to stop.", flush=True)
    session = uuid.uuid4().hex
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        seq = 1
        try:
            while True:
                send_sample(sock, session, seq)
                seq += 1
                time.sleep(0.5)
        except KeyboardInterrupt:
            print("\nStopped.")


if __name__ == "__main__":
    main()
