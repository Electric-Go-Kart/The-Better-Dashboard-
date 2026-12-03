"""Optional, non-blocking telemetry for the dashboard latency view."""

import json
import socket
import sys
import uuid


class LatencyPublisher:
    def __init__(self, host, port):
        self.address = socket.getaddrinfo(host, port, socket.AF_INET, socket.SOCK_DGRAM)[0][4]
        self.session = uuid.uuid4().hex
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.setblocking(False)
        self.failed = False

    def send(self, packet):
        if self.failed:
            return
        try:
            self.socket.sendto(json.dumps(packet, allow_nan=False).encode(), self.address)
        except (OSError, ValueError) as exc:
            print(f"Latency telemetry disabled: {exc}", file=sys.stderr, flush=True)
            self.failed = True

    def close(self):
        self.socket.close()
