"""Short-lived UDP subscriptions for optional bench debugging on a trusted LAN."""

import socket
import sys
import threading
import time

REQUEST = b"KART_DEBUG_V1"
STOP = b"KART_DEBUG_STOP_V1"
LEASE_SECONDS = 2.5


class DebugPublisher:
    def __init__(self, port):
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.socket.bind(("0.0.0.0", port))
        except OSError as exc:
            self.socket.close()
            self.socket = None
            print(f"ML debug disabled: cannot bind UDP {port}: {exc}", file=sys.stderr, flush=True)
        self.subscriber = None
        self.expires = 0.0
        self.last_sent = 0.0
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.worker = None
        if self.socket:
            self.socket.settimeout(0.2)
            self.worker = threading.Thread(target=self._receive, daemon=True)
            self.worker.start()

    def _receive(self):
        while not self.stop_event.is_set():
            try:
                data, peer = self.socket.recvfrom(128)
            except socket.timeout:
                continue
            except OSError as exc:
                if not self.stop_event.is_set():
                    print(f"ML debug disabled: receive failed: {exc}", file=sys.stderr, flush=True)
                    self.stop_event.set()
                return
            with self.lock:
                if data == REQUEST:
                    self.subscriber = peer
                    self.expires = time.monotonic() + LEASE_SECONDS
                elif data == STOP and peer == self.subscriber:
                    self.subscriber = None
                    self.expires = 0.0

    def ready(self):
        with self.lock:
            now = time.monotonic()
            return (not self.stop_event.is_set() and self.subscriber is not None
                    and now < self.expires and now - self.last_sent >= 0.2)

    def send(self, data):
        with self.lock:
            if self.stop_event.is_set() or self.subscriber is None or time.monotonic() >= self.expires:
                return
            try:
                self.socket.sendto(data, self.subscriber)
            except OSError as exc:
                print(f"ML debug disabled: send failed: {exc}", file=sys.stderr, flush=True)
                self.stop_event.set()
            else:
                self.last_sent = time.monotonic()

    def close(self):
        self.stop_event.set()
        if self.worker:
            self.worker.join()
        if self.socket:
            self.socket.close()
            self.socket = None
