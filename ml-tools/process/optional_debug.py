"""Start the optional dashboard debug publisher without blocking processing."""

import sys
from pathlib import Path


def start_debug_publisher(port):
    try:
        directory = Path(__file__).resolve().parents[1] / "visualization" / "debug_stream"
        if not (directory / "debug_stream.py").is_file():
            raise FileNotFoundError(f"debug publisher not found: {directory / 'debug_stream.py'}")
        debug_path = str(directory)
        if debug_path not in sys.path:
            sys.path.insert(0, debug_path)
        from debug_stream import DebugPublisher
        return DebugPublisher(port)
    except (ImportError, OSError, RuntimeError) as exc:
        print(f"ML debug disabled on UDP {port}: {exc}", file=sys.stderr, flush=True)
        return None


def start_latency_publisher(host, port):
    try:
        directory = Path(__file__).resolve().parents[1] / "visualization" / "latency"
        if not (directory / "latency_publisher.py").is_file():
            raise FileNotFoundError(f"latency publisher not found: {directory / 'latency_publisher.py'}")
        path = str(directory)
        if path not in sys.path:
            sys.path.insert(0, path)
        from latency_publisher import LatencyPublisher
        return LatencyPublisher(host, port)
    except (ImportError, OSError, RuntimeError) as exc:
        print(f"Latency telemetry disabled on UDP {port}: {exc}", file=sys.stderr, flush=True)
        return None
