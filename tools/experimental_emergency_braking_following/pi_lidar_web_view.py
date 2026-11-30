#!/usr/bin/env python3
"""Serve a scaled live 360-degree STL-27L scan plot from the Pi."""
import argparse
import json
import math
import os
import select
import sys
import termios
import threading
import tty
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from test_lidar_sensor import PACKET_SIZE, packets  # noqa: E402


PAGE = """<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Raw STL-27L scan</title>
<style>
* { box-sizing: border-box }
body { margin: 0; padding: 18px; background: #101714; color: #e6eee9;
       font: 15px system-ui, sans-serif }
header { display: flex; flex-wrap: wrap; align-items: center; gap: 18px; margin-bottom: 12px }
h1 { margin: 0; font-size: 21px }
.metrics { display: flex; flex-wrap: wrap; gap: 18px; color: #b6c8bd }
.metric strong { color: #fff; font-variant-numeric: tabular-nums }
label { display: flex; align-items: center; gap: 8px; color: #b6c8bd }
input { width: 76px; padding: 5px; background: #202b25; color: white; border: 1px solid #53675b;
        border-radius: 4px }
main { display: grid; grid-template-columns: minmax(320px, 1fr) minmax(240px, 380px); gap: 18px }
canvas { width: 100%; aspect-ratio: 1; background: #121b17; border: 1px solid #34463b }
#sectors { width: 100%; height: 180px; background: #121b17; border: 1px solid #34463b }
.note { color: #9eb1a5; font-size: 13px; line-height: 1.5 }
#status { color: #78e0a9 }
#status.error { color: #ff887b }
@media (max-width: 760px) { main { grid-template-columns: 1fr } }
</style>
</head>
<body>
<header>
  <h1>Raw STL-27L scan</h1>
  <div class="metrics">
    <span class="metric">Status <strong id="status">waiting for sensor</strong></span>
    <span class="metric">Packets <strong id="packets">-</strong></span>
    <span class="metric">Returns <strong id="returns">-</strong></span>
    <span class="metric">Nearest <strong id="nearest">-</strong></span>
    <span class="metric">CRC errors <strong id="crc">-</strong></span>
  </div>
  <label>Plot radius (m) <input id="range" type="number" min="0.5" max="100" step="0.5" value="10"></label>
</header>
<main>
  <canvas id="plot" aria-label="Top-down polar lidar scan"></canvas>
  <section>
    <h2>Returns by angle</h2>
    <canvas id="sectors" aria-label="Raw lidar return count per ten-degree sector"></canvas>
    <p class="note">Each bar counts nonzero returns in a 10° sector for the latest rotation.
    In both views, 0° is forward, positive angles are to the right, and 180° is behind.
    The plot radius only changes zoom; return counts include all distances.</p>
    <p class="note">Raw serial returns before planner filtering. Blank directions mean the sensor
    reported no nonzero range there. Keep the sensor still and place room surfaces around it to
    check coverage.</p>
  </section>
</main>
<script>
const plot = document.querySelector("#plot");
const sectors = document.querySelector("#sectors");
const radiusInput = document.querySelector("#range");
let scan = null;
function setupCanvas(canvas) {
  const rect = canvas.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  canvas.width = Math.round(rect.width * dpr);
  canvas.height = Math.round(rect.height * dpr);
  const ctx = canvas.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  return {ctx, w: rect.width, h: rect.height};
}
function draw() {
  if (!scan) return;
  const {ctx, w, h} = setupCanvas(plot);
  ctx.clearRect(0, 0, w, h);
  const cx = w / 2, cy = h / 2;
  const edge = Math.min(w, h) / 2 - 30;
  const range = Math.max(0.5, Number(radiusInput.value) || 10);
  const scale = edge / range;
  ctx.lineWidth = 1;
  ctx.font = "12px system-ui";
  ctx.textAlign = "left";
  for (let r = 1; r <= range; r += Math.max(1, Math.ceil(range / 8))) {
    ctx.beginPath();
    ctx.arc(cx, cy, r * scale, 0, 2 * Math.PI);
    ctx.strokeStyle = "#34463b";
    ctx.stroke();
    ctx.fillStyle = "#9eb1a5";
    ctx.fillText(r + " m", cx + 4, cy - r * scale + 14);
  }
  for (let deg = 0; deg < 360; deg += 30) {
    const a = deg * Math.PI / 180;
    const x = cx + Math.sin(a) * edge;
    const y = cy - Math.cos(a) * edge;
    ctx.beginPath();
    ctx.moveTo(cx, cy);
    ctx.lineTo(x, y);
    ctx.strokeStyle = deg % 90 === 0 ? "#53675b" : "#29382f";
    ctx.stroke();
    ctx.fillStyle = "#b6c8bd";
    ctx.textAlign = deg === 0 || deg === 180 ? "center" : (deg < 180 ? "left" : "right");
    ctx.fillText(deg + "°", cx + Math.sin(a) * (edge + 15), cy - Math.cos(a) * (edge + 15) + 4);
  }
  ctx.fillStyle = "#55e49a";
  for (const [x, y, d] of scan.points) {
    if (d > range) continue;
    ctx.fillRect(cx + y * scale - 1.5, cy - x * scale - 1.5, 3, 3);
  }
  ctx.fillStyle = "#fff";
  ctx.beginPath();
  ctx.arc(cx, cy, 4, 0, 2 * Math.PI);
  ctx.fill();

  const chart = setupCanvas(sectors);
  chart.ctx.clearRect(0, 0, chart.w, chart.h);
  const maxCount = Math.max(1, ...scan.sectors);
  const barW = chart.w / scan.sectors.length;
  chart.ctx.fillStyle = "#55e49a";
  scan.sectors.forEach((count, i) => {
    const bh = count / maxCount * (chart.h - 28);
    chart.ctx.fillRect(i * barW + 1, chart.h - 20 - bh, Math.max(1, barW - 2), bh);
  });
  chart.ctx.fillStyle = "#b6c8bd";
  chart.ctx.font = "12px system-ui";
  chart.ctx.textAlign = "left";
  for (let deg = 0; deg < 360; deg += 60) {
    chart.ctx.fillText(deg + "°", deg / 360 * chart.w, chart.h - 4);
  }
}
async function update() {
  try {
    const response = await fetch("/scan", {cache: "no-store"});
    if (!response.ok) throw new Error("HTTP " + response.status);
    scan = await response.json();
    document.querySelector("#status").textContent = "live";
    document.querySelector("#status").classList.remove("error");
    document.querySelector("#packets").textContent = scan.packets;
    document.querySelector("#returns").textContent = scan.returns;
    document.querySelector("#nearest").textContent = scan.nearest == null ? "none" : scan.nearest.toFixed(2) + " m";
    document.querySelector("#crc").textContent = scan.bad_crc;
    draw();
  } catch (error) {
    const status = document.querySelector("#status");
    status.textContent = error.message;
    status.classList.add("error");
  }
}
radiusInput.addEventListener("input", draw);
window.addEventListener("resize", draw);
setInterval(update, 250);
update();
</script>
</body>
</html>
"""


def decode_packet(packet):
    if len(packet) != PACKET_SIZE:
        raise ValueError("invalid STL-27L packet length")
    start = int.from_bytes(packet[4:6], "little") / 100.0
    end = int.from_bytes(packet[42:44], "little") / 100.0
    step = ((end + 360.0 - start) % 360.0) / 11.0
    points = []
    sectors = [0] * 36
    for i in range(12):
        offset = 6 + 3 * i
        distance = int.from_bytes(packet[offset:offset + 2], "little") / 1000.0
        if distance == 0:
            continue
        angle = (start + i * step) % 360.0
        radians = math.radians(angle)
        points.append((distance * math.cos(radians), distance * math.sin(radians), distance))
        sectors[int(angle // 10)] += 1
    return start, points, sectors


class ScanState:
    def __init__(self):
        self.lock = threading.Lock()
        self.snapshot = {
            "packets": 0,
            "returns": 0,
            "nearest": None,
            "bad_crc": 0,
            "sectors": [0] * 36,
            "points": [],
        }
        self.error = None

    def publish(self, scan, bad_crc):
        distances = [point[2] for point in scan["points"]]
        update = {
            "packets": scan["packets"],
            "returns": len(distances),
            "nearest": min(distances) if distances else None,
            "bad_crc": bad_crc,
            "sectors": scan["sectors"],
            "points": scan["points"],
        }
        with self.lock:
            self.snapshot = update

    def read(self):
        with self.lock:
            if self.error:
                raise RuntimeError(self.error)
            return self.snapshot


def read_scans(device, state):
    fd = None
    original = None
    try:
        fd = os.open(device, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
        original = termios.tcgetattr(fd)
        tty.setraw(fd)
        settings = termios.tcgetattr(fd)
        settings[2] |= termios.CLOCAL | termios.CREAD
        settings[4] = settings[5] = termios.B921600
        termios.tcsetattr(fd, termios.TCSANOW, settings)

        buffer = bytearray()
        bad_crc = 0
        scan = {"packets": 0, "points": [], "sectors": [0] * 36}
        last_start = None
        while True:
            ready, _, _ = select.select([fd], [], [], 0.2)
            if not ready:
                continue
            data = os.read(fd, 4096)
            if not data:
                raise OSError("serial device disconnected")
            buffer.extend(data)
            valid, bad = packets(buffer)
            bad_crc += bad
            for packet in valid:
                start, points, sectors = decode_packet(packet)
                if last_start is not None and last_start > 300.0 and start < 60.0:
                    state.publish(scan, bad_crc)
                    scan = {"packets": 0, "points": [], "sectors": [0] * 36}
                last_start = start
                scan["packets"] += 1
                scan["points"].extend(points)
                scan["sectors"] = [old + new for old, new in zip(scan["sectors"], sectors)]
    except (OSError, termios.error, ValueError) as exc:
        with state.lock:
            state.error = str(exc)
    finally:
        if fd is not None:
            try:
                if original is not None:
                    termios.tcsetattr(fd, termios.TCSANOW, original)
            except (OSError, termios.error) as exc:
                with state.lock:
                    state.error = f"Could not restore serial settings: {exc}"
            finally:
                os.close(fd)


class Handler(BaseHTTPRequestHandler):
    state = None

    def do_GET(self):
        if self.path == "/":
            body = PAGE.encode()
            content_type = "text/html; charset=utf-8"
        elif self.path == "/scan":
            try:
                body = json.dumps(self.state.read(), allow_nan=False).encode()
            except RuntimeError as exc:
                body = json.dumps({"error": str(exc)}).encode()
                self.send_response(503)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            content_type = "application/json"
        else:
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header("Content-Type", content_type)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, fmt, *args):
        return


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", default="/dev/ttyUSB0", help="STL-27L serial device")
    parser.add_argument("--bind", default="0.0.0.0", help="HTTP bind address; use a trusted network")
    parser.add_argument("--port", type=int, default=8765, help="HTTP port for the browser viewer")
    args = parser.parse_args()
    if not 0 < args.port < 65536:
        parser.error("--port must be between 1 and 65535")

    state = ScanState()
    Handler.state = state
    thread = threading.Thread(target=read_scans, args=(args.device, state), daemon=True)
    thread.start()
    try:
        server = ThreadingHTTPServer((args.bind, args.port), Handler)
    except OSError as exc:
        print(f"Could not start lidar viewer HTTP server: {exc}", file=sys.stderr)
        return 1
    print(f"Raw scan viewer: http://<PI_IP>:{args.port}/", flush=True)
    print(f"Reading raw lidar from {args.device} at 921600 baud. Press Ctrl-C to stop.", flush=True)
    print("Stop pi_setup.py first so it releases the lidar serial port.", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nStopping raw scan viewer.", flush=True)
    finally:
        server.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
