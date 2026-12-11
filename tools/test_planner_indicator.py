#!/usr/bin/env python3
"""Send simulated planner controls to exercise the dashboard indicator; no actuators are controlled."""

import argparse
import json
import socket
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", required=True, help="dashboard IP address")
    parser.add_argument("--port", type=int, default=5609)
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("port must be between 1 and 65535")

    packet = {
        "state": "SIMULATED", "v": 0, "v_target": 0, "nudge": 0,
        "a_req": None, "gap": None, "pts": [], "kart": [1.1, 0.7, 1.2, 0.3],
        "lane": {"valid": True, "offset": 0, "heading": 0, "curv": 0, "width": 3},
    }
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        for mode, level in [("cruise", 0)] + [
                (mode, level) for mode in ("throttle", "brake")
                for level in (0.25, 0.5, 0.75, 1.0)]:
            print(f"{mode}: {level:.0%}; sweeping steering left to right", flush=True)
            for step in range(201):
                packet.update(steer=-1 + step / 100,
                              throttle=level if mode == "throttle" else 0,
                              brake=level if mode == "brake" else 0)
                sock.sendto(json.dumps(packet, allow_nan=False).encode(), (args.host, args.port))
                time.sleep(0.01)
    print("Finished; the dashboard should show PLANNER OFFLINE after the feed expires.")


if __name__ == "__main__":
    main()
