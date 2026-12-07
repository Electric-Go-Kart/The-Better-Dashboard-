import argparse
import socket
import subprocess
import sys
import unittest
from unittest import mock

import desktop_setup


class DesktopSetupTests(unittest.TestCase):
    def test_dashboard_uses_simulation_settings_override(self):
        with mock.patch.object(sys, "argv", ["desktop_setup.py"]), \
                mock.patch.object(desktop_setup, "check_prerequisites"), \
                mock.patch.object(desktop_setup, "run", return_value=0) as run:
            self.assertEqual(desktop_setup.main(), 0)
        env = run.call_args.args[1]
        self.assertEqual(env["DASH_CAN_INTERFACE"], "vcan0")
        self.assertEqual(env["DASH_SIMULATION_SETTINGS_UNLOCKED"], "1")

    def test_commands_use_separate_camera_ports_and_model_files(self):
        args = argparse.Namespace(scenario="ped-cross", spawn=6, speed=4, duration=600, out="test-output")
        commands = dict(desktop_setup.commands(args))
        self.assertEqual(list(commands), ["lane", "yolo", "planner", "bridge", "dashboard"])
        self.assertEqual(commands["bridge"][commands["bridge"].index("--cam-port") + 1], "5610")
        self.assertEqual(commands["bridge"][commands["bridge"].index("--odom-port") + 1], "0")
        self.assertIn("--no-detections", commands["bridge"])
        self.assertEqual(commands["planner"][commands["planner"].index("--dashboard-detection-port") + 1], "5602")
        self.assertIn("--seg-letterbox", commands["lane"])
        self.assertEqual(commands["yolo"][commands["yolo"].index("--yolo-out") + 1], "794,796")

    def test_failure_stops_other_processes(self):
        sleeper = [sys.executable, "-c", "import time; time.sleep(30)"]
        failure = [sys.executable, "-c", "raise SystemExit(7)"]
        processes = []
        original_popen = subprocess.Popen

        def start(*args, **kwargs):
            process = original_popen(*args, **kwargs)
            processes.append(process)
            return process

        with mock.patch.object(desktop_setup.subprocess, "Popen", side_effect=start):
            status = desktop_setup.run([("lane", sleeper), ("yolo", failure)], {})
        self.assertEqual(status, 1)
        self.assertTrue(all(process.poll() is not None for process in processes))

    def test_dashboard_close_stops_pipeline(self):
        sleeper = [sys.executable, "-c", "import time; time.sleep(30)"]
        close = [sys.executable, "-c", "pass"]
        processes = []
        original_popen = subprocess.Popen

        def start(*args, **kwargs):
            process = original_popen(*args, **kwargs)
            processes.append(process)
            return process

        with mock.patch.object(desktop_setup.subprocess, "Popen", side_effect=start):
            status = desktop_setup.run([("lane", sleeper), ("dashboard", close)], {})
        self.assertEqual(status, 0)
        self.assertTrue(all(process.poll() is not None for process in processes))

    def test_interruption_stops_started_children(self):
        sleeper = [sys.executable, "-c", "import time; time.sleep(30)"]
        processes = []
        original_popen = subprocess.Popen

        def start(*args, **kwargs):
            process = original_popen(*args, **kwargs)
            processes.append(process)
            return process

        with mock.patch.object(desktop_setup.subprocess, "Popen", side_effect=start), \
                mock.patch.object(desktop_setup, "time") as clock:
            clock.sleep.side_effect = KeyboardInterrupt
            with self.assertRaises(KeyboardInterrupt):
                desktop_setup.run([("lane", sleeper)], {})
        self.assertTrue(all(process.poll() is not None for process in processes))

    def test_in_use_udp_port_is_reported(self):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.bind(("0.0.0.0", 0))
            port = sock.getsockname()[1]
            with mock.patch.object(desktop_setup, "PORTS", (port,)):
                with self.assertRaisesRegex(OSError, f"UDP port {port} is unavailable"):
                    desktop_setup.check_ports()


if __name__ == "__main__":
    unittest.main()
