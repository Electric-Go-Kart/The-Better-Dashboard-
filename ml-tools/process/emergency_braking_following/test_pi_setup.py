import contextlib
import io
import json
from pathlib import Path
import socket
import subprocess
import sys
import time
import unittest
from unittest import mock

import pi_setup


class PacketChecksTest(unittest.TestCase):
    def test_packets(self):
        examples = {
            "camera-lane": b"\xff\xd8jpeg\xff\xd9",
            "camera-yolo": b"\xff\xd8jpeg\xff\xd9",
            "lidar": b"\x01\x00\x02\x00",
            "lane": b'{"valid":false}',
            "yolo": b'{"w":640,"boxes":[]}',
            "ego": b'{"session":"test","seq":1,"speed":0,"yaw_rate":0}',
            "odometry": b'{"t":1,"vl":0,"vr":0}',
        }
        for kind, packet in examples.items():
            with self.subTest(kind=kind):
                self.assertTrue(pi_setup.valid_packet(kind, packet))
                self.assertFalse(pi_setup.valid_packet(kind, b"bad"))
        self.assertFalse(pi_setup.valid_packet("ego", b'{"session":"x","seq":1,"speed":NaN,"yaw_rate":0}'))

    def test_monitor_forwards_and_marks_stale_and_recovery(self):
        monitor = pi_setup.StreamMonitor(False, 0.01, streams=[("lane", 0)])
        receiver = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            receiver.bind(("127.0.0.1", monitor.destinations["lane"]))
            receiver.settimeout(1)
            source = next(iter(monitor.sockets))
            packet = json.dumps({"valid": False}).encode()
            sender.sendto(packet, ("127.0.0.1", source.getsockname()[1]))
            with contextlib.redirect_stdout(io.StringIO()):
                monitor.receive(1)
                self.assertEqual(receiver.recv(65535), packet)
                self.assertEqual(monitor.states["lane"], "receiving")
                time.sleep(0.02)
                monitor.receive(0)
                self.assertEqual(monitor.states["lane"], "stale")
                sender.sendto(packet, ("127.0.0.1", source.getsockname()[1]))
                monitor.receive(1)
                self.assertEqual(monitor.states["lane"], "receiving")
        finally:
            sender.close()
            receiver.close()
            monitor.close()


class LauncherTest(unittest.TestCase):
    def args(self, mode):
        return pi_setup.parser().parse_args([
            mode, "--dashboard-host", "192.0.2.1", "--seg-param", "s.param",
            "--seg-bin", "s.bin", "--yolo-repo", "yolo", "--yolo-param", "y.param",
            "--yolo-bin", "y.bin",
        ])

    def test_modes_wire_monitored_streams(self):
        ports = {"camera-lane": 30001, "camera-yolo": 30002, "lane": 30003,
                 "yolo": 30004, "lidar": 30005, "ego": 30006, "odometry": 30007}
        bench = dict(pi_setup.commands(self.args("bench"), ports))
        simulation = dict(pi_setup.commands(self.args("simulation"), ports))
        self.assertEqual(set(bench), {"lane", "yolo", "planner", "sensor bridge"})
        self.assertEqual(set(simulation), {"lane", "yolo", "planner"})
        self.assertEqual(bench["lane"][bench["lane"].index("--odom-port") + 1], "0")
        self.assertEqual(simulation["lane"][simulation["lane"].index("--odom-port") + 1], "30007")
        for option, port in (("--ego-port", "30006"), ("--lidar-port", "30005"),
                             ("--lane-port", "30003"), ("--boxes-port", "30004")):
            self.assertEqual(bench["planner"][bench["planner"].index(option) + 1], port)
        self.assertEqual(bench["sensor bridge"][bench["sensor bridge"].index("--dashboard-host") + 1],
                         "192.0.2.1")
        self.assertEqual(bench["planner"][bench["planner"].index("--dashboard-detection-port") + 1], "5602")
        self.assertEqual(simulation["planner"][simulation["planner"].index("--dashboard-detection-port") + 1], "0")

    def test_commands_resolve_pipeline_scripts(self):
        commands = dict(pi_setup.commands(self.args("bench"), {
            "camera-lane": 30001, "camera-yolo": 30002, "lane": 30003,
            "yolo": 30004, "lidar": 30005, "ego": 30006, "odometry": 30007,
        }))
        for name, command in commands.items():
            with self.subTest(name=name):
                self.assertTrue(Path(command[2]).is_file())

    def test_bench_lane_uses_real_camera_configuration(self):
        ports = {"camera-lane": 30001, "camera-yolo": 30002, "lane": 30003,
                 "yolo": 30004, "lidar": 30005, "ego": 30006, "odometry": 30007}
        with (mock.patch.object(pi_setup.camera_config, "OUTPUT_WIDTH", 800),
              mock.patch.object(pi_setup.camera_config, "OUTPUT_HEIGHT", 450),
              mock.patch.object(pi_setup.camera_config, "HORIZONTAL_FOV_DEG", 75.0)):
            lane = dict(pi_setup.commands(self.args("bench"), ports))["lane"]
            simulated_lane = dict(pi_setup.commands(self.args("simulation"), ports))["lane"]
        for option, value in (("--cam-width", "800"), ("--cam-height", "450"), ("--cam-fov", "75.0")):
            self.assertEqual(lane[lane.index(option) + 1], value)
        self.assertEqual(simulated_lane[simulated_lane.index("--cam-width") + 1], "640")
        self.assertEqual(simulated_lane[simulated_lane.index("--cam-fov") + 1], "70.4")

    def test_stop_processes_terminates_running_children(self):
        process = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(30)"])
        try:
            pi_setup.stop_processes([("test", process)])
            self.assertIsNotNone(process.poll())
        finally:
            if process.poll() is None:
                process.kill()
                process.wait()

    def test_missing_model_fails_before_starting_processes(self):
        with mock.patch.object(pi_setup.subprocess, "Popen") as popen:
            with self.assertRaisesRegex(ValueError, "seg-param file not found"):
                pi_setup.run(self.args("bench"))
            popen.assert_not_called()

    def test_sensor_port_override_is_rejected(self):
        args = self.args("bench")
        args.sensor_arg = ["--planner-host=192.0.2.5"]
        with self.assertRaisesRegex(ValueError, "unsupported sensor argument"):
            pi_setup.run(args)

    def test_child_start_failure_stops_started_children(self):
        args = self.args("bench")
        child = mock.Mock()
        child.poll.return_value = None
        monitor = mock.Mock()
        monitor.states = {}
        monitor.destinations = {"camera-lane": 1, "camera-yolo": 2, "lane": 3,
                                "yolo": 4, "lidar": 5, "ego": 6}
        with (mock.patch("pathlib.Path.is_file", return_value=True),
              mock.patch.object(pi_setup, "StreamMonitor", return_value=monitor),
              mock.patch.object(pi_setup.subprocess, "Popen", side_effect=[child, OSError("failed")]),
              contextlib.redirect_stdout(io.StringIO())):
            with self.assertRaisesRegex(OSError, "failed"):
                pi_setup.run(args)
        child.terminate.assert_called_once()
        child.wait.assert_called_once()
        monitor.close.assert_called_once()


if __name__ == "__main__":
    unittest.main()
