import contextlib
import io
import json
import subprocess
import sys
import unittest
from pathlib import Path
from unittest import mock

import bench_setup


class BenchSetupTest(unittest.TestCase):
    def test_commands_route_options_and_ego_packet(self):
        args = bench_setup.parser().parse_args([
            "--camera", "2", "--lidar", "/dev/example", "--dashboard-host", "dashboard",
            "--fps", "10", "--mask", "350,10", "--mirrored", "--lidar-yaw", "90",
            "--speed", "1.5", "--cam-fov", "75",
        ])
        commands = dict(bench_setup.commands(args))
        camera, lidar = commands["camera"], commands["lidar"]
        for command in commands.values():
            self.assertTrue(Path(command[2]).is_file())
            self.assertEqual(command[command.index("--dashboard-host") + 1], "dashboard")
        self.assertEqual(camera[camera.index("--camera") + 1], "2")
        self.assertEqual(camera[camera.index("--fps") + 1], "10.0")
        self.assertNotIn("--lidar", camera)
        self.assertEqual(lidar[lidar.index("--lidar") + 1], "/dev/example")
        self.assertEqual(lidar[lidar.index("--mask") + 1], "350,10")
        self.assertIn("--mirrored", lidar)
        self.assertNotIn("--camera", lidar)
        ego = json.loads(bench_setup.ego_packet(args, "session", 7))
        self.assertEqual((ego["session"], ego["seq"], ego["speed"], ego["yaw_rate"]),
                         ("session", 7, 1.5, 0.0))
        self.assertEqual((ego["mode"], ego["control"], ego["cam_fov"]), ("bench", "none", 75))

    def test_failure_stops_other_producer(self):
        camera = mock.Mock()
        camera.poll.return_value = None
        lidar = mock.Mock()
        lidar.poll.return_value = 1
        sock = mock.MagicMock()
        with (mock.patch.object(sys, "argv", ["bench_setup.py"]),
              mock.patch.object(bench_setup.signal, "signal"),
              mock.patch.object(subprocess, "Popen", side_effect=[camera, lidar]),
              mock.patch.object(bench_setup.socket, "socket", return_value=sock),
              contextlib.redirect_stdout(io.StringIO()),
              contextlib.redirect_stderr(io.StringIO()) as errors):
            self.assertEqual(bench_setup.main(), 1)
        self.assertIn("lidar ingest exited with status 1", errors.getvalue())
        camera.terminate.assert_called_once()
        camera.wait.assert_called_once()
        lidar.terminate.assert_not_called()
        lidar.wait.assert_called_once()

    def test_camera_config_feeds_producer_and_ego(self):
        with (mock.patch.object(bench_setup.camera_config, "OUTPUT_WIDTH", 800),
              mock.patch.object(bench_setup.camera_config, "OUTPUT_HEIGHT", 450),
              mock.patch.object(bench_setup.camera_config, "HORIZONTAL_FOV_DEG", 75.0)):
            args = bench_setup.parser().parse_args([])
            camera = dict(bench_setup.commands(args))["camera"]
            ego = json.loads(bench_setup.ego_packet(args, "session", 1))
        self.assertEqual(camera[camera.index("--cam-width") + 1], "800")
        self.assertEqual(camera[camera.index("--cam-height") + 1], "450")
        self.assertEqual(ego["cam_fov"], 75.0)

    def test_publishes_bench_state_and_stops_producers_on_interrupt(self):
        camera, lidar = mock.Mock(), mock.Mock()
        camera.poll.return_value = lidar.poll.return_value = None
        sock = mock.MagicMock()
        sender = sock.__enter__.return_value
        with (mock.patch.object(sys, "argv", ["bench_setup.py", "--speed", "1.5"]),
              mock.patch.object(bench_setup.signal, "signal"),
              mock.patch.object(subprocess, "Popen", side_effect=[camera, lidar]),
              mock.patch.object(bench_setup.socket, "socket", return_value=sock),
              mock.patch.object(bench_setup.time, "sleep", side_effect=KeyboardInterrupt),
              contextlib.redirect_stdout(io.StringIO())):
            self.assertEqual(bench_setup.main(), 0)
        packet, destination = sender.sendto.call_args.args
        self.assertEqual(destination, ("127.0.0.1", 5612))
        self.assertEqual(json.loads(packet)["speed"], 1.5)
        for process in (camera, lidar):
            process.terminate.assert_called_once()
            process.wait.assert_called_once()


if __name__ == "__main__":
    unittest.main()
