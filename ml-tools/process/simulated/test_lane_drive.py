import contextlib
import importlib.util
import io
from pathlib import Path
import sys
import tempfile
import unittest
from unittest import mock

import tune_lane


with mock.patch.dict(sys.modules, {"carla": mock.MagicMock(), "carla_vesc_bridge": mock.MagicMock()}):
    spec = importlib.util.spec_from_file_location("lane_drive", Path(__file__).with_name("lane_drive.py"))
    lane_drive = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(lane_drive)


class LaneDriveOptionsTest(unittest.TestCase):
    def test_removed_controllers_are_rejected(self):
        for name in ("stanley", "pid", "mpc"):
            with (self.subTest(controller=name),
                  mock.patch.object(sys, "argv", ["lane_drive.py", "--controller", name]),
                  contextlib.redirect_stderr(io.StringIO())):
                with self.assertRaises(SystemExit) as exc:
                    lane_drive.main()
                self.assertEqual(exc.exception.code, 2)

    def test_pure_pursuit_reaches_carla_connection(self):
        with (tempfile.TemporaryDirectory() as output,
              mock.patch.object(sys, "argv", ["lane_drive.py", "--controller", "pure-pursuit", "--out", output]),
              mock.patch.object(lane_drive.carla, "Client", side_effect=RuntimeError("connection attempted"))):
            with self.assertRaisesRegex(RuntimeError, "connection attempted"):
                lane_drive.main()

    def test_tuner_defaults_to_pure_pursuit(self):
        process = mock.Mock()
        process.poll.return_value = 0
        process.stderr.read.return_value = ""
        metrics = {"rms": 0.1, "max": 0.2, "departures": 0.0, "stopped": 0.0}
        with (tempfile.TemporaryDirectory() as output,
              mock.patch.object(sys, "argv", ["tune_lane.py", "--trials", "1", "--pause", "0", "--out", output]),
              mock.patch.object(tune_lane.subprocess, "Popen", return_value=process) as popen,
              mock.patch.object(Path, "open", return_value=io.StringIO()),
              mock.patch.object(tune_lane, "score", return_value=(0.1, metrics)),
              contextlib.redirect_stdout(io.StringIO())):
            tune_lane.main()
        popen.assert_called_once()
        command = popen.call_args.args[0]
        self.assertEqual(command[command.index("--controller") + 1], "pure-pursuit")


if __name__ == "__main__":
    unittest.main()
