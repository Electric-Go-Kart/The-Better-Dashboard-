import importlib.util
import json
import math
import socket
import struct
import sys
import tempfile
import time
import types
import unittest
from pathlib import Path
from unittest import mock

import numpy as np


spec = importlib.util.spec_from_file_location("fusion_ml", Path(__file__).with_name("fusion-ml.py"))
fusion = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fusion)


def packet(start, end, distance=1000):
    p = bytearray(b"\x54\x2c")
    p.extend(struct.pack("<HH", 3600, start))
    for _ in range(12):
        p.extend(struct.pack("<HB", distance, 100))
    p.extend(struct.pack("<HH", end, 0))
    p.append(fusion.crc8(p))
    return bytes(p)


class FusionTests(unittest.TestCase):
    def test_fragmented_lidar_packets_and_crc_resync(self):
        decoder = fusion.LidarDecoder()
        bad = bytearray(packet(0, 100))
        bad[-1] ^= 1
        data = bytes(bad) + packet(0, 100) + packet(9000, 9100) + packet(18000, 18100)
        data += packet(35000, 35100) + packet(0, 100)
        scans = []
        for i in range(0, len(data), 13):
            scans.extend(decoder.feed(data[i:i + 13]))
        self.assertEqual(len(scans), 1)
        self.assertEqual(decoder.bad_crc, 1)
        self.assertTrue(np.all(scans[0][:, 0] >= -1e-6))
        np.testing.assert_allclose(scans[0][0], [1, 0], atol=1e-5)
        self.assertTrue(any(y < 0 for x, y in scans[0]))

    def test_wheel_speed_conversion_and_staleness(self):
        args = fusion.parser().parse_args([])
        raw = round(60 * 7 * (30 / 9) / (2 * math.pi * 0.12065))
        motion = fusion.wheel_motion({1: (1.0, raw), 2: (1.0, raw)}, 1.1, args)
        self.assertAlmostEqual(motion[0], 1.0, places=2)
        self.assertEqual(motion[1], 0)
        self.assertIsNone(fusion.wheel_motion({1: (1.0, raw)}, 1.1, args))
        self.assertIsNone(fusion.wheel_motion({1: (1.0, raw), 2: (1.0, raw)}, 1.6, args))
        turning = fusion.wheel_motion({1: (1.0, raw), 2: (1.0, 0)}, 1.1, args)
        self.assertGreater(turning[1], 0)

    def test_boxes_and_defaults(self):
        args = fusion.parser().parse_args([])
        self.assertEqual((args.width, args.height, args.lidar_baud), (640, 360, 921600))
        self.assertEqual(args.yolo_out, "794,796")
        self.assertIsNone(args.dashboard_host)
        boxes = fusion.make_boxes([(0.8, 0, 10, 20, 30, 40), (0.9, 79, 0, 0, 5, 5)], 640, 360)
        self.assertEqual(boxes["boxes"], [{"cls": "person", "conf": 0.8, "u0": 10.0, "u1": 40.0,
                                          "v0": 20.0, "v1": 60.0}])

    def test_dashboard_demo_requires_stationary_mode_and_dashboard(self):
        for args in (["--dashboard-demo"],
                     ["--dashboard-demo", "--dashboard-host", "127.0.0.1", "--can", "can0"]):
            with self.subTest(args=args), mock.patch.object(sys, "argv", ["fusion-ml.py", *args]), \
                    mock.patch("sys.stderr"), self.assertRaises(SystemExit):
                fusion.main()

    def test_model_paths_are_relative_to_ml_tools_not_working_directory(self):
        args = fusion.parser().parse_args([])
        models = Path(fusion.__file__).resolve().parents[2] / "models"
        self.assertEqual(Path(args.yolo_param), models / "yolo_opt" / "yolo-fastestv2-opt.param")
        self.assertEqual(Path(args.yolo_bin), models / "yolo_opt" / "yolo-fastestv2-opt.bin")
        self.assertEqual(Path(args.yolo_data), models / "yolo_opt" / "coco.data")
        self.assertTrue(Path(args.yolo_data).is_file())
        self.assertEqual(Path(args.seg_param), models / "twinlite_opt" / "out" / "nano_384x640.ncnn.param")
        self.assertEqual(Path(args.seg_bin), models / "twinlite_opt" / "out" / "nano_384x640.ncnn.bin")
        override = fusion.parser().parse_args(["--yolo-data", "custom.data"])
        self.assertEqual(override.yolo_data, "custom.data")

    def test_stationary_pipeline_writes_log_and_dashboard_packets(self):
        class Camera:
            def isOpened(self):
                return True

            def set(self, *args):
                return True

            def read(self):
                time.sleep(0.01)
                return True, np.zeros((360, 640, 3), dtype=np.uint8)

            def release(self):
                pass

        class Serial:
            def __init__(self, *args, **kwargs):
                pass

            def read(self, size):
                time.sleep(0.01)
                return packet(0, 100) + packet(35000, 35100) + packet(0, 100)

            def close(self):
                pass

        class Seg:
            def __init__(self, args):
                pass

            def infer(self, frame, timings=None):
                time.sleep(0.05)
                if timings is not None:
                    timings.update(seg_preprocess=0.001, seg_ncnn_extract=0.048, seg_postprocess=0.001)
                return np.zeros((360, 640), dtype=np.uint8), np.zeros((360, 640), dtype=np.uint8)

        class Yolo:
            def __init__(self, args):
                pass

            def infer(self, frame, timings=None):
                if timings is not None:
                    timings.update(yolo_preprocess=0.0001, yolo_ncnn_extract=0.0001, yolo_postprocess=0.0001)
                return [(0.8, 0, 300, 100, 40, 100)]

        class Estimator:
            def __init__(self, ground, args):
                self.width = 3.0
                self.updates = 0

            def update(self, da, ll, now, pose=None):
                self.updates += 1
                return {"valid": self.updates != 5, "offset": 0.0, "heading": 0.0, "curv": 0.0, "conf": 1.0}

        class Debug:
            def __init__(self):
                self.packets = []
                self.closed = False

            def ready(self):
                return True

            def send(self, data):
                self.packets.append(data)

            def close(self):
                self.closed = True

        with tempfile.TemporaryDirectory() as directory, socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as lidar_sock, \
                socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as objects_sock, \
                socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as latency_sock, \
                socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as planner_sock:
            lidar_sock.bind(("127.0.0.1", 0))
            objects_sock.bind(("127.0.0.1", 0))
            latency_sock.bind(("127.0.0.1", 0))
            planner_sock.bind(("127.0.0.1", 0))
            lidar_sock.settimeout(1)
            objects_sock.settimeout(1)
            latency_sock.settimeout(1)
            planner_sock.settimeout(1)
            image_debug, boxes_debug = Debug(), Debug()
            argv = ["fusion-ml.py", "--max-frames", "5", "--run-dir", directory,
                    "--dashboard-host", "127.0.0.1", "--dashboard-demo",
                    "--planner-port", str(planner_sock.getsockname()[1]), "--lidar-port", str(lidar_sock.getsockname()[1]),
                    "--detection-port", str(objects_sock.getsockname()[1]),
                    "--latency-port", str(latency_sock.getsockname()[1])]
            with mock.patch.object(sys, "argv", argv), \
                    mock.patch.dict(sys.modules, {"serial": types.SimpleNamespace(Serial=Serial)}), \
                    mock.patch.object(fusion.cv2, "VideoCapture", return_value=Camera()), \
                    mock.patch.object(fusion.ml, "SegNcnn", Seg), \
                    mock.patch.object(fusion.ml, "YoloNcnn", Yolo), \
                    mock.patch.object(fusion.lane_node, "LaneEstimator", Estimator), \
                    mock.patch.object(fusion, "start_debug_publisher", side_effect=[image_debug, boxes_debug]):
                fusion.main()
            logs = list(Path(directory).glob("*/fusion.jsonl"))
            self.assertEqual(len(logs), 1)
            records = [json.loads(line) for line in logs[0].read_text().splitlines()]
            self.assertEqual(len(records), 5)
            self.assertEqual(records[0]["motion"]["source"], "stationary-assumed")
            self.assertTrue(records[0]["lane"]["valid"])
            self.assertEqual(records[0]["boxes"]["boxes"][0]["cls"], "person")
            self.assertTrue(any(obj["class"] == "person" and obj["src"] == "fused"
                                for record in records for obj in record["objects"]))
            self.assertEqual(len(lidar_sock.recv(65535)) % 4, 0)
            detection = json.loads(objects_sock.recv(65535))
            latency = json.loads(latency_sock.recv(65535))
            self.assertIn("objects", detection)
            self.assertEqual(detection["latency_id"], {"session": latency["session"], "seq": latency["seq"]})
            stages = {s["name"]: s for s in latency["stages"]}
            self.assertIn("Segmentation", stages)
            self.assertIn("YOLO", stages)
            self.assertIn("Fusion", stages)
            self.assertEqual(stages["Segmentation"]["details_ms"]["ncnn_extract"], 48)
            self.assertAlmostEqual(stages["YOLO"]["details_ms"]["preprocess"], 0.1)
            self.assertEqual(stages["Segmentation"]["end_ms"], stages["YOLO"]["start_ms"])
            self.assertTrue(all(0 <= s["start_ms"] <= s["end_ms"] <= latency["producer_ms"]
                                for s in stages.values()))
            planner_packets = [json.loads(planner_sock.recv(65535)) for _ in range(5)]
            self.assertTrue(any("steer" in p and "throttle" in p and "brake" in p for p in planner_packets))
            self.assertIsNone(planner_packets[-1]["lane"])
            self.assertNotIn("steer", planner_packets[-1])
            self.assertEqual(planner_packets[-1]["v_target"], 0)
            self.assertEqual(planner_packets[-1]["throttle"], 0)
            self.assertGreater(planner_packets[-1]["brake"], 0)
            self.assertEqual(len(image_debug.packets), 5)
            self.assertTrue(image_debug.packets[0].startswith(b"I\xff\xd8"))
            self.assertEqual(json.loads(boxes_debug.packets[0][1:])["boxes"][0]["cls"], "person")
            self.assertTrue(image_debug.closed and boxes_debug.closed)

        with tempfile.TemporaryDirectory() as directory, socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as objects_sock:
            objects_sock.bind(("127.0.0.1", 0))
            objects_sock.settimeout(1)
            argv = ["fusion-ml.py", "--max-frames", "2", "--run-dir", directory,
                    "--dashboard-host", "127.0.0.1", "--detection-port", str(objects_sock.getsockname()[1])]
            with mock.patch.object(sys, "argv", argv), \
                    mock.patch.dict(sys.modules, {"serial": types.SimpleNamespace(Serial=Serial)}), \
                    mock.patch.object(fusion.cv2, "VideoCapture", return_value=Camera()), \
                    mock.patch.object(fusion.ml, "SegNcnn", Seg), \
                    mock.patch.object(fusion.ml, "YoloNcnn", Yolo), \
                    mock.patch.object(fusion.lane_node, "LaneEstimator", Estimator), \
                    mock.patch.object(fusion, "start_latency_publisher", return_value=None):
                fusion.main()
            detection = json.loads(objects_sock.recv(65535))
            self.assertIn("objects", detection)
            self.assertNotIn("latency_id", detection)
            records = list(Path(directory).glob("*/fusion.jsonl"))[0].read_text().splitlines()
            self.assertEqual(len(records), 2)

    def test_optional_latency_publisher_failure_is_nonfatal(self):
        from optional_debug import start_latency_publisher
        with mock.patch("optional_debug.Path.is_file", return_value=False), \
                mock.patch("sys.stderr") as stderr:
            self.assertIsNone(start_latency_publisher("127.0.0.1", 5630))
            self.assertIn("Latency telemetry disabled", "".join(call.args[0] for call in stderr.write.call_args_list))


if __name__ == "__main__":
    unittest.main()
