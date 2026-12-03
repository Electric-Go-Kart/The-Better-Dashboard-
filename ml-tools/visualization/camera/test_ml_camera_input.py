import contextlib
import importlib.util
import io
import json
import os
import socket
import sys
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

TOOLS_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(TOOLS_ROOT / "process" / "emergency_braking_following"))
sys.path.insert(0, str(TOOLS_ROOT / "process" / "lane_assist"))
sys.path.insert(0, str(TOOLS_ROOT / "visualization" / "debug_stream"))

import ml_camera_harness as harness
import camera_models as ml
import debug_stream
import frame_sources
import eb_vision_node
import seg_lane_node


class CameraFramesTest(unittest.TestCase):
    def test_udp_latest_frame_drops_queued_packets(self):
        last = np.full((2, 3, 3), 255, dtype=np.uint8)
        sock = mock.Mock()
        sock.recv.side_effect = [b"old", b"new", BlockingIOError()]
        with mock.patch.object(frame_sources.socket, "socket", return_value=sock), \
             mock.patch.object(frame_sources.cv2, "imdecode", return_value=last) as decode:
            source = frame_sources.frames_udp(5600, latest=True)
            self.assertIs(next(source)[1], last)
            source.close()
        self.assertEqual(decode.call_args.args[0].tobytes(), b"new")
        sock.close.assert_called_once()

    def test_reads_and_releases_camera(self):
        frame = np.zeros((2, 3, 3), dtype=np.uint8)
        capture = mock.Mock()
        capture.isOpened.return_value = True
        capture.read.return_value = (True, frame)
        with mock.patch.object(frame_sources.cv2, "VideoCapture", return_value=capture) as open_camera:
            source = frame_sources.frames_camera(0)
            name, result = next(source)
            self.assertEqual(name, "camera:0")
            self.assertIs(result, frame)
            source.close()
        open_camera.assert_called_once_with(0)
        capture.release.assert_called_once()

    def test_open_and_read_failures_are_reported_and_release(self):
        for opened in (False, True):
            with self.subTest(opened=opened):
                capture = mock.Mock()
                capture.isOpened.return_value = opened
                capture.read.return_value = (False, None)
                with mock.patch.object(frame_sources.cv2, "VideoCapture", return_value=capture):
                    with self.assertRaisesRegex(RuntimeError, "camera 1"):
                        next(frame_sources.frames_camera(1))
                capture.release.assert_called_once()


class SharedModelTest(unittest.TestCase):
    def test_model_directory_default_and_environment_override(self):
        path = TOOLS_ROOT / "process" / "camera_models.py"
        for override in (None, "/tmp/custom-models"):
            with self.subTest(override=override), mock.patch.dict(os.environ, {}, clear=True):
                if override is not None:
                    os.environ["ML_MODELS_DIR"] = override
                spec = importlib.util.spec_from_file_location("camera_models_test", path)
                module = importlib.util.module_from_spec(spec)
                spec.loader.exec_module(module)
                expected = Path(override) if override else Path(harness.__file__).resolve().parents[5] / "models"
                self.assertEqual(module.MODELS_DIR, expected)

    def test_lidar_yolo_uses_shared_models(self):
        path = TOOLS_ROOT / "visualization" / "lidar" / "lidar_harness.py"
        spec = importlib.util.spec_from_file_location("lidar_harness_test", path)
        lidar = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(lidar)
        args = mock.Mock(yolo_pth=None, yolo_conf=0.3, yolo_param="model.param",
                         yolo_bin="model.bin", yolo_backend="ncnn", cam_port=5600, box_max_age=1)
        with mock.patch.object(ml, "YoloNcnn") as model, \
             mock.patch.object(lidar.socket, "socket"), \
             mock.patch.object(lidar.threading, "Thread"):
            boxes = lidar.YoloBoxes(args, mock.sentinel.camera)
        self.assertIs(boxes.ml, ml)
        self.assertIs(boxes.net, model.return_value)


class SegmentationProfileTest(unittest.TestCase):
    def test_profile_preserves_masks_and_measures_all_stages(self):
        frame = np.zeros((2, 3, 3), dtype=np.uint8)
        output = np.array([[[0, 3], [4, 0]], [[2, 0], [1, 5]]], dtype=np.float32)
        extractor = mock.Mock()
        extractor.extract.return_value = (0, output)
        seg = ml.SegNcnn.__new__(ml.SegNcnn)
        seg.net = mock.Mock()
        seg.net.create_extractor.return_value = extractor
        extractor.input.return_value = 0
        seg.w, seg.h = 3, 2
        seg.letterbox = False
        seg.in_name, seg.out_da, seg.out_ll = "in0", "out0", "out1"
        with mock.patch.object(ml, "ncnn_mat", return_value=mock.sentinel.input):
            expected = seg.infer(frame)
            timings = {}
            actual = seg.infer(frame, timings)
        for before, after in zip(expected, actual):
            np.testing.assert_array_equal(before, after)
        self.assertEqual(set(timings), {"seg_preprocess", "seg_ncnn_extract", "seg_postprocess"})
        self.assertTrue(all(value >= 0 for value in timings.values()))
        self.assertEqual(extractor.extract.call_count, 4)

    def test_extract_failure_is_reported(self):
        seg = ml.SegNcnn.__new__(ml.SegNcnn)
        seg.net = mock.Mock()
        seg.net.create_extractor.return_value.input.return_value = 0
        seg.net.create_extractor.return_value.extract.return_value = (-1, None)
        seg.w, seg.h = 3, 2
        seg.letterbox = False
        seg.in_name, seg.out_da, seg.out_ll = "in0", "out0", "out1"
        with mock.patch.object(ml, "ncnn_mat"):
            with self.assertRaisesRegex(RuntimeError, "out0"):
                seg.infer(np.zeros((2, 3, 3), dtype=np.uint8), {})

    def test_letterbox_removes_padding_from_masks(self):
        frame = np.zeros((360, 640, 3), dtype=np.uint8)
        output = np.zeros((2, 384, 640), dtype=np.float32)
        output[1, 12:372, 320:] = 1
        extractor = mock.Mock()
        extractor.input.return_value = 0
        extractor.extract.return_value = (0, output)
        seg = ml.SegNcnn.__new__(ml.SegNcnn)
        seg.net = mock.Mock()
        seg.net.create_extractor.return_value = extractor
        seg.w, seg.h, seg.letterbox = 640, 384, True
        seg.in_name, seg.out_da, seg.out_ll = "in0", "out0", "out1"
        with mock.patch.object(ml, "ncnn_mat") as convert:
            da, ll = seg.infer(frame)
        padded = convert.call_args.args[0]
        self.assertEqual(padded.shape, (384, 640, 3))
        self.assertTrue((padded[:12] == 114).all())
        self.assertTrue((da[:, :320] == 0).all())
        self.assertTrue((da[:, 320:] == 1).all())
        np.testing.assert_array_equal(da, ll)

    def test_reports_measured_frames_after_warmup(self):
        frame = np.zeros((2, 3, 3), dtype=np.uint8)
        seg = mock.Mock()

        def infer(image, timings):
            timings.update(seg_preprocess=0.001, seg_ncnn_extract=0.002, seg_postprocess=0.003)
            return (np.zeros(image.shape[:2], dtype=np.uint8),) * 2

        seg.infer.side_effect = infer

        def frames(_):
            yield "camera", frame
            yield "camera", frame

        args = ["harness", "--backend", "ncnn", "--camera", "0", "--no-yolo", "--no-display",
                "--seg-param", "a.param", "--seg-bin", "a.bin", "--profile-seg",
                "--profile-warmup", "1", "--max-frames", "2"]
        output = io.StringIO()
        with contextlib.redirect_stdout(output), mock.patch.object(sys, "argv", args), \
             mock.patch.object(frame_sources, "frames_camera", side_effect=frames), \
             mock.patch.object(ml, "SegNcnn", return_value=seg):
            harness.main()
        text = output.getvalue()
        self.assertIn("Profile: last 1 frames", text)
        for name in ("input_wait", "seg_preprocess", "seg_ncnn_extract", "seg_postprocess",
                     "render_output", "frame_total"):
            self.assertIn(name, text)


class YoloProfileTest(unittest.TestCase):
    def test_profile_preserves_detections_and_checks_output_status(self):
        frame = np.zeros((8, 8, 3), dtype=np.uint8)
        extractor = mock.Mock()
        extractor.input.return_value = 0
        extractor.extract.return_value = (0, np.zeros((16, 2, 2), dtype=np.float32))
        yolo = ml.YoloNcnn.__new__(ml.YoloNcnn)
        yolo.net = mock.Mock()
        yolo.net.create_extractor.return_value = extractor
        yolo.cfg = {"width": 8, "height": 8, "classes": 1, "anchor_num": 3}
        yolo.in_name, yolo.out_names, yolo.conf = "in0", ["out0", "out1"], 0.3
        with mock.patch.object(ml, "ncnn_mat"), \
             mock.patch.object(ml, "decode_yolo", return_value=[(0.9, 0, 1, 2, 3, 4)]):
            expected = yolo.infer(frame)
            timings = {}
            self.assertEqual(yolo.infer(frame, timings), expected)
            self.assertEqual(set(timings), {"yolo_preprocess", "yolo_ncnn_extract", "yolo_postprocess"})
            self.assertTrue(all(value >= 0 for value in timings.values()))
            extractor.extract.return_value = (-1, None)
            with self.assertRaisesRegex(RuntimeError, "out0"):
                yolo.infer(frame, {})


class InputRoutingTest(unittest.TestCase):
    def run_node(self, module, args, camera):
        frame = np.zeros((360, 640, 3), dtype=np.uint8)

        def frames(_):
            yield "test", frame

        seg = mock.Mock()
        seg.infer.return_value = (np.zeros((360, 640), dtype=np.uint8),) * 2
        yolo = mock.Mock()
        yolo.infer.return_value = []
        with contextlib.redirect_stdout(io.StringIO()), \
             mock.patch.object(sys, "argv", [module.__file__, *args]), \
             mock.patch.object(frame_sources, "frames_camera", side_effect=frames) as camera_source, \
             mock.patch.object(frame_sources, "frames_udp", side_effect=frames) as udp_source, \
             mock.patch.object(ml, "SegNcnn", return_value=seg), \
             mock.patch.object(ml, "YoloNcnn", return_value=yolo):
            module.main()
        if camera:
            camera_source.assert_called_once_with(0)
            udp_source.assert_not_called()
        else:
            camera_source.assert_not_called()
            udp_source.assert_called_once()

    def test_camera_and_udp_selection_for_each_entrypoint(self):
        cases = (
            (harness, ["--backend", "ncnn", "--no-display", "--max-frames", "1"]),
            (seg_lane_node, ["--backend", "ncnn", "--no-display", "--max-frames", "1",
                             "--odom-port", "0", "--state-udp", ""]),
            (eb_vision_node, ["--backend", "ncnn"]),
        )
        for module, args in cases:
            for camera in (False, True):
                with self.subTest(module=module.__name__, camera=camera):
                    self.run_node(module, args + (["--camera", "0"] if camera else []), camera)


class OptionalDebugTest(unittest.TestCase):
    def test_nodes_publish_when_debug_is_unavailable(self):
        frame = np.zeros((360, 640, 3), dtype=np.uint8)
        seg = mock.Mock()
        seg.infer.return_value = (np.zeros((360, 640), dtype=np.uint8),) * 2
        yolo = mock.Mock()
        yolo.infer.return_value = [(0.8, 0, 10, 20, 30, 40)]

        def frames(_):
            yield "camera", frame

        cases = (
            (seg_lane_node, ["--backend", "ncnn", "--camera", "0", "--no-display",
                             "--max-frames", "1", "--odom-port", "0"], "valid"),
            (eb_vision_node, ["--backend", "ncnn", "--camera", "0"], "boxes"),
        )
        for module, args, expected_key in cases:
            for failure in ("file", "missing", "socket"):
                with self.subTest(module=module.__name__, failure=failure), contextlib.ExitStack() as stack:
                    error = io.StringIO()
                    stack.enter_context(contextlib.redirect_stdout(io.StringIO()))
                    stack.enter_context(contextlib.redirect_stderr(error))
                    stack.enter_context(mock.patch.object(sys, "argv", [module.__file__, *args]))
                    stack.enter_context(mock.patch.object(frame_sources, "frames_camera", side_effect=frames))
                    stack.enter_context(mock.patch.object(ml, "SegNcnn", return_value=seg))
                    stack.enter_context(mock.patch.object(ml, "YoloNcnn", return_value=yolo))
                    sock = stack.enter_context(mock.patch.object(socket, "socket")).return_value
                    if failure == "file":
                        stack.enter_context(mock.patch("optional_debug.Path.is_file", return_value=False))
                    elif failure == "missing":
                        stack.enter_context(mock.patch.dict(sys.modules, {"debug_stream": None}))
                    else:
                        stack.enter_context(mock.patch.object(debug_stream, "DebugPublisher",
                                                              side_effect=OSError("debug socket failed")))
                    module.main()
                    payload = json.loads(sock.sendto.call_args.args[0])
                    self.assertIn(expected_key, payload)
                    self.assertIn("ML debug disabled", error.getvalue())


if __name__ == "__main__":
    unittest.main()
