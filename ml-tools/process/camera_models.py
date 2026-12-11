"""Shared YOLO-FastestV2 and TwinLiteNet inference backends."""

import importlib.util
import os
import sys
import time
from pathlib import Path

import cv2
import numpy as np

COCO_TO_BEV = {0: "person", 1: "bike", 3: "bike", 2: "vehicle", 5: "vehicle", 7: "vehicle",
               10: "pole/barrier", 11: "pole/barrier", 12: "pole/barrier"}
MODELS_DIR = Path(os.environ.get("ML_MODELS_DIR", Path(__file__).resolve().parents[1] / "models"))


def sigmoid(x):
    return 1 / (1 + np.exp(-x))


def softmax(x, axis):
    e = np.exp(x - x.max(axis=axis, keepdims=True))
    return e / e.sum(axis=axis, keepdims=True)


def read_cfg(path):
    """Minimal reader for the Yolo-FastestV2 *.data file."""
    raw = {}
    for line in open(path):
        if "=" in line and not line.startswith("["):
            k, v = line.strip().split("=", 1)
            raw[k] = v
    na = int(raw["anchor_num"])
    return {"classes": int(raw["classes"]), "width": int(raw["width"]), "height": int(raw["height"]),
            "anchor_num": na,
            "anchors": np.array([float(a) for a in raw["anchors"].split(",")]).reshape(-1, na, 2)}


def decode_yolo(heads, cfg, conf_thr, nms_thr, img_w, img_h):
    """heads: list (stride 16 then 32) of (reg, obj, cls), already activated:
    reg (3*4,H,W) sigmoid, obj (3,H,W) sigmoid, cls (nc,H,W) softmax.
    Same math as handel_preds() in the Yolo-FastestV2 repo. Returns [(score, cls, x, y, w, h)]."""
    size_w, size_h = cfg["width"], cfg["height"]
    na = cfg["anchor_num"]
    boxes = []
    for i, (reg, obj, cls) in enumerate(heads):
        _, h, w = obj.shape
        reg = reg.reshape(na, 4, h, w)
        gy, gx = np.mgrid[0:h, 0:w]
        cls_p = cls.max(0)
        cls_id = cls.argmax(0)
        for a in range(na):
            score = obj[a] * cls_p
            ys, xs = np.where((obj[a] > conf_thr) & (score > conf_thr))
            if len(ys) == 0:
                continue
            r = reg[a][:, ys, xs]
            cx = (r[0] * 2 - 0.5 + gx[ys, xs]) * (size_w / w)
            cy = (r[1] * 2 - 0.5 + gy[ys, xs]) * (size_h / h)
            bw = (r[2] * 2) ** 2 * cfg["anchors"][i][a][0]
            bh = (r[3] * 2) ** 2 * cfg["anchors"][i][a][1]
            for k in range(len(ys)):
                boxes.append((float(score[ys[k], xs[k]]), int(cls_id[ys[k], xs[k]]),
                              cx[k] - bw[k] / 2, cy[k] - bh[k] / 2, bw[k], bh[k]))
    if not boxes:
        return []
    # class offset so NMS only suppresses within a class
    rects = [[float(b[2] + b[1] * 4096), float(b[3]), float(b[4]), float(b[5])] for b in boxes]
    keep = cv2.dnn.NMSBoxes(rects, [b[0] for b in boxes], 0.0, nms_thr)
    sx, sy = img_w / size_w, img_h / size_h
    return [(b[0], b[1], b[2] * sx, b[3] * sy, b[4] * sx, b[5] * sy)
            for b in (boxes[i] for i in np.array(keep).reshape(-1))]


class YoloTorch:
    def __init__(self, args):
        import torch
        self.torch = torch
        repo = Path(args.yolo_repo)
        sys.path.insert(0, str(repo))
        import model.detector  # repo module, needs the repo on sys.path
        sys.path.pop(0)
        self.cfg = read_cfg(args.yolo_data or repo / "data" / "coco.data")
        self.device = torch.device(args.device)
        # True skips the repo's backbone-only init file; the full checkpoint is loaded below
        net = model.detector.Detector(self.cfg["classes"], self.cfg["anchor_num"], True)
        net.load_state_dict(torch.load(args.yolo_pth or repo / "modelzoo" / "coco2017-0.241078ap-model.pth",
                                       map_location=self.device))
        self.net = net.to(self.device).eval()
        self.conf = args.yolo_conf

    def infer(self, bgr):
        torch = self.torch
        # the repo feeds the BGR image as is (no colour swap), scaled 0..1
        img = cv2.resize(bgr, (self.cfg["width"], self.cfg["height"]), interpolation=cv2.INTER_LINEAR)
        x = torch.from_numpy(img.transpose(2, 0, 1)[None].copy()).to(self.device).float() / 255.0
        with torch.no_grad():
            p = [t[0].cpu().numpy() for t in self.net(x)]
        heads = [(sigmoid(p[j]), sigmoid(p[j + 1]), softmax(p[j + 2], 0)) for j in (0, 3)]
        return decode_yolo(heads, self.cfg, self.conf, 0.4, bgr.shape[1], bgr.shape[0])


class SegTorch:
    def __init__(self, args):
        import torch
        self.torch = torch
        repo = Path(args.seg_repo)
        # loaded by path: both repos have a package called "model"
        spec = importlib.util.spec_from_file_location("twinlite_model", repo / "model" / "TwinLite.py")
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        self.device = torch.device(args.device)
        net = mod.TwinLiteNet()
        state = torch.load(args.seg_pth or repo / "pretrained" / "best.pth", map_location=self.device)
        state = {k.removeprefix("module."): v for k, v in state.items()}
        net.load_state_dict(state)
        self.net = net.to(self.device).eval()
        self.w, self.h = args.seg_width, args.seg_height

    def infer(self, bgr):
        torch = self.torch
        img = cv2.resize(bgr, (self.w, self.h))[:, :, ::-1]  # RGB
        x = torch.from_numpy(img.transpose(2, 0, 1)[None].copy()).to(self.device).float() / 255.0
        with torch.no_grad():
            da, ll = self.net(x)
        size = (bgr.shape[1], bgr.shape[0])
        return tuple(cv2.resize(t.argmax(1)[0].byte().cpu().numpy(), size, interpolation=cv2.INTER_NEAREST)
                     for t in (da, ll))


def load_ncnn(param, bin_, threads):
    import ncnn
    net = ncnn.Net()
    net.opt.num_threads = threads
    net.opt.use_vulkan_compute = False
    if net.load_param(param) != 0 or net.load_model(bin_) != 0:
        sys.exit(f"failed to load {param} / {bin_}")
    return net


def ncnn_mat(bgr, w, h, to_rgb):
    import ncnn
    pix = ncnn.Mat.PixelType.PIXEL_BGR2RGB if to_rgb else ncnn.Mat.PixelType.PIXEL_BGR
    mat = ncnn.Mat.from_pixels_resize(bgr, pix, bgr.shape[1], bgr.shape[0], w, h)
    mat.substract_mean_normalize([], [1 / 255.0] * 3)
    return mat


class YoloNcnn:
    """Expects the model exported with the repo's pytorch2onnx.py (sigmoid/softmax baked in,
    two outputs, each reg(12) + obj(3) + cls(nc) channels)."""

    def __init__(self, args):
        self.net = load_ncnn(args.yolo_param, args.yolo_bin, args.yolo_threads)
        self.cfg = read_cfg(args.yolo_data or Path(args.yolo_repo) / "data" / "coco.data")
        self.in_name = args.yolo_in
        self.out_names = [n for n in args.yolo_out.split(",") if n]
        self.conf = args.yolo_conf

    def infer(self, bgr, timings=None):
        start = time.perf_counter() if timings is not None else None
        ex = self.net.create_extractor()
        status = ex.input(self.in_name, ncnn_mat(bgr, self.cfg["width"], self.cfg["height"], False))
        if status != 0:
            raise RuntimeError(f"Failed to set YOLO input {self.in_name} (ncnn status {status})")
        if timings is not None:
            timings["yolo_preprocess"] = time.perf_counter() - start
        nc, na = self.cfg["classes"], self.cfg["anchor_num"]
        total = na * 4 + na + nc
        heads = []
        inference_time = postprocess_time = 0.0
        for name in self.out_names:
            start = time.perf_counter() if timings is not None else None
            status, out = ex.extract(name)
            if status != 0:
                raise RuntimeError(f"Failed to extract YOLO output {name} (ncnn status {status})")
            if timings is not None:
                inference_time += time.perf_counter() - start
                start = time.perf_counter()
            a = np.array(out)
            if a.ndim == 4:
                a = a[0]
            if a.shape[-1] == total and a.shape[0] != total:  # (H, W, C) -> (C, H, W)
                a = a.transpose(2, 0, 1)
            if a.shape[0] != total:
                sys.exit(f"output {name} has shape {a.shape}, expected {total} channels")
            heads.append((a[:na * 4], a[na * 4:na * 5], a[na * 5:]))
            if timings is not None:
                postprocess_time += time.perf_counter() - start
        start = time.perf_counter() if timings is not None else None
        result = decode_yolo(heads, self.cfg, self.conf, 0.4, bgr.shape[1], bgr.shape[0])
        if timings is not None:
            timings["yolo_ncnn_extract"] = inference_time
            timings["yolo_postprocess"] = postprocess_time + time.perf_counter() - start
        return result


class SegNcnn:
    """TwinLiteNet: two heads, each (2, H, W) logits, class 1 = drivable / lane."""

    def __init__(self, args):
        self.net = load_ncnn(args.seg_param, args.seg_bin, args.seg_threads)
        self.w, self.h = args.seg_width, args.seg_height
        self.in_name, self.out_da, self.out_ll = args.seg_in, args.seg_out_da, args.seg_out_ll
        self.letterbox = getattr(args, "seg_letterbox", False)

    def infer(self, bgr, timings=None):
        start = time.perf_counter() if timings is not None else None
        ex = self.net.create_extractor()
        if self.letterbox:
            ih, iw = bgr.shape[:2]
            scale = min(self.w / iw, self.h / ih)
            nw, nh = round(iw * scale), round(ih * scale)
            left = round((self.w - nw) / 2 - 0.1)
            top = round((self.h - nh) / 2 - 0.1)
            resized = cv2.resize(bgr, (nw, nh), interpolation=cv2.INTER_LINEAR)
            prepared = cv2.copyMakeBorder(resized, top, self.h - nh - top, left, self.w - nw - left,
                                          cv2.BORDER_CONSTANT, value=(114, 114, 114))
        else:
            prepared = bgr
        status = ex.input(self.in_name, ncnn_mat(prepared, self.w, self.h, True))
        if status != 0:
            raise RuntimeError(f"Failed to set segmentation input {self.in_name} (ncnn status {status})")
        if timings is not None:
            timings["seg_preprocess"] = time.perf_counter() - start
        size = (bgr.shape[1], bgr.shape[0])
        masks = []
        inference_time = postprocess_time = 0.0
        for name in (self.out_da, self.out_ll):
            start = time.perf_counter() if timings is not None else None
            status, out = ex.extract(name)
            if status != 0:
                raise RuntimeError(f"Failed to extract segmentation output {name} (ncnn status {status})")
            if timings is not None:
                inference_time += time.perf_counter() - start
                start = time.perf_counter()
            mask = np.array(out).argmax(0).astype(np.uint8)
            if self.letterbox:
                if mask.shape != (self.h, self.w):
                    raise ValueError(f"Expected segmentation output {(self.h, self.w)}, got {mask.shape}")
                mask = mask[top:top + nh, left:left + nw]
            masks.append(cv2.resize(mask, size,
                                    interpolation=cv2.INTER_NEAREST))
            if timings is not None:
                postprocess_time += time.perf_counter() - start
        if timings is not None:
            timings["seg_ncnn_extract"] = inference_time
            timings["seg_postprocess"] = postprocess_time
        return tuple(masks)


