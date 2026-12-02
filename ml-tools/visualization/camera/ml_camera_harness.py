#!/usr/bin/env python3
"""Desktop test harness: feed camera frames to YOLO-FastestV2 and TwinLiteNet.

Standalone. Does not touch the dashboard. Frames come from the CARLA bridge's UDP JPEG
stream (default) or from a folder of images or the camera (check --camera). Timings are desktop-relative only, measure
real speed on the Pi 5.

Backends:
  torch  run the .pth weights straight from the model repos (default paths below)
  ncnn   run converted .param/.bin files (the real deployment format)

    python ml_camera_harness.py --backend torch
    python ml_camera_harness.py --backend ncnn --yolo-param y.param --yolo-bin y.bin \
        --seg-param t.param --seg-bin t.bin

See ml-tools/README.md. Needs: numpy opencv-python, plus torch (torch backend) or ncnn.
"""
import argparse
from collections import deque
import os
import sys
import time
from pathlib import Path

import cv2
import numpy as np

TOOLS_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(TOOLS_ROOT / "ingest" / "camera"))
sys.path.insert(0, str(TOOLS_ROOT / "process"))
import frame_sources
import camera_models as ml

BEV_COLORS = {"person": (60, 60, 255), "bike": (255, 160, 40), "vehicle": (60, 200, 60),
              "pole/barrier": (0, 200, 255)}


def timed_frames(source):
    while True:
        start = time.perf_counter()
        try:
            frame = next(source)
        except StopIteration:
            return
        yield frame, time.perf_counter() - start


def print_profile(samples):
    if not samples:
        return
    print(f"Profile: last {len(samples)} frames (ms, median / p95)")
    for key in samples[0]:
        values = [sample[key] * 1000 for sample in samples]
        print(f"  {key:20s} {np.median(values):8.1f} / {np.percentile(values, 95):.1f}")


def draw(img, dets, seg, label_of):
    out = img.copy()
    if seg is not None:
        da, ll = seg
        overlay = out.copy()
        overlay[da == 1] = (0, 200, 0)
        overlay[ll == 1] = (0, 0, 255)
        out = cv2.addWeighted(overlay, 0.4, out, 0.6, 0)
    for score, cid, x, y, w, h in dets:
        label = label_of(cid)
        color = BEV_COLORS.get(label, (255, 255, 0))
        cv2.rectangle(out, (int(x), int(y)), (int(x + w), int(y + h)), color, 2)
        cv2.putText(out, f"{label} {score:.2f}", (int(x), max(12, int(y) - 4)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv2.LINE_AA)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--backend", choices=["torch", "ncnn"], default="torch")
    ap.add_argument("--no-yolo", action="store_true")
    ap.add_argument("--no-seg", action="store_true")
    ap.add_argument("--device", default="cpu", help="torch device, e.g. cpu or cuda")
    src = ap.add_argument_group("input")
    src.add_argument("--port", type=int, default=5600, help="UDP port of the bridge camera stream")
    src.add_argument("--folder", help="read images from this folder instead of UDP")
    src.add_argument("--camera", type=int, help="read directly from an OpenCV camera index, e.g. 0")
    src.add_argument("--loop", action="store_true", help="repeat the folder forever")
    y = ap.add_argument_group("YOLO-FastestV2")
    y.add_argument("--yolo-repo", default=str(ml.MODELS_DIR / "yolo/Yolo-FastestV2"))
    y.add_argument("--yolo-pth", help="default: <repo>/modelzoo/coco2017-0.241078ap-model.pth")
    y.add_argument("--yolo-data", help="*.data config, default: <repo>/data/coco.data")
    y.add_argument("--yolo-param", help="ncnn backend")
    y.add_argument("--yolo-bin", help="ncnn backend")
    y.add_argument("--yolo-in", default="input.1", help="ncnn input blob name")
    y.add_argument("--yolo-out", default="output,375", help="ncnn output blob names, stride 16 then 32")
    y.add_argument("--yolo-conf", type=float, default=0.3)
    y.add_argument("--yolo-threads", type=int, default=1)
    y.add_argument("--all-classes", action="store_true", help="show every COCO class, not just the BEV-mapped ones")
    s = ap.add_argument_group("TwinLiteNet")
    s.add_argument("--seg-repo", default=str(ml.MODELS_DIR / "twinlitenet/TwinLiteNet"))
    s.add_argument("--seg-pth", help="default: <repo>/pretrained/best.pth")
    s.add_argument("--seg-param", help="ncnn backend")
    s.add_argument("--seg-bin", help="ncnn backend")
    s.add_argument("--seg-in", default="in0", help="ncnn input blob name")
    s.add_argument("--seg-out-da", default="out0", help="ncnn drivable-area output blob")
    s.add_argument("--seg-out-ll", default="out1", help="ncnn lane-line output blob")
    s.add_argument("--seg-width", type=int, default=640)
    s.add_argument("--seg-height", type=int, default=360)
    s.add_argument("--seg-letterbox", action="store_true", help="letterbox input and remove padding from masks")
    s.add_argument("--seg-threads", type=int, default=2)
    o = ap.add_argument_group("output")
    o.add_argument("--no-display", action="store_true", help="headless, print stats only")
    o.add_argument("--save-dir", help="write annotated frames here")
    o.add_argument("--max-frames", type=int, default=0, help="stop after N frames (0 = never)")
    o.add_argument("--profile-seg", action="store_true", help="report ncnn segmentation stage timings")
    o.add_argument("--profile-yolo", action="store_true", help="report ncnn YOLO stage timings")
    o.add_argument("--profile-warmup", type=int, default=5, help="frames to exclude from profiling (default: 5)")
    args = ap.parse_args()
    if args.camera is not None and args.folder:
        ap.error("--camera and --folder cannot be used together")
    if args.profile_warmup < 0:
        ap.error("--profile-warmup must be non-negative")
    if args.profile_seg and (args.backend != "ncnn" or args.no_seg or not args.seg_param or not args.seg_bin):
        ap.error("--profile-seg requires the ncnn segmentation model (--seg-param and --seg-bin)")
    if args.profile_yolo and (args.backend != "ncnn" or args.no_yolo or not args.yolo_param or not args.yolo_bin):
        ap.error("--profile-yolo requires the ncnn YOLO model (--yolo-param and --yolo-bin)")

    yolo = seg = None
    if args.backend == "torch":
        if not args.no_yolo:
            yolo = ml.YoloTorch(args)
        if not args.no_seg:
            seg = ml.SegTorch(args)
    else:
        if args.yolo_param and args.yolo_bin and not args.no_yolo:
            yolo = ml.YoloNcnn(args)
        if args.seg_param and args.seg_bin and not args.no_seg:
            seg = ml.SegNcnn(args)
    if not yolo and not seg:
        print("No model loaded, showing frames only.")

    coco_names = []
    names_file = Path(args.yolo_repo) / "data" / "coco.names"
    if names_file.exists():
        coco_names = [line.strip() for line in open(names_file)]

    def label_of(cid):
        if args.all_classes:
            return coco_names[cid] if cid < len(coco_names) else str(cid)
        return ml.COCO_TO_BEV[cid]

    if args.save_dir:
        os.makedirs(args.save_dir, exist_ok=True)

    if args.camera is not None:
        source = frame_sources.frames_camera(args.camera)
    elif args.folder:
        source = frame_sources.frames_folder(args.folder, args.loop)
    else:
        source = frame_sources.frames_udp(args.port)
    n, t_y, t_s, t_report = 0, 0.0, 0.0, time.time()
    samples = deque(maxlen=1000)
    last_profile = time.monotonic()
    last_profile_frame = 0
    profiling = args.profile_seg or args.profile_yolo
    frames = timed_frames(source) if profiling else ((frame, 0.0) for frame in source)
    for (_, img), input_wait in frames:
        frame_start = time.perf_counter()
        timings = {"input_wait": input_wait} if profiling else None
        dets, mask = [], None
        if yolo:
            t = time.perf_counter()
            dets = yolo.infer(img, timings) if args.profile_yolo else yolo.infer(img)
            t_y += time.perf_counter() - t
            if not args.all_classes:
                dets = [d for d in dets if d[1] in ml.COCO_TO_BEV]
        if seg:
            t = time.perf_counter()
            mask = seg.infer(img, timings) if args.profile_seg else seg.infer(img)
            t_s += time.perf_counter() - t
        n += 1
        render_start = time.perf_counter() if timings is not None else None
        shown = draw(img, dets, mask, label_of)
        if args.save_dir:
            cv2.imwrite(os.path.join(args.save_dir, f"{n:06d}.jpg"), shown)
        if not args.no_display:
            cv2.imshow("ml_camera_harness (q to quit)", shown)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
        if timings is not None:
            timings["render_output"] = time.perf_counter() - render_start
            timings["frame_total"] = input_wait + time.perf_counter() - frame_start
            if n > args.profile_warmup:
                samples.append(timings)
            if time.monotonic() - last_profile >= 5 or (args.max_frames and n >= args.max_frames):
                if samples:
                    print_profile(samples)
                    last_profile_frame = n
                last_profile = time.monotonic()
        if time.time() - t_report >= 1.0 or args.max_frames:
            print(f"{img.shape[1]}x{img.shape[0]} frames={n} "
                  f"yolo={1000 * t_y / n:.1f}ms seg={1000 * t_s / n:.1f}ms "
                  f"dets={[(label_of(d[1]), round(d[0], 2)) for d in dets]}")
            t_report = time.time()
        if args.max_frames and n >= args.max_frames:
            break
    source.close()
    if profiling and n != last_profile_frame:
        if samples:
            print_profile(samples)
        else:
            print("Profile: no measured frames; reduce --profile-warmup or run for longer.")


if __name__ == "__main__":
    main()
