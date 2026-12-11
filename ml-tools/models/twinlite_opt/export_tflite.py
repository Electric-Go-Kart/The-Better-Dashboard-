#!/usr/bin/env python3
"""Convert patched TwinLiteNetPlus to a static-INT8 TFLite model (PyTorch -> litert-torch FP32 -> ai-edge-quantizer).

onnx2tf was tried first but cannot convert the CAAM slice/concat blocks (layout tracking breaks), so this
goes PyTorch -> TFLite directly. Run from ml-tools/ with .venv-tflite (torch, litert-torch, ai-edge-quantizer, opencv):
    .venv-tflite/bin/python -m models.twinlite_opt.export_tflite --config nano --height 384 --width 640 \
        --calib /path/to/bdd100k/val --out models/twinlite_opt/out
Output: <out>/<config>_<H>x<W>_int8.tflite. Input is NHWC RGB 0..1 (quantized inside the model),
outputs are NHWC [1,H,W,2] logits for drivable area and lane line.
"""
import argparse
import glob
import os
import sys

import numpy as np
import torch

from models.twinlite_opt.export_ncnn import DEFAULT_REPO, load_model
from models.twinlite_opt.parity_check import preprocess


def calib_files(folder, limit):
    files = sorted(f for ext in ("jpg", "jpeg", "png")
                   for f in glob.glob(os.path.join(folder, "**", f"*.{ext}"), recursive=True))
    if len(files) > limit:
        files = [files[i] for i in np.linspace(0, len(files) - 1, limit).astype(int)]
    return files


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--repo", default=DEFAULT_REPO)
    ap.add_argument("--config", default="nano", choices=["nano", "small", "medium", "large"])
    ap.add_argument("--weight")
    ap.add_argument("--height", type=int, default=384)
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--calib", required=True, help="folder of representative images (searched recursively)")
    ap.add_argument("--num-calib", type=int, default=200)
    ap.add_argument("--out", default="out")
    args = ap.parse_args()

    import litert_torch
    from ai_edge_quantizer import qtyping, quantizer

    files = calib_files(args.calib, args.num_calib)
    if not files:
        sys.exit(f"no calibration images under {args.calib}")
    print(f"calibrating on {len(files)} images", flush=True)

    model = load_model(args.repo, args.config, args.weight)
    # wrap so the TFLite graph is NHWC (what the Edge TPU compiler expects)
    model = litert_torch.to_channel_last_io(model, args=[0], outputs=[0, 1]).eval()
    sample = (torch.rand(1, args.height, args.width, 3),)

    os.makedirs(args.out, exist_ok=True)
    stem = f"{args.config}_{args.height}x{args.width}"
    fp32 = os.path.join(args.out, stem + "_fp32.tflite")
    litert_torch.convert(model, sample).export(fp32)
    print("wrote", fp32, flush=True)

    # PT2E-quantized graphs fail litert-torch's CAAM lowering, so quantize the float TFLite instead
    qt = quantizer.Quantizer(fp32)
    qt.add_static_config(regex=".*", operation_name=qtyping.TFLOperationName.ALL_SUPPORTED,
                         activation_num_bits=8, weight_num_bits=8,
                         weight_granularity=qtyping.QuantGranularity.TENSORWISE)
    data = []
    for i, f in enumerate(files):
        chw = preprocess(f, args.height, args.width)
        data.append({"args_0": chw.transpose(1, 2, 0)[None].astype(np.float32).copy()})
    calib = qt.calibrate({"serving_default": data})
    result = qt.quantize(calib)
    dst = os.path.join(args.out, stem + "_int8.tflite")
    result.export_model(dst, overwrite=True)
    print("wrote", dst, f"({os.path.getsize(dst) / 1e6:.2f} MB)")

if __name__ == "__main__":
    main()
