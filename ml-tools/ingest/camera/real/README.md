# Real camera input

[`camera_bridge.py`](camera_bridge.py) captures camera frames on the sensor
Pi and forwards JPEGs to the lane and YOLO nodes and, optionally, the
dashboard. It does not read other sensors or generate ego state.

[`camera_config.py`](camera_config.py) defines the USB index, output size,
output frame rate, JPEG quality and assumed horizontal FOV for the bench
workflow. The bridge opens the OpenCV device without requesting a specific
hardware capture mode, then resizes frames to the configured output size.
Frames are streamed, not stored.

The existing 70.4-degree FOV is an assumption, not a measured calibration.
`CALIBRATED_INTRINSICS` is unset until calibration is available; record the
capture resolution, `fx`, `fy`, `cx`, `cy`, and distortion coefficients
there after a checkerboard calibration. These values are **not yet used** by
the bridge, lane estimator or planner, and no undistortion is performed.
Calibration must match the capture mode and any resize or crop applied before
processing. See the [calibration procedure](../../../../docs/ml-integration-spec.md#7-calibration-procedure).
The specification describes a Logitech HD 1080p camera with a 70.4-degree
horizontal FOV; verify the actual device and capture mode before calibration.

After measurement, replace `None` in `camera_config.py` with
`CameraIntrinsics(width=..., height=..., fx=..., fy=..., cx=..., cy=..., distortion=(...))`,
using the measured numeric values and distortion coefficients in OpenCV order.

## Examples

From `ml-tools/`, stream USB camera 0 to the local lane and YOLO nodes and
to a dashboard on a trusted network:

```bash
uv run python ingest/camera/real/camera_bridge.py \
  --camera 0 --dashboard-host DASHBOARD_IP
```

Replace `DASHBOARD_IP` with the dashboard's address. The default destinations
are local UDP ports 5600 and 5606 and dashboard UDP port 5600. Configure the
dashboard to accept remote camera traffic; see the
[data-interface reference](../../../../docs/data-interfaces.md).

Run the camera bridge tests from `ml-tools/`:

```bash
uv run python ingest/camera/real/test_camera_bridge.py
```

The tests use a mocked camera and do not require USB hardware.

For stationary bench workflows, [`../../bench_setup.py`](../../bench_setup.py)
launches the camera and LiDAR producers and publishes fixed bench state.
The Pi launcher uses the same output dimensions and FOV for the bench lane
node. Command-line options can override the bridge and bench-launcher defaults;
keep geometry consistent when starting the nodes separately.
